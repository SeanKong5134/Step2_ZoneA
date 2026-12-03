// =============================================================================
// Step 2：A 区 —— 沿黑线走，前视相机识别障碍物颜色和距离，
//         红左绕 / 黄右绕，横移让开后直行通过，再反向横移回线。
//
// 完全独立：障碍物检测封装在 Obstacle（include/obstacle.hpp），
// 寻迹/位姿用简单模拟；内置 SerialLink 可做串口回环验证。
//
//   ./step2                              # 演示
//   ./step2 --self-test                  # 验收
//   ./step2 --serial /dev/ttyUSB0        # 串口回环：TRACE + WHEEL/MOVE
// =============================================================================

#include "area_state_machine.hpp"
#include "obstacle.hpp"
#include "protocol.hpp"
#include "serial_link.hpp"

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <string>
#include <vector>

#ifndef STEP2_SOURCE_DIR
#define STEP2_SOURCE_DIR "."
#endif

namespace
{
    // 二维位姿：x 向前，y 向左，yaw 逆时针为正。
    struct Pose2
    {
        double x = 0.0; // mm
        double y = 0.0; // mm
        double yaw = 0.0; // rad
    };

    // 8 路寻迹读数。
    struct LineRead
    {
        uint8_t bits = 0;
        int active = 0;
        bool valid = false;
        double error_norm = 0.0;
    };

    // 按 8 位位图计算寻迹误差（正=线在左）。
    // bits：bit0 最左，bit7 最右，1=压线；返回：active/valid/error_norm。
    LineRead readLineFromBits(uint8_t bits)
    {
        LineRead r;
        r.bits = bits;
        const double pos[8] = {-3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5};
        double sum = 0.0;
        for (int i = 0; i < 8; ++i)
        {
            if (bits & (1u << i))
            {
                ++r.active;
                sum += pos[i];
            }
        }
        r.valid = r.active > 0 && r.active < 8;
        r.error_norm = (r.active > 0) ? (sum / r.active) / 3.5 : 0.0;
        return r;
    }

    // 简单比例循迹：输出角速度。
    // error_norm：寻迹误差（正=线在左）；kp：比例系数；max_wz：角速度限幅。
    // 返回：wz（rad/s）。
    double linePid(double error_norm, double kp, double max_wz)
    {
        return std::clamp(-kp * error_norm, -max_wz, max_wz);
    }

    // 用固定车体速度积分位姿一小段时间。
    // p：位姿（原地修改）；vx/vy：车体速度（mm/s）；seconds：持续时间；dt：步长。
    void driveFor(Pose2 &p, double vx, double vy, double seconds, double dt = 0.02)
    {
        for (double t = 0.0; t < seconds; t += dt)
        {
            const double c = std::cos(p.yaw);
            const double s = std::sin(p.yaw);
            p.x += (vx * c - vy * s) * dt;
            p.y += (vx * s + vy * c) * dt;
        }
    }

    // 原地转向：只积分 yaw。
    // p：位姿；wz：角速度（rad/s）；seconds：持续时间。
    void turnFor(Pose2 &p, double wz, double seconds)
    {
        p.yaw += wz * seconds;
    }

    // 从一张合成前视图里找黑色引导线（丢线时相机辅助）。
    // img：前视 BGR；roi_top：ROI 起始比例；返回：是否找到、归一化横向误差。
    bool detectFrontLine(const cv::Mat &img, double *error_norm)
    {
        if (img.empty()) return false;
        const int y0 = static_cast<int>(img.rows * 0.55);
        cv::Mat gray;
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        cv::Mat roi = gray(cv::Rect(0, y0, gray.cols, gray.rows - y0));
        cv::Mat mask;
        cv::threshold(roi, mask, 90, 255, cv::THRESH_BINARY_INV);
        std::vector<cv::Point> pts;
        cv::findNonZero(mask, pts);
        if (pts.size() < 80) return false;
        double sum_x = 0.0;
        for (const auto &p: pts) sum_x += p.x;
        const double cx = sum_x / pts.size();
        *error_norm = (img.cols * 0.5 - cx) / (img.cols * 0.5);
        return true;
    }

    // 打印障碍物与决策。
    // obs：检测结果；dir：+1 左绕/-1 右绕/0 不绕。
    void printObstacle(const Obstacle &obs, int dir)
    {
        std::cout << "[障碍物] found=" << (obs.found ? "是" : "否")
                << " 颜色=" << (obs.color == 1 ? "红" : obs.color == 2 ? "黄" : "未知")
                << " 距离=" << obs.distance_mm << "mm"
                << " PnP=(" << obs.position_mm[0] << "," << obs.position_mm[1] << ","
                << obs.position_mm[2] << ")mm 方向="
                << (dir > 0 ? "向左绕" : dir < 0 ? "向右绕" : "不绕") << std::endl;
    }
    // 串口回环演示：模拟寻迹模块上传 TRACE，识别障碍物并发送 WHEEL/MOVE。
    // 说明：实际硬件中 TRACE 由 STM32/寻迹模块上传；这里先发送，再由短接的
    // RX/TX 回读，便于验证串口打开、编码、收发和解析全链路。
    bool runSerialDemo(const std::string &device, const std::string &param_path)
    {
        Obstacle obs;
        if (!obs.loadParam(param_path))
        {
            std::cerr << "[串口] 读取相机参数失败: " << param_path << std::endl;
            return false;
        }

        SerialLink link;
        std::string err;
        if (!link.open(device, 115200, &err))
        {
            std::cerr << "[串口] 打开失败: " << (err.empty() ? device : err) << std::endl;
            return false;
        }
        std::cout << "[串口] 已打开 " << device << "，115200 8N1（RX/TX 回环）" << std::endl;

        const double fx = obs.camera_matrix.at<double>(0, 0);
        const cv::Size canvas = obs.image_size;
        const uint8_t patterns[] = {0b00011000, 0b00110000, 0b00001100};
        uint8_t seq = 1;
        bool ok = true;

        for (size_t i = 0; i < sizeof(patterns); ++i)
        {
            const uint8_t bits = patterns[i];
            std::cout << "\n[串口] ---- 寻迹帧 " << i + 1 << " ----" << std::endl;

            // 1) 模拟寻迹模块上传 8 位 TRACE
            const proto::Frame trace = proto::makeTrace(seq++, bits);
            if (!link.send(trace))
            {
                std::cerr << "[串口] 发送 TRACE 失败" << std::endl;
                ok = false;
                break;
            }

            proto::Frame rx;
            if (!link.waitFrame(&rx, 500))
            {
                std::cerr << "[串口] 等待 TRACE 超时" << std::endl;
                ok = false;
                break;
            }
            proto::printRx(rx);

            uint8_t got_bits = 0;
            if (!proto::parseTrace(rx, &got_bits) || got_bits != bits)
            {
                std::cerr << "[串口] TRACE 回读校验失败" << std::endl;
                ok = false;
                break;
            }

            const LineRead line = readLineFromBits(got_bits);
            std::cout << "[寻迹模块消息帧] bits=" << static_cast<int>(got_bits)
                    << " valid=" << (line.valid ? "是" : "否")
                    << " error=" << line.error_norm << std::endl;

            // 2) 识别障碍物（这里用合成图；接相机后换成相机帧）
            const int obstacle_color = (i % 2 == 0) ? 1 : 2;
            const cv::Mat scene = Obstacle::make(obstacle_color, 900.0, fx, canvas);
            obs.detect(scene);
            const int dir = obs.found ? (obs.color == 1 ? +1 : -1) : 0;
            printObstacle(obs, dir);
            const cv::Mat annotated = obs.show(scene);
            std::cout << "[显示] 标注图 " << annotated.cols << "x" << annotated.rows << std::endl;

            // 3) 根据障碍物方向发送 WHEEL/MOVE，并回读验证
            const proto::Frame cmd = proto::makeWheelMove(seq++, 60, dir > 0 ? 64 : 192, 20);
            if (!link.send(cmd))
            {
                std::cerr << "[串口] 发送 WHEEL/MOVE 失败" << std::endl;
                ok = false;
                break;
            }

            proto::Frame ack;
            if (!link.waitFrame(&ack, 500))
            {
                std::cerr << "[串口] 等待 WHEEL/MOVE 回环超时" << std::endl;
                ok = false;
                break;
            }
            proto::printRx(ack);
            if (ack.object != proto::Object::Wheel || ack.type != proto::type::kMove ||
                ack.payload != cmd.payload)
            {
                std::cerr << "[串口] WHEEL/MOVE 回读校验失败" << std::endl;
                ok = false;
                break;
            }
            std::cout << "[串口] TRACE + WHEEL/MOVE 回环正常" << std::endl;
        }

        link.close();
        return ok;
    }
    // 摄像头测距验收：实时显示物块颜色、PnP 距离和可选真实距离误差。
    // source：相机索引（"0"/"2"）或 /dev/videoX；real_mm：真实距离，0 表示未提供。
    bool runDistanceTest(const std::string &source, const std::string &param_path, double real_mm)
    {
        if (std::getenv("DISPLAY") == nullptr)
        {
            std::cerr << "[测距] 没有 DISPLAY，无法打开预览窗口" << std::endl;
            return false;
        }

        Obstacle obs;
        if (!obs.loadParam(param_path))
        {
            std::cerr << "[测距] 读取相机参数失败: " << param_path << std::endl;
            return false;
        }

        cv::VideoCapture cap;
        const bool is_index = !source.empty() && source.find_first_not_of("0123456789") == std::string::npos;
        if (is_index) cap.open(std::stoi(source), cv::CAP_V4L2);
        else cap.open(source, cv::CAP_V4L2);
        if (!cap.isOpened())
        {
            std::cerr << "[测距] 无法打开相机: " << source << std::endl;
            return false;
        }

        cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap.set(cv::CAP_PROP_FRAME_WIDTH, obs.image_size.width);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, obs.image_size.height);
        cap.set(cv::CAP_PROP_FPS, 30);
        cap.set(cv::CAP_PROP_AUTOFOCUS, 0);
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1);

        std::cout << "[测距] 相机 " << source << "，后端 " << cap.getBackendName()
                << "，参数 " << param_path << "，目标 " << obs.image_size.width << "x"
                << obs.image_size.height << std::endl;
        std::cout << "[测距] 放置 100mm 方块；s=截图  q/ESC=退出" << std::endl;
        if (real_mm > 0.0) std::cout << "[测距] 真实距离 " << real_mm << " mm" << std::endl;

        cv::Mat frame;
        std::deque<double> history;
        const int median_n = 7;
        bool ok = true;
        bool resolution_warned = false;
        while (true)
        {
            cap >> frame;
            if (frame.empty())
            {
                std::cerr << "[测距] 读取相机失败：请确认该设备是 capture 节点，"
                             "例如 /dev/video0，而不是 metadata 节点 /dev/video2"
                          << std::endl;
                ok = false;
                break;
            }
            if (frame.cols != obs.image_size.width || frame.rows != obs.image_size.height)
            {
                if (!resolution_warned)
                {
                    std::cerr << "[测距] 注意：内参标定在 " << obs.image_size.width << "x"
                            << obs.image_size.height << "，当前画面 " << frame.cols << "x"
                            << frame.rows << "；内参已按比例缩放，精确验收请在该分辨率重新标定"
                            << std::endl;
                    resolution_warned = true;
                }
            }

            obs.detect(frame);
            double measured = 0.0;
            if (obs.found)
            {
                history.push_back(obs.distance_mm);
                if (static_cast<int>(history.size()) > median_n) history.pop_front();
                std::vector<double> vals(history.begin(), history.end());
                std::sort(vals.begin(), vals.end());
                measured = vals[vals.size() / 2];
            }
            else
            {
                history.clear();
            }

            cv::Mat shown = obs.show(frame);
            char text[160];
            if (obs.found)
            {
                if (real_mm > 0.0)
                    std::snprintf(text, sizeof(text), "MEAS %.0f mm  REAL %.0f mm  ERR %+.0f mm",
                                  measured, real_mm, measured - real_mm);
                else
                    std::snprintf(text, sizeof(text), "MEAS %.0f mm", measured);
            }
            else
            {
                std::snprintf(text, sizeof(text), "no block");
            }
            cv::putText(shown, text, cv::Point(30, 70), cv::FONT_HERSHEY_SIMPLEX, 1.2,
                        obs.found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 3);

            cv::Mat preview;
            cv::resize(shown, preview, cv::Size(), 0.5, 0.5);
            cv::imshow("Step2 DistanceTest", preview);
            const int key = cv::waitKey(1);
            if (key == 27 || key == 'q') break;
            if (key == 's')
            {
                if (cv::imwrite("distance_test.png", shown))
                    std::cout << "[测距] 已保存 distance_test.png" << std::endl;
            }
        }
        cap.release();
        return ok;
    }
} // namespace

// 程序入口；--self-test 时跑断言。
int main(int argc, char **argv)
{
    bool self_test = false;
    bool distance_test = false;
    std::string serial_device;
    std::string camera_source = "0";
    std::string param_override;
    double real_distance_mm = 0.0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--self-test") self_test = true;
        else if (arg == "--serial" && i + 1 < argc) serial_device = argv[++i];
        else if (arg == "--distance-test")
        {
            distance_test = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') camera_source = argv[++i];
        }
        else if (arg == "--real-distance" && i + 1 < argc) real_distance_mm = std::stod(argv[++i]);
        else if (arg == "--param" && i + 1 < argc) param_override = argv[++i];
        else if (arg == "--help" || arg == "-h")
        {
            std::cout << "用法: step2 [--self-test] [--serial /dev/ttyUSB0]\n"
                      << "       step2 --distance-test [相机索引|/dev/videoX] [--real-distance mm] [--param yaml]"
                      << std::endl;
            return 0;
        }
    }

    if (!serial_device.empty())
    {
        const std::string param_path = param_override.empty()
            ? std::string(STEP2_SOURCE_DIR) + "/Param/forwardCam/Cam.yaml"
            : param_override;
        return runSerialDemo(serial_device, param_path) ? 0 : 1;
    }

    if (distance_test)
    {
        const std::string param_path = param_override.empty()
            ? std::string(STEP2_SOURCE_DIR) + "/Param/forwardCam/Cam.yaml"
            : param_override;
        return runDistanceTest(camera_source, param_path, real_distance_mm) ? 0 : 1;
    }

    std::cout << "==================== Step 2 · A 区避障与回线 ====================" << std::endl;
    const std::string param_path = std::string(STEP2_SOURCE_DIR) + "/Param/forwardCam/Cam.yaml";

    Obstacle red_obs;
    if (!red_obs.loadParam(param_path))
    {
        std::cerr << "读取相机参数失败: " << param_path << std::endl;
        return 1;
    }
    const double fx = red_obs.camera_matrix.at<double>(0, 0);
    const cv::Size canvas = red_obs.image_size;
    std::cout << "[参数] " << param_path << "  " << canvas.width << "x" << canvas.height
            << "  fx=" << fx << std::endl;

    const cv::Mat red_scene = Obstacle::make(1, 900.0, fx, canvas);
    red_obs.detect(red_scene);
    const cv::Mat annotated = red_obs.show(red_scene);
    std::cout << "[显示] 障碍物标注图 " << annotated.cols << "x" << annotated.rows << std::endl;

    // 状态机：循迹 -> 避障 -> 循迹 -> L 型转弯 -> B 区
    AreaStateMachine sm;
    Pose2 pose;
    const LineRead line_capture = readLineFromBits(0b00011000);
    LineRead line = line_capture;
    const double wz = linePid(line.error_norm, 2.2, 1.8);
    std::cout << "[状态] " << sm.stateName() << " bits=00011000 active=" << line.active
            << " error=" << line.error_norm << " wz=" << wz << std::endl;

    // 看到红/黄障碍物，进入避障
    const AreaState avoid_state = sm.update(red_obs, !line.valid);
    printObstacle(red_obs, sm.avoidDirection());
    std::cout << "[状态] " << sm.stateName() << std::endl;

    if (avoid_state == AreaState::AvoidObstacle)
    {
        const bool is_red = (red_obs.color == 1);
        const int dir = sm.avoidDirection();
        const double side = is_red ? 250.0 : 200.0;
        const double forward = is_red ? 500.0 : 450.0;
        std::cout << "[避障] " << (is_red ? "红色：左绕 " : "黄色：右绕 ") << side
                << "mm -> 直行 " << forward << "mm -> 反向回线" << std::endl;
        driveFor(pose, 0.0, dir * side, 1.0);
        driveFor(pose, forward, 0.0, 1.1);
        driveFor(pose, 0.0, -dir * side, 1.0);
        sm.finishAvoid();
        std::cout << "[状态] " << sm.stateName() << "（避障完成，回线）" << std::endl;
    }

    const Pose2 pose_after_avoid = pose;

    // A 区终点丢线 -> L 型转角
    line = readLineFromBits(0b00000000);
    const AreaState corner_state = sm.update(red_obs, !line.valid);
    std::cout << "[状态] " << sm.stateName() << "（A 区终点丢线）" << std::endl;

    if (corner_state == AreaState::LTurn)
    {
        std::cout << "[转弯] A→B L 型转角：左转 90°，再直行 300mm" << std::endl;
        turnFor(pose, sm.turnDirection() * 1.0, M_PI / 2.0);
        driveFor(pose, 300.0, 0.0, 0.7);
        sm.finishTurn();
        std::cout << "[状态] " << sm.stateName() << "（进入 B 区）" << std::endl;
    }
    std::cout << "[结束] x=" << pose.x << "mm y=" << pose.y << "mm yaw=" << pose.yaw << "rad"
            << std::endl;

    // 丢线时相机辅助：合成一张斜黑线图
    cv::Mat front(600, 800, CV_8UC3, cv::Scalar(205, 205, 205));
    cv::line(front, {400, 600}, {330, 300}, cv::Scalar(30, 30, 30), 18, cv::LINE_AA);
    double cam_error = 0.0;
    const bool cam_ok = detectFrontLine(front, &cam_error);
    std::cout << "[摄像头辅助] found=" << (cam_ok ? "是" : "否")
            << " error_norm=" << cam_error << std::endl;

    if (!self_test) return 0;

    bool ok = true;
    auto check = [&ok](bool cond, const char *name)
    {
        std::cout << (cond ? "[PASS] " : "[FAIL] ") << name << std::endl;
        if (!cond) ok = false;
    };

    // 红色障碍物 + PnP
    check(red_obs.found, "检测到障碍物");
    check(red_obs.color == 1, "障碍物为红色");
    check(red_obs.distance_mm > 750.0 && red_obs.distance_mm < 1050.0, "PnP 距离约 900mm");
    check(red_obs.position_mm[2] > 750.0 && red_obs.position_mm[2] < 1050.0, "PnP z 约 900mm");

    // 状态机与红色策略
    check(avoid_state == AreaState::AvoidObstacle && sm.avoidDirection() == +1,
          "红色进入避障并选择左绕");
    check(std::fabs(pose_after_avoid.y) < 30.0, "绕行后回到黑线附近");
    check(pose_after_avoid.x > 300.0, "已前进通过障碍物");

    // A 区到 B 区 L 型转角
    check(corner_state == AreaState::LTurn, "A 区终点进入 L 型转弯");
    check(std::fabs(pose.yaw - M_PI / 2.0) < 1e-6, "完成 90° L 型转弯");
    check(sm.state() == AreaState::Finished, "进入 B 区");

    // 黄色策略单独验证
    Obstacle yellow_obs;
    yellow_obs.loadParam(param_path);
    yellow_obs.detect(Obstacle::make(2, 900.0, fx, canvas));
    AreaStateMachine yellow_sm;
    const AreaState yellow_state = yellow_sm.update(yellow_obs, false);
    check(yellow_state == AreaState::AvoidObstacle && yellow_sm.avoidDirection() == -1,
          "黄色进入避障并选择右绕");

    // 循迹与相机辅助
    check(line_capture.valid && line_capture.active == 2, "寻迹重新捕获黑线");
    check(cam_ok, "丢线时相机辅助检测到线");

    std::cout << "------------------------------------------------------------" << std::endl;
    std::cout << "验收: Step 2  " << (ok ? "全部通过" : "有失败") << std::endl;
    return ok ? 0 : 1;
}
