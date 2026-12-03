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

#include "obstacle.hpp"
#include "protocol.hpp"
#include "serial_link.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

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
                << " 距离=" << obs.distance_mm << "mm 方向="
                << (dir > 0 ? "向左绕" : dir < 0 ? "向右绕" : "不绕") << std::endl;
    }
    // 串口回环演示：模拟寻迹模块上传 TRACE，识别障碍物并发送 WHEEL/MOVE。
    // 说明：实际硬件中 TRACE 由 STM32/寻迹模块上传；这里先发送，再由短接的
    // RX/TX 回读，便于验证串口打开、编码、收发和解析全链路。
    bool runSerialDemo(const std::string &device)
    {
        SerialLink link;
        std::string err;
        if (!link.open(device, 115200, &err))
        {
            std::cerr << "[串口] 打开失败: " << (err.empty() ? device : err) << std::endl;
            return false;
        }
        std::cout << "[串口] 已打开 " << device << "，115200 8N1（RX/TX 回环）" << std::endl;

        const double fx = 800.0;
        const uint8_t patterns[] = {0b00011000, 0b00110000, 0b000011};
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
            const cv::Mat scene = Obstacle::make(obstacle_color, 900.0, fx, cv::Size(800, 600));
            Obstacle obs;
            obs.detect(scene, fx);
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
} // namespace

// 程序入口；--self-test 时跑断言。
int main(int argc, char **argv)
{
    bool self_test = false;
    std::string serial_device;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--self-test") self_test = true;
        else if (arg == "--serial" && i + 1 < argc) serial_device = argv[++i];
        else if (arg == "--help" || arg == "-h")
        {
            std::cout << "用法: step2 [--self-test] [--serial /dev/ttyUSB0]" << std::endl;
            return 0;
        }
    }

    if (!serial_device.empty())
    {
        return runSerialDemo(serial_device) ? 0 : 1;
    }

    std::cout << "==================== Step 2 · A 区避障与回线 ====================" << std::endl;
    const double fx = 800.0;
    const cv::Mat scene = Obstacle::make(1, 900.0, fx, cv::Size(800, 600));
    Obstacle obs;
    obs.detect(scene, fx);
    const int dir = obs.found ? (obs.color == 1 ? +1 : -1) : 0;
    printObstacle(obs, dir);

    const cv::Mat annotated = obs.show(scene);
    std::cout << "[显示] 障碍物标注图 " << annotated.cols << "x" << annotated.rows << std::endl;

    Pose2 pose;
    if (dir != 0)
    {
        std::cout << "[动作] 横移让开 220mm" << std::endl;
        driveFor(pose, 0.0, dir * 220.0, 1.0);
        std::cout << "[动作] 直行通过 500mm" << std::endl;
        driveFor(pose, 450.0, 0.0, 1.1);
        std::cout << "[动作] 反向横移回线（回线时撞开方块）" << std::endl;
        driveFor(pose, 0.0, -dir * 220.0, 1.0);
    }
    std::cout << "[绕行结束] x=" << pose.x << "mm y=" << pose.y << "mm" << std::endl;

    const LineRead line = readLineFromBits(0b00011000);
    const double wz = linePid(line.error_norm, 2.2, 1.8);
    std::cout << "[回线] bits=00011000 valid=" << (line.valid ? "是" : "否")
            << " error=" << line.error_norm << " wz=" << wz << std::endl;

    // 丢线时相机辅助：合成一张斜黑线图
    cv::Mat front(600, 800, CV_8UC3, cv::Scalar(205, 205, 205));
    cv::line(front, {400, 600}, {330, 300}, cv::Scalar(30, 30, 30), 18, cv::LINE_AA);
    double cam_error = 0.0;
    const bool cam_ok = detectFrontLine(front, &cam_error);
    std::cout << "[摄像头辅助] found=" << (cam_ok ? "是" : "否") << " error_norm=" << cam_error
            << std::endl;

    if (!self_test) return 0;

    bool ok = true;
    auto check = [&ok](bool cond, const char *name)
    {
        std::cout << (cond ? "[PASS] " : "[FAIL] ") << name << std::endl;
        if (!cond) ok = false;
    };
    check(obs.found, "检测到障碍物");
    check(obs.color == 1, "障碍物为红色");
    check(obs.distance_mm > 750.0 && obs.distance_mm < 1050.0, "距离约 900mm");
    check(dir == +1, "红色决定向左绕");
    check(std::fabs(pose.y) < 30.0, "绕行后回到黑线附近");
    check(pose.x > 300.0, "已前进通过障碍物");
    check(line.valid && line.active == 2, "寻迹重新捕获黑线");
    check(cam_ok, "丢线时相机辅助检测到线");
    std::cout << "------------------------------------------------------------" << std::endl;
    std::cout << "验收: Step 2  " << (ok ? "全部通过" : "有失败") << std::endl;
    return ok ? 0 : 1;
}
