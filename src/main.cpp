// =============================================================================
// Step 2 验收测试：摄像头接近物块
//
// 功能：
// - 打开相机，实时检测红/黄物块；
// - 窗口中框出物块，显示颜色、距离、PnP 位置和决策；
// - 窗口底部滚动显示日志（时间戳 + 帧内容）；
// - 同时追加写入 acceptance_log.txt。
//
// 运行：直接运行 target step2，不需要命令行参数。
// =============================================================================

#include "obstacle.hpp"

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <fstream>
#include <iostream>
#include <string>

#ifndef STEP2_SOURCE_DIR
#define STEP2_SOURCE_DIR "."
#endif

// =============================================================================
// 可调整参数
// =============================================================================
const std::string kCameraSource = "/dev/video4";
const std::string kParamPath =
    std::string(STEP2_SOURCE_DIR) + "/Param/forwardCam/cameraCalib_1.yml";
const std::string kLogPath = std::string(STEP2_SOURCE_DIR) + "/acceptance_log.txt";

const double kStopDistanceMm = 200.0;   // 距障碍物约 20cm 停止
const double kAvoidDistanceMm = 1200.0; // 进入该距离后决定左/右绕
const int kLogEveryFrames = 30;         // 至少每秒记一条日志
const int kWindowLogLines = 5;          // 窗口底部保留几行日志

const char *kWindowName = "Step2 Acceptance";

// 决策。
enum class Decision
{
    NoTarget,
    Forward,
    AvoidLeft,
    AvoidRight,
    Stop,
    Hold
};

// 决策名，用于窗口和日志。
const char *decisionName(Decision d)
{
    switch (d)
    {
        case Decision::NoTarget: return "NO_TARGET";
        case Decision::Forward: return "FORWARD";
        case Decision::AvoidLeft: return "AVOID_LEFT";
        case Decision::AvoidRight: return "AVOID_RIGHT";
        case Decision::Stop: return "STOP";
        case Decision::Hold: return "HOLD";
        default: return "UNKNOWN";
    }
}

// 根据障碍物结果做决策。
Decision decide(const Obstacle &obs)
{
    if (!obs.found) return Decision::NoTarget;
    if (obs.distance_mm <= kStopDistanceMm) return Decision::Stop;
    if (obs.distance_mm > kAvoidDistanceMm) return Decision::Forward;
    if (obs.color == 1) return Decision::AvoidLeft;
    if (obs.color == 2) return Decision::AvoidRight;
    return Decision::Hold;
}

// 生成带毫秒的时间戳。
std::string timestamp()
{
    const auto now = std::chrono::system_clock::now();
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    localtime_r(&t, &tm);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        now.time_since_epoch()) %
                    1000;

    char buf[64];
    std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03lld",
                  tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec,
                  static_cast<long long>(ms.count()));
    return buf;
}

// 生成一条日志：时间戳 + 决策帧内容。
std::string makeLogLine(int frameIndex, const Obstacle &obs, Decision decision, const std::string &ts)
{
    char buf[320];
    std::snprintf(buf, sizeof(buf),
                  "%s frame=%d decision=%s color=%s dist=%.0fmm box=(%d,%d,%d,%d) "
                  "pnp=(%.0f,%.0f,%.0f)",
                  ts.c_str(), frameIndex, decisionName(decision),
                  obs.color == 1 ? "RED" : obs.color == 2 ? "YELLOW" : "UNKNOWN", obs.distance_mm,
                  obs.box.x, obs.box.y, obs.box.width, obs.box.height, obs.position_mm[0],
                  obs.position_mm[1], obs.position_mm[2]);
    return buf;
}

// 在窗口底部画日志面板。
void drawLogs(cv::Mat &img, const std::deque<std::string> &lines)
{
    const int line_h = 22;
    const int panel_h = static_cast<int>(lines.size()) * line_h + 10;
    const int y0 = std::max(0, img.rows - panel_h);
    cv::rectangle(img, cv::Rect(0, y0, img.cols, img.rows - y0), cv::Scalar(0, 0, 0),
                  cv::FILLED);
    for (size_t i = 0; i < lines.size(); ++i)
    {
        cv::putText(img, lines[i], cv::Point(8, y0 + 20 + static_cast<int>(i) * line_h),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1,
                    cv::LINE_AA);
    }
}

int main()
{
    if (std::getenv("DISPLAY") == nullptr)
    {
        std::cerr << "没有 DISPLAY，无法打开验收窗口" << std::endl;
        return 1;
    }

    Obstacle obs;
    if (!obs.loadParam(kParamPath))
    {
        std::cerr << "读取相机参数失败: " << kParamPath << std::endl;
        return 1;
    }

    cv::VideoCapture cap;
    if (kCameraSource.find_first_not_of("0123456789") == std::string::npos)
        cap.open(std::stoi(kCameraSource), cv::CAP_V4L2);
    else
        cap.open(kCameraSource, cv::CAP_V4L2);
    if (!cap.isOpened())
    {
        std::cerr << "无法打开相机: " << kCameraSource << std::endl;
        return 1;
    }

    cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    cap.set(cv::CAP_PROP_FRAME_WIDTH, obs.image_size.width);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, obs.image_size.height);
    cap.set(cv::CAP_PROP_FPS, 30);
    cap.set(cv::CAP_PROP_AUTOFOCUS, 0);
    cap.set(cv::CAP_PROP_BUFFERSIZE, 1);

    std::cout << "相机: " << kCameraSource << "  参数: " << kParamPath << "  "
              << obs.image_size.width << "x" << obs.image_size.height << std::endl;
    std::cout << "q/ESC 退出，s 保存截图" << std::endl;

    std::ofstream log(kLogPath, std::ios::app);
    if (!log.is_open()) std::cerr << "无法写入日志: " << kLogPath << std::endl;

    cv::namedWindow(kWindowName, cv::WINDOW_NORMAL);
    std::deque<std::string> windowLogs;
    Decision last_decision = Decision::NoTarget;
    int frame_index = 0;

    while (true)
    {
        cv::Mat frame;
        cap >> frame;
        if (frame.empty())
        {
            std::cerr << "读取相机失败" << std::endl;
            break;
        }
        if (frame.cols != obs.image_size.width || frame.rows != obs.image_size.height)
        {
            std::cerr << "相机分辨率 " << frame.cols << "x" << frame.rows << " 与内参 "
                      << obs.image_size.width << "x" << obs.image_size.height << " 不一致"
                      << std::endl;
            break;
        }

        obs.detect(frame);
        const Decision decision = decide(obs);

        cv::Mat shown = obs.show(frame);
        const cv::Scalar decision_color = (decision == Decision::Stop) ? cv::Scalar(0, 0, 255)
                                            : (decision == Decision::NoTarget) ? cv::Scalar(0, 0, 255)
                                                                               : cv::Scalar(0, 255, 0);
        cv::putText(shown, std::string("DECISION: ") + decisionName(decision), cv::Point(20, 100),
                    cv::FONT_HERSHEY_SIMPLEX, 1.1, decision_color, 3);

        // 决策变化时记录，或每 30 帧记录一次当前帧内容。
        if (decision != last_decision || frame_index % kLogEveryFrames == 0)
        {
            const std::string ts = timestamp();
            const std::string line = makeLogLine(frame_index, obs, decision, ts);
            std::cout << line << std::endl;
            if (log.is_open()) log << line << std::endl;
            windowLogs.push_back(line);
            while (windowLogs.size() > static_cast<size_t>(kWindowLogLines)) windowLogs.pop_front();
            last_decision = decision;
        }

        drawLogs(shown, windowLogs);
        cv::imshow(kWindowName, shown);
        const int key = cv::waitKey(1);
        if (key == 27 || key == 'q') break;
        if (key == 's')
        {
            if (cv::imwrite("acceptance_shot.png", shown))
                std::cout << "已保存 acceptance_shot.png" << std::endl;
        }
        ++frame_index;
    }

    cap.release();
    cv::destroyWindow(kWindowName);
    return 0;
}
