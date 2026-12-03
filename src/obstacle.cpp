#include "obstacle.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <string>
#include <vector>

namespace
{
    constexpr double kObstacleWidthMm = 100.0; // 方块实际宽度
    constexpr double kMinArea = 250.0;          // 最小轮廓面积，过滤噪点
}

// 从 BGR 图中检测颜色和距离；结果写回成员，并返回是否找到。
bool Obstacle::detect(const cv::Mat &img, double fx)
{
    found = false;
    color = 0;
    distance_mm = 0.0;
    box = cv::Rect();

    if (img.empty() || fx <= 0.0) return false;

    cv::Mat hsv;
    cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);

    cv::Mat red1, red2, red, yellow, mask;
    cv::inRange(hsv, cv::Scalar(0, 100, 80), cv::Scalar(10, 255, 255), red1);
    cv::inRange(hsv, cv::Scalar(170, 100, 80), cv::Scalar(180, 255, 255), red2);
    cv::bitwise_or(red1, red2, red);
    cv::inRange(hsv, cv::Scalar(20, 100, 80), cv::Scalar(35, 255, 255), yellow);
    cv::bitwise_or(red, yellow, mask);

    std::vector<std::vector<cv::Point> > contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_area = 0.0;
    cv::Rect best_box;
    for (const auto &c : contours)
    {
        const double area = cv::contourArea(c);
        if (area > best_area)
        {
            best_area = area;
            best_box = cv::boundingRect(c);
        }
    }
    if (best_area < kMinArea || best_box.width < 8) return false;

    // 用最大框中心处的颜色判断红/黄
    const cv::Point center(best_box.x + best_box.width / 2, best_box.y + best_box.height / 2);
    const cv::Vec3b hsv_px = hsv.at<cv::Vec3b>(center);
    color = (hsv_px[0] < 12 || hsv_px[0] > 168) ? 1 : 2;
    found = true;
    box = best_box;
    distance_mm = fx * kObstacleWidthMm / std::max(1, best_box.width);
    return true;
}

// 返回一张标出障碍物框、颜色和距离的图片。
cv::Mat Obstacle::show(const cv::Mat &img) const
{
    if (img.empty()) return cv::Mat();

    cv::Mat out = img.clone();
    if (!found)
    {
        cv::putText(out, "Obstacle: none", cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    cv::Scalar(0, 255, 0), 2);
        return out;
    }

    const cv::Scalar color_bgr = (color == 1) ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 255);
    cv::rectangle(out, box, color_bgr, 2);

    const std::string name = (color == 1) ? "RED" : (color == 2 ? "YELLOW" : "UNKNOWN");
    const std::string text = name + " " + std::to_string(static_cast<int>(distance_mm)) + " mm";
    cv::putText(out, text, cv::Point(box.x, std::max(20, box.y - 8)), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                color_bgr, 2);
    return out;
}

// 生成测试用合成图：灰底 + 一个 100mm 方块。
cv::Mat Obstacle::make(int color, double distance_mm, double fx, cv::Size canvas)
{
    cv::Mat img(canvas, CV_8UC3, cv::Scalar(215, 215, 215));
    if (distance_mm <= 0.0 || fx <= 0.0) return img;

    const double w = fx * kObstacleWidthMm / distance_mm;
    const double h = w; // 方块，宽高相同
    const int x = cvRound(canvas.width * 0.5 - w * 0.5);
    const int y = cvRound(canvas.height * 0.85 - h);
    const cv::Scalar bgr = (color == 1) ? cv::Scalar(0, 0, 220) : cv::Scalar(0, 220, 220);

    cv::rectangle(img, cv::Rect(x, y, cvRound(w), cvRound(h)), bgr, cv::FILLED);
    cv::rectangle(img, cv::Rect(x, y, cvRound(w), cvRound(h)), bgr * 0.8, 2);
    return img;
}
