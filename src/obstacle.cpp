#include "obstacle.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace
{
    constexpr double kObstacleWidthMm = 100.0; // 方块实际宽度
    constexpr double kMinArea = 250.0;          // 最小轮廓面积，过滤噪点
    constexpr double kHalf = kObstacleWidthMm * 0.5;
}

// 把 minAreaRect 的四个点按 TL/TR/BR/BL 排序。
static void orderSquare(const cv::Point2f in[4], cv::Point2f out[4])
{
    int tl = 0, tr = 0, br = 0, bl = 0;
    for (int i = 1; i < 4; ++i)
    {
        if (in[i].x + in[i].y < in[tl].x + in[tl].y) tl = i;
        if (in[i].x + in[i].y > in[br].x + in[br].y) br = i;
        if (in[i].x - in[i].y > in[tr].x - in[tr].y) tr = i;
        if (in[i].x - in[i].y < in[bl].x - in[bl].y) bl = i;
    }
    out[0] = in[tl];
    out[1] = in[tr];
    out[2] = in[br];
    out[3] = in[bl];
}

// 读取完整相机参数文件。
bool Obstacle::loadParam(const std::string &path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) return false;

    fs["camera_matrix"] >> camera_matrix;
    if (camera_matrix.empty()) fs["cameraMatrix"] >> camera_matrix;

    fs["distortion_coefficients"] >> distortion_coefficients;
    if (distortion_coefficients.empty()) fs["distCoeffs"] >> distortion_coefficients;
    if (distortion_coefficients.empty()) distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);

    int w = 0, h = 0;
    fs["image_width"] >> w;
    fs["image_height"] >> h;
    image_size = (w > 0 && h > 0) ? cv::Size(w, h) : cv::Size(1920, 1080);

    return !camera_matrix.empty();
}

// 从 BGR 图中检测颜色、畸变矫正并 PnP 解算位置。
bool Obstacle::detect(const cv::Mat &img)
{
    found = false;
    color = 0;
    distance_mm = 0.0;
    position_mm = cv::Vec3d(0, 0, 0);
    box = cv::Rect();

    if (img.empty() || camera_matrix.empty()) return false;

    // 如果输入图不是标定分辨率，按比例缩放内参
    cv::Mat K = camera_matrix.clone();
    if (image_size.width > 0 && image_size.height > 0 &&
        (img.cols != image_size.width || img.rows != image_size.height))
    {
        const double sx = static_cast<double>(img.cols) / image_size.width;
        const double sy = static_cast<double>(img.rows) / image_size.height;
        K.at<double>(0, 0) *= sx;
        K.at<double>(0, 2) *= sx;
        K.at<double>(1, 1) *= sy;
        K.at<double>(1, 2) *= sy;
    }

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
    std::vector<cv::Point> best_contour;
    cv::Rect best_box;
    for (const auto &c : contours)
    {
        const double area = cv::contourArea(c);
        if (area > best_area)
        {
            best_area = area;
            best_contour = c;
            best_box = cv::boundingRect(c);
        }
    }
    if (best_area < kMinArea || best_box.width < 8) return false;

    const cv::Point center(best_box.x + best_box.width / 2, best_box.y + best_box.height / 2);
    const cv::Vec3b hsv_px = hsv.at<cv::Vec3b>(center);
    color = (hsv_px[0] < 12 || hsv_px[0] > 168) ? 1 : 2;
    box = best_box;

    // 方块 4 角 -> 去畸变 -> PnP
    cv::RotatedRect rr = cv::minAreaRect(best_contour);
    cv::Point2f raw[4], ordered[4];
    rr.points(raw);
    orderSquare(raw, ordered);

    std::vector<cv::Point2f> image_pts(ordered, ordered + 4);
    std::vector<cv::Point2f> undistorted;
    cv::undistortPoints(image_pts, undistorted, K, distortion_coefficients, cv::noArray(), K);

    const std::vector<cv::Point3f> object_pts = {
        {-kHalf, -kHalf, 0.0f},
        { kHalf, -kHalf, 0.0f},
        { kHalf,  kHalf, 0.0f},
        {-kHalf,  kHalf, 0.0f}
    };

    cv::Mat rvec, tvec;
    bool pnp_ok = false;
    try
    {
        pnp_ok = cv::solvePnP(object_pts, undistorted, K, cv::Mat(), rvec, tvec, false,
                              cv::SOLVEPNP_IPPE);
        if (!pnp_ok)
        {
            pnp_ok = cv::solvePnP(object_pts, undistorted, K, cv::Mat(), rvec, tvec, false,
                                  cv::SOLVEPNP_ITERATIVE);
        }
    }
    catch (const cv::Exception &)
    {
        pnp_ok = false;
    }

    if (pnp_ok)
    {
        position_mm = cv::Vec3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
        distance_mm = std::max(0.0, position_mm[2]);
    }
    else
    {
        // PnP 失败时退回宽度测距，至少保证颜色/绕行可用
        distance_mm = K.at<double>(0, 0) * kObstacleWidthMm / std::max(1, best_box.width);
        position_mm = cv::Vec3d(0, 0, distance_mm);
    }

    found = true;
    return true;
}

// 返回一张标出障碍物框、颜色、距离和 PnP 位置的图片。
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
    char text[160];
    std::snprintf(text, sizeof(text), "%s %.0fmm  PnP(%.0f,%.0f,%.0f)",
                  name.c_str(), distance_mm, position_mm[0], position_mm[1], position_mm[2]);
    cv::putText(out, text, cv::Point(box.x, std::max(20, box.y - 8)), cv::FONT_HERSHEY_SIMPLEX,
                0.6, color_bgr, 2);
    return out;
}

// 生成测试用合成图：灰底 + 一个 100mm 方块。
cv::Mat Obstacle::make(int color, double distance_mm, double fx, cv::Size canvas)
{
    cv::Mat img(canvas, CV_8UC3, cv::Scalar(215, 215, 215));
    if (distance_mm <= 0.0 || fx <= 0.0) return img;

    const double w = fx * kObstacleWidthMm / distance_mm;
    const double h = w;
    const int x = cvRound(canvas.width * 0.5 - w * 0.5);
    const int y = cvRound(canvas.height * 0.85 - h);
    const cv::Scalar bgr = (color == 1) ? cv::Scalar(0, 0, 220) : cv::Scalar(0, 220, 220);

    cv::rectangle(img, cv::Rect(x, y, cvRound(w), cvRound(h)), bgr, cv::FILLED);
    cv::rectangle(img, cv::Rect(x, y, cvRound(w), cvRound(h)), bgr * 0.8, 2);
    return img;
}
