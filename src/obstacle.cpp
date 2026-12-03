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
    constexpr double kObstacleWidthMm = 100.0; // 方块正面宽度
    constexpr double kMinAreaRatio = 0.0015;    // 最小轮廓面积 / 图像面积
    constexpr double kAspectLo = 0.60;          // 俯视可见顶面时高度会变大
    constexpr double kAspectHi = 1.60;
    constexpr double kMinFillRatio = 0.60;      // 轮廓面积 / minAreaRect 面积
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

// 从 BGR 图中检测颜色、畸变矫正、PnP 解算位置，并用正面宽度给出主距离。
bool Obstacle::detect(const cv::Mat &img)
{
    found = false;
    color = 0;
    distance_mm = 0.0;
    pnp_distance_mm = 0.0;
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

    // 红/黄分开，避免合成 mask 后最大轮廓串色
    cv::Mat red1, red2, red, yellow;
    cv::inRange(hsv, cv::Scalar(0, 110, 60), cv::Scalar(10, 255, 255), red1);
    cv::inRange(hsv, cv::Scalar(170, 110, 60), cv::Scalar(180, 255, 255), red2);
    cv::bitwise_or(red1, red2, red);
    cv::inRange(hsv, cv::Scalar(20, 110, 60), cv::Scalar(35, 255, 255), yellow);

    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
    cv::morphologyEx(red, red, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(red, red, cv::MORPH_CLOSE, kernel);
    cv::morphologyEx(yellow, yellow, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(yellow, yellow, cv::MORPH_CLOSE, kernel);

    const double min_area = kMinAreaRatio * static_cast<double>(img.cols) * img.rows;
    double best_area = 0.0;
    int best_color = 0;
    std::vector<cv::Point> best_contour;
    cv::Rect best_box;

    const std::vector<std::pair<cv::Mat, int>> masks = {{red, 1}, {yellow, 2}};
    for (const auto &entry : masks)
    {
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(entry.first, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        for (const auto &c : contours)
        {
            const double area = cv::contourArea(c);
            if (area < min_area) continue;

            const cv::Rect b = cv::boundingRect(c);
            if (b.x <= 1 || b.y <= 1 ||
                b.x + b.width >= img.cols - 1 || b.y + b.height >= img.rows - 1)
                continue; // 贴边说明方块被截断，宽度不代表真实宽度

            const double aspect = static_cast<double>(b.width) / std::max(1, b.height);
            if (aspect < kAspectLo || aspect > kAspectHi) continue;

            const cv::RotatedRect rr = cv::minAreaRect(c);
            const double rect_area = rr.size.width * rr.size.height;
            if (rect_area <= 1.0 || area / rect_area < kMinFillRatio) continue;

            if (area > best_area)
            {
                best_area = area;
                best_color = entry.second;
                best_contour = c;
                best_box = b;
            }
        }
    }
    if (best_area <= 0.0) return false;

    color = best_color;
    box = best_box;

    // 正面宽度主测距（相机俯视露出顶面时，高度会包含顶面，宽度更可靠）
    const double w_px = std::max(1.0, static_cast<double>(best_box.width) - edge_bias_px);
    const double width_distance = K.at<double>(0, 0) * kObstacleWidthMm / w_px;

    // PnP 给出 x/y/z 和姿态；用于辅助/校验，不作为唯一距离依据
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
        std::vector<cv::Point2f> projected;
        cv::projectPoints(object_pts, rvec, tvec, K, cv::Mat(), projected);
        double reproj = 0.0;
        for (size_t i = 0; i < projected.size(); ++i) reproj += cv::norm(projected[i] - undistorted[i]);
        reproj /= static_cast<double>(projected.size());

        const double z = tvec.at<double>(2);
        if (z > 0.0 && reproj < 3.0)
        {
            position_mm = cv::Vec3d(tvec.at<double>(0), tvec.at<double>(1), z);
            pnp_distance_mm = z;
        }
    }

    // 主距离使用宽度测距，PnP 仅提供 x/y/z 参考；避免顶面/角点误差直接污染距离
    distance_mm = width_distance;
    if (position_mm[2] <= 0.0) position_mm = cv::Vec3d(0, 0, distance_mm);

    found = true;
    return true;
}

// 返回一张标出障碍物框、颜色、主距离和 PnP 位置的图片。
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
    char text[200];
    std::snprintf(text, sizeof(text), "%s %.0fmm  PnP %.0f  XYZ(%.0f,%.0f,%.0f)",
                  name.c_str(), distance_mm, pnp_distance_mm, position_mm[0], position_mm[1],
                  position_mm[2]);
    cv::putText(out, text, cv::Point(box.x, std::max(20, box.y - 8)), cv::FONT_HERSHEY_SIMPLEX,
                0.55, color_bgr, 2);
    return out;
}
