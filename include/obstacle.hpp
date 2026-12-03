// =============================================================================
// A 区障碍物：颜色、畸变矫正、PnP 位姿，以及检测结果可视化。
//
// 参数来自 Param/forwardCam/Cam.yaml（3x3 内参 + 5 畸变系数 + 图像尺寸）。
// 方块实际尺寸 100mm × 100mm；PnP 输出以 mm 为单位的位置。
// =============================================================================
#pragma once

#include <opencv2/core.hpp>

#include <string>

class Obstacle
{
public:
    bool found = false;              // 是否检测到障碍物
    int color = 0;                   // 0=未知，1=红，2=黄
    double distance_mm = 0.0;        // PnP 光轴方向距离，mm
    cv::Vec3d position_mm{0, 0, 0};  // PnP 解算的方块中心位置，mm
    cv::Rect box;                    // 图像中的轴对齐框

    cv::Mat camera_matrix;           // 3x3 内参
    cv::Mat distortion_coefficients; // 1x5 畸变系数
    cv::Size image_size;             // 标定图像尺寸

    // 读取完整相机参数文件。
    // path：YAML 路径；返回：读取成功 true。
    bool loadParam(const std::string &path);

    // 从 BGR 图中检测颜色、畸变矫正并 PnP 解算位置。
    // img：输入图像；返回：是否找到。
    bool detect(const cv::Mat &img);

    // 返回一张标出障碍物框、颜色、距离和 PnP 位置的图片。
    // img：原始图像；返回：标注图。
    cv::Mat show(const cv::Mat &img) const;

    // 生成测试用合成图：灰底 + 一个 100mm 方块。
    // color：1=红，2=黄；distance_mm：模拟距离；fx：焦距；canvas：画布尺寸。
    static cv::Mat make(int color, double distance_mm, double fx, cv::Size canvas);
};
