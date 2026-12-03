// =============================================================================
// A 区障碍物：颜色 + 距离检测，以及检测结果的可视化。
//
// 坐标/距离约定：
// - 障碍物为 100mm × 100mm 方块；
// - distance_mm 由成像宽度反推：distance = fx * 100 / box.width；
// - color：1=红，2=黄，0=未知。
// =============================================================================
#pragma once

#include <opencv2/core.hpp>

class Obstacle
{
public:
    bool found = false;          // 是否检测到障碍物
    int color = 0;               // 0=未知，1=红，2=黄
    double distance_mm = 0.0;    // 估计距离，mm
    cv::Rect box;                // 障碍物在图像中的框

    // 从 BGR 图中检测颜色和距离；结果写回成员，并返回是否找到。
    // img：输入图像；fx：相机焦距（像素）。
    bool detect(const cv::Mat &img, double fx);

    // 返回一张标出障碍物框、颜色和距离的图片。
    // img：原始图像；返回：标注后的图像（不修改原图）。
    cv::Mat show(const cv::Mat &img) const;

    // 生成测试用合成图：灰底 + 一个 100mm 方块。
    // color：1=红，2=黄；distance_mm：模拟距离；fx：焦距；canvas：画布尺寸。
    static cv::Mat make(int color, double distance_mm, double fx, cv::Size canvas);
};
