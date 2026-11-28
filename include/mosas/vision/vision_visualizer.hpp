/**
 * @file    vision_visualizer.hpp
 * @brief   声明 OpenCV 图像上的视觉结果绘制接口。
 * @details 在调用方提供的图像上绘制识别结果与叠加信息。
 */

#ifndef VISION_VISUALIZER_HPP
#define VISION_VISUALIZER_HPP

#include <mosas/vision/vision_types.hpp>

#include <opencv2/core/mat.hpp>

class VisionVisualizer {
public:
    /**
     * @brief 在 BGR888 帧上绘制搜索 ROI、目标框和白色目标状态文字。
     * @param frame 原地绘制的 BGR 图像；无效图像保持不变。
     * @param result 当前帧的检测结果；不绘制参考圆或目标中心标记。
     */
    static void draw_result(cv::Mat& frame, const VisionResult& result);

    /**
     * @brief 绘制白色引导、姿态及状态文字，不绘制中心姿态十字。
     * @note 宽不超过 320 且高不超过 240 时使用上下分区紧凑标签，
     *       文字按行宽适配；较大画幅保持原有左上角布局。
     * @param frame 原地绘制的 BGR 图像；无效图像保持不变。
     * @param data 当前帧的引导、姿态和杆臂补偿距离快照；距离单位 m，显示两位小数或 N/A。
     */
    static void draw_guidance_overlay(cv::Mat& frame,
                                      const VisionOverlayData& data);
};

#endif  // VISION_VISUALIZER_HPP
