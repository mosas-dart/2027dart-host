/**
 * @file    opencv_image_frame.hpp
 * @brief   声明领域图像帧与 OpenCV Mat 的适配接口。
 * @details 提供 BGR8 图像视图和不复制像素的存储交接。
 * @note    Mat 不拥有像素时，交接需提供外部存储的所有者。
 */

#ifndef MOSAS_VISION_OPENCV_IMAGE_FRAME_HPP
#define MOSAS_VISION_OPENCV_IMAGE_FRAME_HPP

#include <mosas/domain/image_frame.hpp>

#include <memory>

#include <opencv2/core/mat.hpp>

namespace mosas::vision {

cv::Mat make_bgr8_mat_view(const domain::ImageView& image);
cv::Mat make_bgr8_mat_view(domain::ImageFrame& image);

// 转移 Mat 头而不复制像素存储；当 Mat 本身不拥有数据时，
// backing_owner 负责维持外部存储的生命周期。
bool assign_bgr8_mat(domain::ImageFrame* output, cv::Mat image,
                     std::shared_ptr<void> backing_owner = {});

}  // namespace mosas::vision

#endif  // MOSAS_VISION_OPENCV_IMAGE_FRAME_HPP
