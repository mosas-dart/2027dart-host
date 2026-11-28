#include <mosas/vision/vision_visualizer.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace {

constexpr double kRadiansToDegrees = 57.29577951308232;
const cv::Scalar kTextColor{255, 255, 255};

bool is_valid_frame(const cv::Mat& frame) {
    return !frame.empty() && frame.rows > 0 && frame.cols > 0 &&
           frame.type() == CV_8UC3;
}

bool use_compact_layout(const cv::Mat& frame) {
    return frame.cols <= 320 && frame.rows <= 240;
}

VisionRoi clip_roi(const VisionRoi& roi, int width, int height) {
    const int left = std::max(0, std::min(roi.x, width));
    const int top = std::max(0, std::min(roi.y, height));
    const int right = std::max(left, std::min(roi.x + roi.width, width));
    const int bottom = std::max(top, std::min(roi.y + roi.height, height));
    return {left, top, right - left, bottom - top};
}

void draw_rectangle(cv::Mat& frame, const VisionRoi& raw_roi,
                    const cv::Scalar& color) {
    const VisionRoi roi = clip_roi(raw_roi, frame.cols, frame.rows);
    if (roi.width <= 0 || roi.height <= 0) {
        return;
    }
    cv::rectangle(frame, cv::Rect(roi.x, roi.y, roi.width, roi.height), color,
                  1);
}

std::string format_value(bool valid, double value, double scale,
                         const char* unit, int precision = 2) {
    if (!valid || !std::isfinite(value)) {
        return "N/A";
    }

    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value * scale << unit;
    return stream.str();
}

std::string format_fps(double value) {
    if (!std::isfinite(value) || value < 0.0) {
        return "N/A";
    }

    std::ostringstream stream;
    stream << std::fixed << std::setprecision(2) << value;
    return stream.str();
}

/**
 * @brief 在指定基线绘制紧凑文字，按实测文本宽度收缩字号，保留左右边距。
 * @param frame 原地绘制的 BGR 图像。
 * @param text 当前行的完整显示文本。
 * @param baseline 文字基线的纵坐标，单位像素。
 */
void draw_compact_line(cv::Mat& frame, const std::string& text, int baseline) {
    constexpr double kFontScale = 0.36;
    const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX,
                                        kFontScale, 1, nullptr);
    const double font_scale = std::min(
        kFontScale, kFontScale * std::max(1, frame.cols - 14) / size.width);
    cv::putText(frame, text, {6, baseline}, cv::FONT_HERSHEY_SIMPLEX,
                font_scale, kTextColor, 1, cv::LINE_AA);
}

/**
 * @brief QVGA 数据分布在上下边缘，保留中心跟踪区域；角度为 deg，角速度为 deg/s。
 * @param frame 原地绘制的 BGR 图像。
 * @param data 同帧引导快照；有效位、数值精度和单位与 VGA 显示一致。
 */
void draw_compact_guidance_overlay(cv::Mat& frame, const VisionOverlayData& data) {
    const std::array<std::string, 4> top_lines{
        "LOS(deg) y=" +
            format_value(data.line_of_sight_valid, data.line_of_sight_q_y_rad,
                         kRadiansToDegrees, "") +
            " z=" + format_value(data.line_of_sight_valid,
                                  data.line_of_sight_q_z_rad, kRadiansToDegrees, ""),
        "dLOS(deg/s) y=" +
            format_value(data.line_of_sight_rate_valid,
                         data.line_of_sight_rate_q_y_rad_s, kRadiansToDegrees, "") +
            " z=" + format_value(data.line_of_sight_rate_valid,
                                  data.line_of_sight_rate_q_z_rad_s,
                                  kRadiansToDegrees, ""),
        "D=" + format_value(data.lever_arm_distance_valid,
                             data.lever_arm_distance_m, 1.0, " m") +
            " FPS=" + format_fps(data.processing_fps),
        "g x=" + format_value(data.body_overload_valid,
                               data.body_overload_x_g, 1.0, "") +
            " y=" + format_value(data.body_overload_valid,
                                  data.body_overload_y_g, 1.0, "") +
            " z=" + format_value(data.body_overload_valid,
                                  data.body_overload_z_g, 1.0, ""),
    };
    const std::array<std::string, 3> bottom_lines{
        "Att(deg) r=" + format_value(data.attitude_valid, data.attitude_roll_rad,
                                     kRadiansToDegrees, "") +
            " p=" + format_value(data.attitude_valid, data.attitude_pitch_rad,
                                  kRadiansToDegrees, ""),
        "Yaw(deg)=" + format_value(data.attitude_valid, data.attitude_yaw_rad,
                                   kRadiansToDegrees, "") +
            " " + (data.attitude_valid
                       ? (data.launched ? "LAUNCHED" : "PRELAUNCH") : "N/A"),
        "Out(deg) r=" + format_value(data.output_attitude_valid,
                                     data.output_attitude_roll_rad,
                                     kRadiansToDegrees, "") +
            " p=" + format_value(data.output_attitude_valid,
                                  data.output_attitude_pitch_rad,
                                  kRadiansToDegrees, ""),
    };
    for (std::size_t index = 0; index < top_lines.size(); ++index) {
        draw_compact_line(frame, top_lines[index],
                          14 + static_cast<int>(index) * 14);
    }
    for (std::size_t index = 0; index < bottom_lines.size(); ++index) {
        draw_compact_line(frame, bottom_lines[index],
                          frame.rows - 56 + static_cast<int>(index) * 14);
    }
}

/**
 * @brief 绘制共用的引导信息面板；距离直接使用同帧补偿快照，不重新积分。
 * @param frame 原地绘制的 BGR888 图像；无效图像保持不变。
 * @param data 当前帧显示快照；补偿距离使用两位小数和 m，无效时显示 N/A。
 */
void draw_guidance_overlay_impl(cv::Mat& frame,
                                const VisionOverlayData& data) {
    if (!is_valid_frame(frame)) {
        return;
    }

    if (use_compact_layout(frame)) {
        draw_compact_guidance_overlay(frame, data);
        return;
    }

    const std::vector<std::string> lines{
        "Inertial LOS(deg): qy " +
            format_value(data.line_of_sight_valid,
                         data.line_of_sight_q_y_rad, kRadiansToDegrees, "") +
            " qz " +
            format_value(data.line_of_sight_valid,
                         data.line_of_sight_q_z_rad, kRadiansToDegrees, ""),
        "Inertial LOS rate(deg/s): qy " +
            format_value(data.line_of_sight_rate_valid,
                         data.line_of_sight_rate_q_y_rad_s,
                         kRadiansToDegrees, "") +
            " qz " +
            format_value(data.line_of_sight_rate_valid,
                         data.line_of_sight_rate_q_z_rad_s,
                         kRadiansToDegrees, ""),
        "Lever-arm distance: " +
            format_value(data.lever_arm_distance_valid,
                         data.lever_arm_distance_m, 1.0, " m"),
        "Body overload(g): x " +
            format_value(data.body_overload_valid, data.body_overload_x_g,
                         1.0, "") +
            " y " +
            format_value(data.body_overload_valid, data.body_overload_y_g,
                         1.0, "") +
            " z " +
            format_value(data.body_overload_valid, data.body_overload_z_g,
                         1.0, ""),
        "Exposure attitude(deg): roll " +
            format_value(data.attitude_valid, data.attitude_roll_rad,
                         kRadiansToDegrees, "") +
            " pitch " +
            format_value(data.attitude_valid, data.attitude_pitch_rad,
                         kRadiansToDegrees, "") +
            " yaw " +
            format_value(data.attitude_valid, data.attitude_yaw_rad,
                         kRadiansToDegrees, "") +
            " phase " +
            (data.attitude_valid ? (data.launched ? "LAUNCHED" : "PRELAUNCH")
                                 : "N/A"),
        "Output attitude(deg): roll " +
            format_value(data.output_attitude_valid, data.output_attitude_roll_rad, kRadiansToDegrees, "") +
            " pitch " + format_value(data.output_attitude_valid, data.output_attitude_pitch_rad, kRadiansToDegrees, ""),
        "Processing FPS: " + format_fps(data.processing_fps),
    };

    constexpr int kPanel_x = 4;
    constexpr int kPanel_y = 4;
    constexpr int kPanel_padding = 7;
    constexpr int kLine_height = 17;
    const int panel_height =
        std::min(kPanel_padding * 2 +
                     static_cast<int>(lines.size()) * kLine_height,
                 frame.rows - kPanel_y - 1);
    if (panel_height <= 0) {
        return;
    }

    // 仅绘制文字，保持原始画面可见，不使用背景矩形遮挡画面。
    for (std::size_t index = 0; index < lines.size(); ++index) {
        const int baseline = kPanel_y + kPanel_padding + 12 +
                             static_cast<int>(index) * kLine_height;
        if (baseline >= frame.rows) {
            break;
        }
        cv::putText(frame, lines[index], {kPanel_x + kPanel_padding, baseline},
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, kTextColor, 1,
                    cv::LINE_AA);
    }
}

}  // namespace

void VisionVisualizer::draw_result(cv::Mat& frame, const VisionResult& result) {
    if (!is_valid_frame(frame)) {
        return;
    }

    try {
        draw_rectangle(frame, result.next_roi, {0, 0, 255});
        const std::string detection_status =
            result.found ? "Target: DETECTED" : "Target: NOT DETECTED";
        cv::putText(frame, detection_status, {6, std::max(18, frame.rows - 8)},
                    cv::FONT_HERSHEY_SIMPLEX,
                    use_compact_layout(frame) ? 0.36 : 0.45, kTextColor, 1,
                    cv::LINE_AA);
        if (!result.found) {
            return;
        }

        draw_rectangle(frame,
                       {result.blob.x, result.blob.y, result.blob.width,
                        result.blob.height},
                       {255, 0, 0});
    } catch (const cv::Exception&) {
        return;
    }
}

void VisionVisualizer::draw_guidance_overlay(
    cv::Mat& frame, const VisionOverlayData& data) {
    try {
        draw_guidance_overlay_impl(frame, data);
    } catch (const cv::Exception&) {
        return;
    }
}
