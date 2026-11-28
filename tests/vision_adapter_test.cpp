#include <mosas/vision/opencv_vision_detector.hpp>
#include <mosas/vision/vision_recognizer.hpp>

#include "test_support.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace {
/** @return QVGA 原像素搜索及 VGA/SVGA 池化、边缘跟踪和丢失重捕获正确时为 0。 */
int verify_resolution_search() {
    VisionConfig config{{20, 10, 280, 220}, {50, 70, 100, 255, 100, 255},
                        4, 4, 1, 0.5, 0.35};
    VisionRecognizer recognizer(config);
    cv::Mat frame(240, 320, CV_8UC3, cv::Scalar(0, 0, 0));
    frame.at<cv::Vec3b>(47, 63) = {0, 255, 0};
    // 初始 ROI 外更大的目标不能抢占；单像素目标不能被池化稀释。
    cv::rectangle(frame, {2, 2, 8, 8}, {0, 255, 0}, cv::FILLED);
    auto result = recognizer.process(frame);
    CHECK(result.found);
    CHECK(result.blob.x == 63 && result.blob.y == 47);
    CHECK(result.blob.area == 1);
    CHECK(result.next_roi.x == 59 && result.next_roi.y == 43);
    CHECK(result.next_roi.width == 9 && result.next_roi.height == 9);

    cv::rectangle(frame, {250, 180, 10, 10}, {0, 255, 0}, cv::FILLED);
    result = recognizer.process(frame);
    CHECK(result.found && result.blob.area == 1); // 只搜索局部 ROI。
    frame.at<cv::Vec3b>(47, 63) = {0, 0, 0};
    result = recognizer.process(frame);
    CHECK(!result.found && !recognizer.is_tracking());
    CHECK(result.next_roi.x == 20 && result.next_roi.y == 10);
    CHECK(result.next_roi.width == 280 && result.next_roi.height == 220);
    result = recognizer.process(frame);
    CHECK(result.found && result.blob.x == 250 && result.blob.y == 180);
    recognizer.reset();
    CHECK(!recognizer.is_tracking());
    CHECK(recognizer.process(frame).found);

    config.initial_roi = {0, 0, 320, 240};
    VisionRecognizer edge_recognizer(config);
    frame.setTo(cv::Scalar(0, 0, 0));
    frame.at<cv::Vec3b>(239, 319) = {0, 255, 0};
    result = edge_recognizer.process(frame);
    CHECK(result.found);
    CHECK(result.next_roi.x == 315 && result.next_roi.y == 235);
    CHECK(result.next_roi.width == 5 && result.next_roi.height == 5);

    for (const auto& size : {cv::Size(640, 480), cv::Size(800, 600)}) {
        config.initial_roi = {0, 0, size.width, size.height};
        VisionRecognizer pooled_recognizer(config);
        cv::Mat pooled(size, CV_8UC3, cv::Scalar(0, 0, 0));
        pooled.at<cv::Vec3b>(47, 63) = {0, 255, 0};
        CHECK(!pooled_recognizer.process(pooled).found); // 保留半分辨率粗筛行为。
        cv::rectangle(pooled, {size.width - 12, size.height - 12, 12, 12},
                      {0, 255, 0}, cv::FILLED);
        result = pooled_recognizer.process(pooled);
        CHECK(result.found && result.blob.area == 144);
        CHECK(result.blob.x == size.width - 12 && result.blob.y == size.height - 12);
        CHECK(result.next_roi.width == 16 && result.next_roi.height == 16);
        CHECK(pooled_recognizer.process(pooled).found);
        pooled.setTo(cv::Scalar(0, 0, 0));
        result = pooled_recognizer.process(pooled);
        CHECK(!result.found && !pooled_recognizer.is_tracking());
        CHECK(result.next_roi.width == size.width && result.next_roi.height == size.height);
        cv::rectangle(pooled, {size.width - 40, size.height - 40, 12, 12},
                      {0, 255, 0}, cv::FILLED);
        CHECK(pooled_recognizer.process(pooled).found);
    }
    VisionRecognizer defaults;
    result = defaults.process(cv::Mat(600, 800, CV_8UC3, cv::Scalar(0, 0, 0)));
    CHECK(!result.found);
    CHECK(result.next_roi.width == 800 && result.next_roi.height == 600);
    return 0;
}
}  // namespace

int main() {
    CHECK(verify_resolution_search() == 0);
    const VisionConfig config{
        {0, 0, 128, 96},
        {50, 70, 100, 255, 100, 255},
        6,
        4,
        20,
        0.5,
        0.35,
    };
    VisionRecognizer recognizer(config);

    cv::Mat frame(96, 128, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::rectangle(frame, cv::Rect(60, 40, 10, 10), cv::Scalar(0, 255, 0),
                  cv::FILLED);
    const VisionResult found = recognizer.process(frame);
    CHECK(found.found);
    CHECK(found.blob.x == 60);
    CHECK(found.blob.y == 40);
    CHECK(found.blob.width == 10);
    CHECK(found.blob.height == 10);
    CHECK(found.blob.area == 100);
    CHECK_NEAR(found.blob.center_x, 64.5, 1e-12);
    CHECK_NEAR(found.blob.center_y, 44.5, 1e-12);
    CHECK(found.next_roi.x == 54);
    CHECK(found.next_roi.y == 36);
    CHECK(found.next_roi.width == 22);
    CHECK(found.next_roi.height == 18);
    CHECK(recognizer.is_tracking());

    mosas::vision::OpenCvVisionDetector detector(config);
    const auto byte_size = frame.step[0] *
                               static_cast<std::size_t>(frame.rows - 1) +
                           static_cast<std::size_t>(frame.cols) * 3;
    const mosas::domain::ImageView view{
        frame.data, byte_size, frame.cols, frame.rows, frame.step[0],
        mosas::domain::PixelFormat::bgr8};
    mosas::domain::SensorTime frame_time{};
    frame_time.monotonic_ns = 1234;
    const auto adapted = detector.detect(view, 77, frame_time);
    CHECK(adapted.observation.valid);
    CHECK(adapted.observation.reason ==
          mosas::domain::ObservationReason::found);
    CHECK(adapted.observation.source_frame_id == 77);
    CHECK(adapted.observation.time.monotonic_ns == 1234);
    CHECK_NEAR(adapted.observation.center.u, found.blob.center_x, 1e-12);
    CHECK_NEAR(adapted.observation.center.v, found.blob.center_y, 1e-12);
    CHECK(adapted.diagnostics.bounding_box.x == found.blob.x);
    CHECK(adapted.diagnostics.bounding_box.y == found.blob.y);
    CHECK(adapted.diagnostics.bounding_box.width == found.blob.width);
    CHECK(adapted.diagnostics.bounding_box.height == found.blob.height);
    CHECK(adapted.diagnostics.area_pixels == found.blob.area);
    CHECK(adapted.diagnostics.next_search_region.x == found.next_roi.x);
    CHECK(adapted.diagnostics.next_search_region.y == found.next_roi.y);
    CHECK(adapted.diagnostics.next_search_region.width == found.next_roi.width);
    CHECK(adapted.diagnostics.next_search_region.height == found.next_roi.height);

    const cv::Mat empty_frame(96, 128, CV_8UC3, cv::Scalar(0, 0, 0));
    const VisionResult lost = recognizer.process(empty_frame);
    CHECK(!lost.found);
    CHECK(lost.next_roi.x == config.initial_roi.x);
    CHECK(lost.next_roi.y == config.initial_roi.y);
    CHECK(lost.next_roi.width == config.initial_roi.width);
    CHECK(lost.next_roi.height == config.initial_roi.height);
    CHECK(!recognizer.is_tracking());
    const auto adapted_lost = detector.detect(
        {empty_frame.data,
         empty_frame.step[0] * static_cast<std::size_t>(empty_frame.rows - 1) +
             static_cast<std::size_t>(empty_frame.cols) * 3,
         empty_frame.cols, empty_frame.rows, empty_frame.step[0],
         mosas::domain::PixelFormat::bgr8},
        78, frame_time);
    CHECK(!adapted_lost.observation.valid);
    CHECK(adapted_lost.observation.reason ==
          mosas::domain::ObservationReason::not_found);
    CHECK(adapted_lost.diagnostics.next_search_region.x ==
          config.initial_roi.x);

    const cv::Mat invalid_frame;
    const VisionResult invalid = recognizer.process(invalid_frame);
    CHECK(!invalid.found);
    CHECK(invalid.next_roi.x == config.initial_roi.x);
    CHECK(invalid.next_roi.y == config.initial_roi.y);
    CHECK(invalid.next_roi.width == config.initial_roi.width);
    CHECK(invalid.next_roi.height == config.initial_roi.height);
    const auto adapted_invalid = detector.detect(
        {nullptr, 0, 0, 0, 0, mosas::domain::PixelFormat::unknown}, 79,
        frame_time);
    CHECK(!adapted_invalid.observation.valid);
    CHECK(adapted_invalid.observation.reason ==
          mosas::domain::ObservationReason::invalid_frame);
    CHECK(adapted_invalid.diagnostics.next_search_region.x ==
          config.initial_roi.x);
    return 0;
}
