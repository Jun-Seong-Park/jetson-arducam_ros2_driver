/**
 * @file image_publish_node3.cpp
 * @brief ROS2 node for GStreamer camera publishing with accurate GstBuffer PTS timestamps.
 *        GstBuffer PTS = uvcvideo kernel-level timestamp (CLOCK_MONOTONIC, ~1-5ms accuracy).
 *
 *        Improvements over node2:
 *        - Periodic clock re-calibration (every recalib_interval_sec)
 *        - Timestamp validation (backward jump / gap detection)
 *        - Proper GstAppSink ref cleanup
 */

#include <algorithm>
#include <memory>
#include <string>
#include <vector>
#include <ctime>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class TimeSyncHelper
{
public:
  /// @param max_step_ns  재캘리브레이션 시 허용할 offset 변화 최대값 (ns).
  ///                     이 값을 초과하면 NTP step 보정으로 간주하고 무시한다.
  explicit TimeSyncHelper(int64_t max_step_ns = 2000000LL)  // 기본 2ms
  : max_step_ns_(max_step_ns)
  {
    calibrate_initial();
  }

  /// 최초 캘리브레이션 — 무조건 적용
  void calibrate_initial()
  {
    mono_to_real_offset_ns_ = sample_offset();
    initialized_ = true;
  }

  /// 주기적 재캘리브레이션 — offset 변화량 제한
  /// @return true: 정상 적용, false: NTP step으로 판단하여 무시
  bool recalibrate()
  {
    int64_t new_offset = sample_offset();
    int64_t delta = new_offset - mono_to_real_offset_ns_;

    if (std::abs(delta) > max_step_ns_) {
      // NTP step 보정 감지 → 기존 offset 유지 (타임스탬프 연속성 보호)
      return false;
    }

    mono_to_real_offset_ns_ = new_offset;
    return true;
  }

  rclcpp::Time to_ros_time(GstClockTime pts_ns) const
  {
    int64_t real_ns = static_cast<int64_t>(pts_ns) + mono_to_real_offset_ns_;
    return rclcpp::Time(real_ns, RCL_SYSTEM_TIME);
  }

  int64_t offset_ns() const { return mono_to_real_offset_ns_; }

private:
  /// 11회 샘플링 후 중앙값 반환
  int64_t sample_offset() const
  {
    constexpr int kSamples = 11;
    std::vector<int64_t> offsets;
    offsets.reserve(kSamples);
    for (int i = 0; i < kSamples; i++) {
      struct timespec mono_ts, real_ts;
      clock_gettime(CLOCK_MONOTONIC, &mono_ts);
      clock_gettime(CLOCK_REALTIME, &real_ts);
      int64_t mono_ns = mono_ts.tv_sec * 1000000000LL + mono_ts.tv_nsec;
      int64_t real_ns = real_ts.tv_sec * 1000000000LL + real_ts.tv_nsec;
      offsets.push_back(real_ns - mono_ns);
    }
    std::sort(offsets.begin(), offsets.end());
    return offsets[offsets.size() / 2];
  }

  int64_t mono_to_real_offset_ns_ = 0;
  int64_t max_step_ns_;
  bool initialized_ = false;
};

// ---------------------------------------------------------------------------
// ImagePublishNode3
// ---------------------------------------------------------------------------
class ImagePublishNode3 : public rclcpp::Node
{
public:
  ImagePublishNode3()
  : Node("image_publish_node3")
  {
    // arducam.yaml 파라미터
    declare_parameter<std::string>("cam_port",    "/dev/video0");
    declare_parameter<int>("cam_width",           2592);
    declare_parameter<int>("cam_height",          1944);
    declare_parameter<std::string>("cam_format",  "YUY2");
    declare_parameter<int>("out_width",           1280);
    declare_parameter<int>("out_height",          720);
    // cam.yaml 파라미터
    declare_parameter<double>("base_hz",          25.0);
    // bgr8: FAST-LIVO2 기본값 / mono8: grayscale
    declare_parameter<std::string>("output_encoding", "bgr8");
    // 클록 재캘리브레이션 주기 (초)
    declare_parameter<double>("recalib_interval_sec", 60.0);
    // 재캘리브레이션 시 허용할 offset 변화 최대값 (ms). 초과 시 NTP step으로 간주하고 무시.
    declare_parameter<double>("recalib_max_step_ms", 2.0);

    cam_port_  = get_parameter("cam_port").as_string();
    cam_w_     = get_parameter("cam_width").as_int();
    cam_h_     = get_parameter("cam_height").as_int();
    cam_fmt_   = get_parameter("cam_format").as_string();
    out_w_     = get_parameter("out_width").as_int();
    out_h_     = get_parameter("out_height").as_int();
    base_hz_   = get_parameter("base_hz").as_double();
    encoding_  = get_parameter("output_encoding").as_string();
    recalib_interval_frames_ =
      static_cast<int>(get_parameter("recalib_interval_sec").as_double() * base_hz_);
    recalib_max_step_ns_ = static_cast<int64_t>(
      get_parameter("recalib_max_step_ms").as_double() * 1000000.0);

    time_sync_ = TimeSyncHelper(recalib_max_step_ns_);

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/arducam/image", rclcpp::SensorDataQoS());

    gst_init(nullptr, nullptr);

    if (!start_pipeline()) {
      RCLCPP_ERROR(get_logger(), "GStreamer pipeline failed to start");
      return;
    }

    RCLCPP_INFO(get_logger(), "GstPTS node3 ready: %s %dx%d @ %.0fHz (recalib every %d frames)",
      encoding_.c_str(), out_w_, out_h_, base_hz_, recalib_interval_frames_);
  }

  ~ImagePublishNode3()
  {
    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
      if (appsink_) {
        gst_object_unref(appsink_);
      }
      gst_object_unref(pipeline_);
    }
  }

private:
  bool start_pipeline()
  {
    // nvvidconv → BGRx → videoconvert → BGR (Jetson HW resize 활용)
    // mono8 요청 시 최종 단계만 GRAY8로 변경
    const std::string final_fmt = (encoding_ == "mono8") ? "GRAY8" : "BGR";
    const int fps = static_cast<int>(base_hz_);

    const std::string pipeline_str =
      "v4l2src device=" + cam_port_ + " ! "
      "video/x-raw, format=" + cam_fmt_ +
      ", width=" + std::to_string(cam_w_) +
      ", height=" + std::to_string(cam_h_) +
      ", framerate=" + std::to_string(fps) + "/1 ! "
      "nvvidconv ! "
      "video/x-raw(memory:NVMM), format=NV12"
      ", width=" + std::to_string(out_w_) +
      ", height=" + std::to_string(out_h_) + " ! "
      "nvvidconv ! video/x-raw, format=BGRx ! "
      "videoconvert ! video/x-raw, format=" + final_fmt + " ! "
      "appsink name=sink emit-signals=true drop=true max-buffers=1 sync=false";

    RCLCPP_INFO(get_logger(), "Pipeline: %s", pipeline_str.c_str());

    GError* err = nullptr;
    pipeline_ = gst_parse_launch(pipeline_str.c_str(), &err);
    if (!pipeline_ || err) {
      RCLCPP_ERROR(get_logger(), "gst_parse_launch: %s",
        err ? err->message : "unknown error");
      if (err) g_error_free(err);
      return false;
    }

    appsink_ = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline_), "sink"));
    if (!appsink_) {
      RCLCPP_ERROR(get_logger(), "appsink element not found in pipeline");
      return false;
    }

    // 새 프레임마다 콜백 호출 (timer 폴링보다 낮은 지연)
    GstAppSinkCallbacks callbacks = {};
    callbacks.new_sample = &ImagePublishNode3::on_new_sample_cb;
    gst_app_sink_set_callbacks(appsink_, &callbacks, this, nullptr);

    if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
      RCLCPP_ERROR(get_logger(), "Failed to set pipeline to PLAYING");
      return false;
    }
    return true;
  }

  static GstFlowReturn on_new_sample_cb(GstAppSink* sink, gpointer user_data)
  {
    return static_cast<ImagePublishNode3*>(user_data)->on_new_sample(sink);
  }

  GstFlowReturn on_new_sample(GstAppSink* sink)
  {
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_ERROR;

    GstBuffer* buffer = gst_sample_get_buffer(sample);
    GstCaps*   caps   = gst_sample_get_caps(sample);

    // 주기적 클록 재캘리브레이션 (NTP 드리프트 대응)
    if (++frame_count_ % recalib_interval_frames_ == 0) {
      if (time_sync_.recalibrate()) {
        RCLCPP_DEBUG(get_logger(), "Clock re-calibrated at frame %d", frame_count_);
      } else {
        RCLCPP_WARN(get_logger(),
          "Clock recalib skipped at frame %d: NTP step detected (offset delta > %.1fms)",
          frame_count_, recalib_max_step_ns_ / 1000000.0);
      }
    }

    // GstBuffer PTS (CLOCK_MONOTONIC, ns) → ROS time
    rclcpp::Time stamp;
    const GstClockTime pts = GST_BUFFER_PTS(buffer);
    if (GST_CLOCK_TIME_IS_VALID(pts)) {
      stamp = time_sync_.to_ros_time(pts);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Invalid GstBuffer PTS — falling back to now()");
      stamp = now();
    }

    // 타임스탬프 검증
    validate_timestamp(stamp);

    // caps 에서 실제 출력 해상도 읽기
    const GstStructure* s = gst_caps_get_structure(caps, 0);
    int width = 0, height = 0;
    gst_structure_get_int(s, "width",  &width);
    gst_structure_get_int(s, "height", &height);

    GstMapInfo map;
    if (!gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      gst_sample_unref(sample);
      return GST_FLOW_ERROR;
    }

    auto msg = std::make_unique<sensor_msgs::msg::Image>();
    msg->header.stamp    = stamp;
    msg->header.frame_id = "camera_init";
    msg->height          = static_cast<uint32_t>(height);
    msg->width           = static_cast<uint32_t>(width);
    msg->encoding        = encoding_;
    msg->is_bigendian    = false;
    msg->step            = (encoding_ == "mono8")
                             ? static_cast<uint32_t>(width)
                             : static_cast<uint32_t>(width * 3);
    msg->data.assign(map.data, map.data + map.size);

    gst_buffer_unmap(buffer, &map);
    gst_sample_unref(sample);

    image_pub_->publish(std::move(msg));
    return GST_FLOW_OK;
  }

  void validate_timestamp(const rclcpp::Time & stamp)
  {
    if (last_stamp_.nanoseconds() > 0) {
      double dt = (stamp - last_stamp_).seconds();
      double expected_dt = 1.0 / base_hz_;
      if (dt < 0) {
        RCLCPP_ERROR(get_logger(), "Timestamp went backwards! dt=%.3fms", dt * 1000);
      } else if (dt > expected_dt * 3.0) {
        RCLCPP_WARN(get_logger(), "Timestamp gap: %.1fms (expected ~%.1fms)",
          dt * 1000, expected_dt * 1000);
      }
    }
    last_stamp_ = stamp;
  }

  // 파라미터
  std::string cam_port_, cam_fmt_, encoding_;
  int         cam_w_, cam_h_, out_w_, out_h_;
  double      base_hz_;
  int         recalib_interval_frames_ = 1500;
  int64_t     recalib_max_step_ns_ = 2000000LL;  // 2ms

  // GStreamer
  GstElement*  pipeline_ = nullptr;
  GstAppSink*  appsink_  = nullptr;

  // 타임스탬프 변환 및 검증
  TimeSyncHelper time_sync_;
  rclcpp::Time   last_stamp_;
  int            frame_count_ = 0;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImagePublishNode3>());
  rclcpp::shutdown();
  return 0;
}
