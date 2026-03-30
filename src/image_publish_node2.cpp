/**
 * @file image_publish_node2.cpp
 * @brief ROS2 node for GStreamer camera publishing with accurate GstBuffer PTS timestamps.
 *        GstBuffer PTS = uvcvideo kernel-level timestamp (CLOCK_MONOTONIC, ~1-5ms accuracy).
 *        Replaces this->now() approach which included full pipeline delay (10-50ms).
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
  TimeSyncHelper() { calibrate(); }

  // 11회 샘플 중앙값으로 jitter 제거
  void calibrate()
  {
    std::vector<int64_t> offsets;
    offsets.reserve(11);
    for (int i = 0; i < 11; i++) {
      struct timespec mono_ts, real_ts;
      clock_gettime(CLOCK_MONOTONIC, &mono_ts);
      clock_gettime(CLOCK_REALTIME, &real_ts);
      int64_t mono_ns = mono_ts.tv_sec * 1000000000LL + mono_ts.tv_nsec;
      int64_t real_ns = real_ts.tv_sec * 1000000000LL + real_ts.tv_nsec;
      offsets.push_back(real_ns - mono_ns);
    }
    std::sort(offsets.begin(), offsets.end());
    mono_to_real_offset_ns_ = offsets[offsets.size() / 2];
  }

  rclcpp::Time to_ros_time(GstClockTime pts_ns) const
  {
    int64_t real_ns = static_cast<int64_t>(pts_ns) + mono_to_real_offset_ns_;
    return rclcpp::Time(real_ns, RCL_SYSTEM_TIME);
  }

private:
  int64_t mono_to_real_offset_ns_ = 0;
};

// ---------------------------------------------------------------------------
// ImagePublishNode2
// ---------------------------------------------------------------------------
class ImagePublishNode2 : public rclcpp::Node
{
public:
  ImagePublishNode2()
  : Node("image_publish_node2")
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

    cam_port_  = get_parameter("cam_port").as_string();
    cam_w_     = get_parameter("cam_width").as_int();
    cam_h_     = get_parameter("cam_height").as_int();
    cam_fmt_   = get_parameter("cam_format").as_string();
    out_w_     = get_parameter("out_width").as_int();
    out_h_     = get_parameter("out_height").as_int();
    base_hz_   = get_parameter("base_hz").as_double();
    encoding_  = get_parameter("output_encoding").as_string();

    image_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/arducam/image", rclcpp::SensorDataQoS());

    gst_init(nullptr, nullptr);

    if (!start_pipeline()) {
      RCLCPP_ERROR(get_logger(), "GStreamer pipeline failed to start");
      return;
    }

    RCLCPP_INFO(get_logger(), "GstPTS node ready: %s %dx%d @ %.0fHz",
      encoding_.c_str(), out_w_, out_h_, base_hz_);
  }

  ~ImagePublishNode2()
  {
    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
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
    callbacks.new_sample = &ImagePublishNode2::on_new_sample_cb;
    gst_app_sink_set_callbacks(appsink_, &callbacks, this, nullptr);

    if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
      RCLCPP_ERROR(get_logger(), "Failed to set pipeline to PLAYING");
      return false;
    }
    return true;
  }

  static GstFlowReturn on_new_sample_cb(GstAppSink* sink, gpointer user_data)
  {
    return static_cast<ImagePublishNode2*>(user_data)->on_new_sample(sink);
  }

  GstFlowReturn on_new_sample(GstAppSink* sink)
  {
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_ERROR;

    GstBuffer* buffer = gst_sample_get_buffer(sample);
    GstCaps*   caps   = gst_sample_get_caps(sample);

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

  // 파라미터
  std::string cam_port_, cam_fmt_, encoding_;
  int         cam_w_, cam_h_, out_w_, out_h_;
  double      base_hz_;

  // GStreamer
  GstElement*  pipeline_ = nullptr;
  GstAppSink*  appsink_  = nullptr;

  // 타임스탬프 변환
  TimeSyncHelper time_sync_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImagePublishNode2>());
  rclcpp::shutdown();
  return 0;
}
