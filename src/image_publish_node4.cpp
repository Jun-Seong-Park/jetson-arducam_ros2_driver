/**
 * @file image_publish_node4.cpp
 * @brief ROS2 GStreamer 카메라 노드 — 10fps 안정화 + 전용 publisher 스레드.
 *
 *  node5와 동일한 코드에서 perf 카운터를 제거한 릴리즈 버전.
 *
 *  타임스탬프 변환:
 *    PTP_time = PTS + base_time + (CLOCK_REALTIME - CLOCK_MONOTONIC) - exposure_time/2
 *      - PTS       : GstBuffer running time (uvcvideo SOF, CLOCK_MONOTONIC 기반)
 *      - base_time : 파이프라인 CLOCK_MONOTONIC 기준 시각
 *      - offset    : REALTIME - MONOTONIC (= PTP master 변환, 매 프레임 실시간 계산)
 *      - half_exp  : mid-exposure 보정 (exposure_time_absolute 파라미터로 자동 계산)
 *
 *  파이프라인:
 *    v4l2src → nvvidconv (compute-hw 선택, 리사이즈+BGRx) → videoconvert (BGR) → appsink
 *
 *  사용 가능 확인 (local-setup 기준):
 *    - nvvidconv       : VIC 기본, compute-hw=1 로 GPU 전환 가능
 *    - videoconvert    : CPU, BGR 3채널 출력용 — nvvidconv는 BGR 미지원
 *    - appsink         : OK
 *    - cudaupload 등   : GStreamer 1.20, CUDA 플러그인 미설치 → 사용 안 함
 */

#include <memory>
#include <string>
#include <ctime>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

// ---------------------------------------------------------------------------
// 프레임 데이터 — GStreamer 콜백에서 publisher 스레드로 전달하는 단위
// ---------------------------------------------------------------------------
struct FrameData
{
  std::vector<uint8_t> data;
  rclcpp::Time         stamp;
  uint32_t             width;
  uint32_t             height;
  uint32_t             stride;
};

// ---------------------------------------------------------------------------
// ImagePublishNode4
// ---------------------------------------------------------------------------
class ImagePublishNode4 : public rclcpp::Node
{
public:
  ImagePublishNode4()
  : Node("image_publish_node4")
  {
    // ── 파라미터 선언 ──────────────────────────────────────────────────────
    declare_parameter<std::string>("cam_port",           "/dev/video0");
    declare_parameter<int>        ("cam_width",          2592);
    declare_parameter<int>        ("cam_height",         1944);
    declare_parameter<std::string>("cam_format",         "YUY2");
    declare_parameter<int>        ("out_width",          1280);
    declare_parameter<int>        ("out_height",         720);
    declare_parameter<double>     ("base_hz",            10.0);
    declare_parameter<std::string>("output_encoding",    "bgr8");
    declare_parameter<int>        ("exposure_time_absolute", 0);
    declare_parameter<int>        ("compute_hw",         0);

    // ── 파라미터 로드 ──────────────────────────────────────────────────────
    cam_port_          = get_parameter("cam_port").as_string();
    cam_w_             = get_parameter("cam_width").as_int();
    cam_h_             = get_parameter("cam_height").as_int();
    cam_fmt_           = get_parameter("cam_format").as_string();
    out_w_             = get_parameter("out_width").as_int();
    out_h_             = get_parameter("out_height").as_int();
    base_hz_           = get_parameter("base_hz").as_double();
    encoding_          = get_parameter("output_encoding").as_string();
    exposure_time_abs_ = get_parameter("exposure_time_absolute").as_int();
    compute_hw_        = get_parameter("compute_hw").as_int();

    // 100µs 단위 → ns 변환 후 절반 (mid-exposure 보정)
    exposure_half_ns_  = static_cast<int64_t>(exposure_time_abs_) * 100000LL / 2;

    // ── Publisher ──────────────────────────────────────────────────────────
    image_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "/arducam/image", rclcpp::SensorDataQoS());

    // ── GStreamer 초기화 및 파이프라인 시작 ────────────────────────────────
    gst_init(nullptr, nullptr);

    if (!start_pipeline()) {
      RCLCPP_ERROR(get_logger(), "GStreamer pipeline failed to start");
      return;
    }

    // ── Publisher 스레드 시작 ──────────────────────────────────────────────
    pub_thread_ = std::thread(&ImagePublishNode4::publisher_loop, this);

    // ── 시작 로그 ──────────────────────────────────────────────────────────
    const char* hw_name[] = {"Default(VIC)", "GPU", "VIC"};
    const char* hw_str = (compute_hw_ >= 0 && compute_hw_ <= 2)
                         ? hw_name[compute_hw_] : "Unknown";

    if (exposure_time_abs_ > 0) {
      RCLCPP_INFO(get_logger(),
        "node4 ready: %s %dx%d @ %.0fHz | compute-hw=%s | "
        "manual exposure: %d×100µs=%.1fms (half=%.2fms)",
        encoding_.c_str(), out_w_, out_h_, base_hz_,
        hw_str,
        exposure_time_abs_,
        static_cast<double>(exposure_time_abs_) * 0.1,
        static_cast<double>(exposure_half_ns_) / 1e6);
    } else {
      RCLCPP_INFO(get_logger(),
        "node4 ready: %s %dx%d @ %.0fHz | compute-hw=%s | auto-exposure",
        encoding_.c_str(), out_w_, out_h_, base_hz_, hw_str);
    }
  }

  ~ImagePublishNode4()
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stop_thread_ = true;
    }
    queue_cv_.notify_all();
    if (pub_thread_.joinable()) {
      pub_thread_.join();
    }

    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
      if (appsink_) {
        gst_object_unref(appsink_);
        appsink_ = nullptr;
      }
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
    }
  }

private:
  // ── PTP 타임스탬프 변환 ──────────────────────────────────────────────────

  rclcpp::Time pts_to_ptp_time(GstClockTime pts_ns) const
  {
    int64_t abs_mono_ns = static_cast<int64_t>(pts_ns) + base_time_ns_;

    struct timespec mono_ts, real_ts;
    clock_gettime(CLOCK_MONOTONIC, &mono_ts);
    clock_gettime(CLOCK_REALTIME,  &real_ts);
    int64_t offset_ns =
      (real_ts.tv_sec * 1000000000LL + real_ts.tv_nsec) -
      (mono_ts.tv_sec * 1000000000LL + mono_ts.tv_nsec);

    int64_t ptp_ns = abs_mono_ns + offset_ns - exposure_half_ns_;
    return rclcpp::Time(ptp_ns, RCL_SYSTEM_TIME);
  }

  // ── GStreamer 파이프라인 ─────────────────────────────────────────────────

  bool start_pipeline()
  {
    const int fps       = static_cast<int>(base_hz_);
    const std::string final_fmt = (encoding_ == "mono8") ? "GRAY8" : "BGR";

    std::string exposure_ctrl = (exposure_time_abs_ > 0)
      ? "c,auto_exposure=1,exposure_time_absolute=" + std::to_string(exposure_time_abs_)
      : "c,auto_exposure=0";

    std::string compute_hw_str = " compute-hw=" + std::to_string(compute_hw_);

    const std::string pipeline_str =
      "v4l2src device=" + cam_port_ +
      " extra-controls=\"" + exposure_ctrl + "\" ! "
      "video/x-raw"
      ", format=" + cam_fmt_ +
      ", width="  + std::to_string(cam_w_) +
      ", height=" + std::to_string(cam_h_) +
      ", framerate=" + std::to_string(fps) + "/1 ! "
      "nvvidconv" + compute_hw_str + " ! "
      "video/x-raw"
      ", format=BGRx"
      ", width="  + std::to_string(out_w_) +
      ", height=" + std::to_string(out_h_) + " ! "
      "videoconvert ! "
      "video/x-raw, format=" + final_fmt + " ! "
      "appsink name=sink emit-signals=true drop=true max-buffers=3 sync=false";

    RCLCPP_INFO(get_logger(), "Pipeline: %s", pipeline_str.c_str());

    GError* err = nullptr;
    pipeline_ = gst_parse_launch(pipeline_str.c_str(), &err);
    if (!pipeline_ || err) {
      RCLCPP_ERROR(get_logger(), "gst_parse_launch failed: %s",
        err ? err->message : "unknown error");
      if (err) g_error_free(err);
      return false;
    }

    appsink_ = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline_), "sink"));
    if (!appsink_) {
      RCLCPP_ERROR(get_logger(), "appsink element not found");
      return false;
    }

    GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
      RCLCPP_ERROR(get_logger(), "Failed to set pipeline to PLAYING");
      return false;
    }

    if (ret == GST_STATE_CHANGE_ASYNC) {
      GstState state;
      GstStateChangeReturn wait_ret = gst_element_get_state(
        pipeline_, &state, nullptr,
        static_cast<GstClockTime>(5) * GST_SECOND);

      if (wait_ret != GST_STATE_CHANGE_SUCCESS) {
        RCLCPP_WARN(get_logger(),
          "Pipeline did not reach PLAYING within 5s (ret=%d) — base_time may be inaccurate",
          static_cast<int>(wait_ret));
      }
    }

    GstClockTime base_time = gst_element_get_base_time(pipeline_);
    base_time_ns_ = static_cast<int64_t>(base_time);
    RCLCPP_INFO(get_logger(), "Pipeline base_time: %.3f s",
      static_cast<double>(base_time) / 1e9);

    // base_time 읽기 완료 후 콜백 등록
    GstAppSinkCallbacks callbacks = {};
    callbacks.new_sample = &ImagePublishNode4::on_new_sample_cb;
    gst_app_sink_set_callbacks(appsink_, &callbacks, this, nullptr);

    return true;
  }

  // ── GStreamer 콜백 ───────────────────────────────────────────────────────

  static GstFlowReturn on_new_sample_cb(GstAppSink* sink, gpointer user_data)
  {
    return static_cast<ImagePublishNode4*>(user_data)->on_new_sample(sink);
  }

  GstFlowReturn on_new_sample(GstAppSink* sink)
  {
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_ERROR;

    GstBuffer* buffer = gst_sample_get_buffer(sample);
    GstCaps*   caps   = gst_sample_get_caps(sample);

    rclcpp::Time stamp;
    const GstClockTime pts = GST_BUFFER_PTS(buffer);
    if (GST_CLOCK_TIME_IS_VALID(pts)) {
      stamp = pts_to_ptp_time(pts);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Invalid GstBuffer PTS — falling back to now()");
      stamp = now();
    }

    validate_timestamp(stamp);

    GstVideoInfo vinfo;
    gst_video_info_from_caps(&vinfo, caps);

    GstMapInfo map;
    if (!gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      gst_sample_unref(sample);
      return GST_FLOW_ERROR;
    }

    FrameData frame;
    frame.stamp  = stamp;
    frame.width  = static_cast<uint32_t>(GST_VIDEO_INFO_WIDTH(&vinfo));
    frame.height = static_cast<uint32_t>(GST_VIDEO_INFO_HEIGHT(&vinfo));
    frame.stride = static_cast<uint32_t>(GST_VIDEO_INFO_PLANE_STRIDE(&vinfo, 0));
    frame.data.assign(map.data, map.data + map.size);

    gst_buffer_unmap(buffer, &map);
    gst_sample_unref(sample);

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      while (frame_queue_.size() >= 2) {
        frame_queue_.pop_front();
      }
      frame_queue_.push_back(std::move(frame));
    }
    queue_cv_.notify_one();

    return GST_FLOW_OK;
  }

  // ── Publisher 스레드 ─────────────────────────────────────────────────────

  void publisher_loop()
  {
    while (true) {
      FrameData frame;

      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock, [this] {
          return !frame_queue_.empty() || stop_thread_;
        });

        if (stop_thread_ && frame_queue_.empty()) break;

        frame = std::move(frame_queue_.front());
        frame_queue_.pop_front();
      }

      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      msg->header.stamp    = frame.stamp;
      msg->header.frame_id = "camera_init";
      msg->height          = frame.height;
      msg->width           = frame.width;
      msg->encoding        = encoding_;
      msg->is_bigendian    = false;
      msg->step            = frame.stride;
      msg->data            = std::move(frame.data);

      image_pub_->publish(std::move(msg));
    }
  }

  // ── 타임스탬프 검증 ──────────────────────────────────────────────────────

  void validate_timestamp(const rclcpp::Time & stamp)
  {
    if (last_stamp_.nanoseconds() > 0) {
      double dt          = (stamp - last_stamp_).seconds();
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

  // ── 멤버 변수 ────────────────────────────────────────────────────────────

  std::string cam_port_, cam_fmt_, encoding_;
  int         cam_w_, cam_h_, out_w_, out_h_;
  double      base_hz_;
  int         exposure_time_abs_ = 0;
  int         compute_hw_        = 0;

  GstElement* pipeline_         = nullptr;
  GstAppSink* appsink_          = nullptr;
  int64_t     base_time_ns_     = 0;
  int64_t     exposure_half_ns_ = 0;

  rclcpp::Time last_stamp_;

  std::thread              pub_thread_;
  std::mutex               queue_mutex_;
  std::condition_variable  queue_cv_;
  std::deque<FrameData>    frame_queue_;
  bool                     stop_thread_ = false;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
};

// ---------------------------------------------------------------------------
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImagePublishNode4>());
  rclcpp::shutdown();
  return 0;
}
