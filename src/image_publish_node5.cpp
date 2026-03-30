/**
 * @file image_publish_node5.cpp
 * @brief ROS2 GStreamer 카메라 노드 — 10fps 안정화 + 전용 publisher 스레드.
 *
 *  node4 대비 변경사항:
 *    1. max-buffers=3  : appsink 버퍼 확대 → GStreamer 레벨 frame drop 감소
 *    2. publisher 스레드 분리 : GStreamer 콜백은 memcpy + enqueue만 수행 → 콜백 즉시 반환
 *    3. base_time 읽기 전 PLAYING 완료 대기 (live source async state change 해결)
 *    4. compute_hw 파라미터 : 0=Default/VIC, 1=GPU, 2=VIC(명시)
 *
 *  타임스탬프 변환 (node4와 동일):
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
 *    - nvvidconv       : ✅ (VIC 기본, compute-hw=1 로 GPU 전환 가능)
 *    - videoconvert    : ✅ (CPU, BGR 3채널 출력용 — nvvidconv는 BGR 미지원)
 *    - appsink         : ✅
 *    - cudaupload 등   : ❌ (GStreamer 1.20, CUDA 플러그인 미설치 → 사용 안 함)
 */

#include <memory>
#include <string>
#include <ctime>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <atomic>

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
// ImagePublishNode5
// ---------------------------------------------------------------------------
class ImagePublishNode5 : public rclcpp::Node
{
public:
  ImagePublishNode5()
  : Node("image_publish_node5")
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
    // exposure_time_absolute: V4L2 단위 (100µs). 0 = auto-exposure 유지.
    // >0 이면 수동 모드 전환 + exposure_half_ns_ 자동 계산.
    declare_parameter<int>        ("exposure_time_absolute", 0);
    // compute_hw: nvvidconv 처리 엔진. 0=Default(VIC), 1=GPU, 2=VIC(명시)
    // Jetson local-setup: VIC(기본)이 전력 효율 우수, GPU는 고해상도 시 빠를 수 있음.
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
    pub_thread_ = std::thread(&ImagePublishNode5::publisher_loop, this);

    // ── 시작 로그 ──────────────────────────────────────────────────────────
    const char* hw_name[] = {"Default(VIC)", "GPU", "VIC"};
    const char* hw_str = (compute_hw_ >= 0 && compute_hw_ <= 2)
                         ? hw_name[compute_hw_] : "Unknown";

    if (exposure_time_abs_ > 0) {
      RCLCPP_INFO(get_logger(),
        "node5 ready: %s %dx%d @ %.0fHz | compute-hw=%s | "
        "manual exposure: %d×100µs=%.1fms (half=%.2fms)",
        encoding_.c_str(), out_w_, out_h_, base_hz_,
        hw_str,
        exposure_time_abs_,
        static_cast<double>(exposure_time_abs_) * 0.1,
        static_cast<double>(exposure_half_ns_) / 1e6);
    } else {
      RCLCPP_INFO(get_logger(),
        "node5 ready: %s %dx%d @ %.0fHz | compute-hw=%s | auto-exposure",
        encoding_.c_str(), out_w_, out_h_, base_hz_, hw_str);
    }
  }

  ~ImagePublishNode5()
  {
    // 1. publisher 스레드 종료
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stop_thread_ = true;
    }
    queue_cv_.notify_all();
    if (pub_thread_.joinable()) {
      pub_thread_.join();
    }

    // 2. GStreamer 파이프라인 종료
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

  /// GstBuffer PTS (running time) → PTP 시각 (= Jetson CLOCK_REALTIME)
  /// 매 프레임 실시간 계산 — 캐시 없음, NTP step 영향 없음
  rclcpp::Time pts_to_ptp_time(GstClockTime pts_ns) const
  {
    // 1. running time → absolute MONOTONIC
    int64_t abs_mono_ns = static_cast<int64_t>(pts_ns) + base_time_ns_;

    // 2. REALTIME - MONOTONIC offset (= PTP 변환)
    struct timespec mono_ts, real_ts;
    clock_gettime(CLOCK_MONOTONIC, &mono_ts);
    clock_gettime(CLOCK_REALTIME,  &real_ts);
    int64_t offset_ns =
      (real_ts.tv_sec * 1000000000LL + real_ts.tv_nsec) -
      (mono_ts.tv_sec * 1000000000LL + mono_ts.tv_nsec);

    // 3. PTP time = abs_mono + offset - exposure_half (mid-exposure 보정)
    int64_t ptp_ns = abs_mono_ns + offset_ns - exposure_half_ns_;
    return rclcpp::Time(ptp_ns, RCL_SYSTEM_TIME);
  }

  // ── GStreamer 파이프라인 ─────────────────────────────────────────────────

  bool start_pipeline()
  {
    const int fps       = static_cast<int>(base_hz_);
    const std::string final_fmt = (encoding_ == "mono8") ? "GRAY8" : "BGR";

    // 노출 제어: 수동(1) 또는 자동(0)
    std::string exposure_ctrl = (exposure_time_abs_ > 0)
      ? "c,auto_exposure=1,exposure_time_absolute=" + std::to_string(exposure_time_abs_)
      : "c,auto_exposure=0";

    // nvvidconv compute-hw 옵션
    // local-setup 확인: 0=Default/VIC, 1=GPU, 2=VIC
    // BGR(3채널)은 nvvidconv 미지원 → BGRx 출력 후 videoconvert 로 BGR 변환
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
      // max-buffers=3: 콜백 처리 중에도 최대 3프레임 버퍼링 → frame drop 감소
      // drop=true: 버퍼가 꽉 차면 오래된 프레임을 drop (최신 프레임 우선)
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

    // 콜백을 등록하기 전에 PLAYING 상태로 전이하고 base_time을 먼저 읽는다.
    // 콜백을 먼저 등록하면 gst_element_get_state() 대기 중에 첫 프레임 콜백이
    // base_time_ns_=0 상태로 실행되어 타임스탬프가 크게 틀어진다.
    GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
      RCLCPP_ERROR(get_logger(), "Failed to set pipeline to PLAYING");
      return false;
    }

    // live source(v4l2src)는 ASYNC 상태 전이 → 완료될 때까지 대기 후 base_time 읽기
    if (ret == GST_STATE_CHANGE_ASYNC) {
      GstState state;
      GstStateChangeReturn wait_ret = gst_element_get_state(
        pipeline_, &state, nullptr,
        static_cast<GstClockTime>(5) * GST_SECOND);  // 최대 5초 대기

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

    // base_time 읽기 완료 후 콜백 등록 — 이 시점부터 타임스탬프 변환이 정확함
    GstAppSinkCallbacks callbacks = {};
    callbacks.new_sample = &ImagePublishNode5::on_new_sample_cb;
    gst_app_sink_set_callbacks(appsink_, &callbacks, this, nullptr);

    return true;
  }

  // ── GStreamer 콜백 ───────────────────────────────────────────────────────
  // 역할: PTS 변환 + 데이터 복사 + 큐 enqueue → 즉시 반환
  // ROS2 publish는 publisher 스레드에서 수행

  static GstFlowReturn on_new_sample_cb(GstAppSink* sink, gpointer user_data)
  {
    return static_cast<ImagePublishNode5*>(user_data)->on_new_sample(sink);
  }

  GstFlowReturn on_new_sample(GstAppSink* sink)
  {
    GstSample* sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_ERROR;

    GstBuffer* buffer = gst_sample_get_buffer(sample);
    GstCaps*   caps   = gst_sample_get_caps(sample);

    // ── 타임스탬프 ────────────────────────────────────────────────────────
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
    ++cb_count_;

    // ── 비디오 정보 ───────────────────────────────────────────────────────
    GstVideoInfo vinfo;
    gst_video_info_from_caps(&vinfo, caps);

    // ── 데이터 복사 (buffer_map 후 즉시 복사 → unmap) ────────────────────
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
    gst_sample_unref(sample);  // GStreamer 리소스 즉시 반환

    // ── 큐에 enqueue ─────────────────────────────────────────────────────
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      // 큐가 2프레임 이상 쌓이면 가장 오래된 것 제거 (최신 프레임 우선)
      while (frame_queue_.size() >= 2) {
        frame_queue_.pop_front();
      }
      frame_queue_.push_back(std::move(frame));
    }
    queue_cv_.notify_one();

    return GST_FLOW_OK;
  }

  // ── Publisher 스레드 ─────────────────────────────────────────────────────
  // GStreamer 콜백과 분리된 스레드에서 ROS2 publish 수행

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
      msg->data            = std::move(frame.data);  // zero-copy move

      image_pub_->publish(std::move(msg));
      ++pub_count_;

      // 5초마다 콜백 수신/publish 횟수 비교 로그
      auto now_tp = std::chrono::steady_clock::now();
      double elapsed = std::chrono::duration<double>(now_tp - count_start_).count();
      if (elapsed >= 5.0) {
        uint64_t cb  = cb_count_.load();
        uint64_t pub = pub_count_;
        RCLCPP_INFO(get_logger(),
          "[perf] %.1fs — callback: %lu (%.1f fps), publish: %lu (%.1f fps), dropped: %lu",
          elapsed, cb, cb / elapsed, pub, pub / elapsed, cb - pub);
        cb_count_  = 0;
        pub_count_ = 0;
        count_start_ = now_tp;
      }
    }
  }

  // ── 타임스탬프 검증 ──────────────────────────────────────────────────────
  // GStreamer 콜백 스레드에서만 호출 (thread-safe)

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

  // 파라미터
  std::string cam_port_, cam_fmt_, encoding_;
  int         cam_w_, cam_h_, out_w_, out_h_;
  double      base_hz_;
  int         exposure_time_abs_ = 0;
  int         compute_hw_        = 0;

  // GStreamer
  GstElement* pipeline_         = nullptr;
  GstAppSink* appsink_          = nullptr;
  int64_t     base_time_ns_     = 0;
  int64_t     exposure_half_ns_ = 0;

  // 타임스탬프 검증 (콜백 스레드 전용)
  rclcpp::Time last_stamp_;

  // Publisher 스레드
  std::thread              pub_thread_;
  std::mutex               queue_mutex_;
  std::condition_variable  queue_cv_;
  std::deque<FrameData>    frame_queue_;
  bool                     stop_thread_ = false;

  // 성능 카운터
  std::atomic<uint64_t> cb_count_{0};       // GStreamer 콜백 수신 횟수
  uint64_t              pub_count_ = 0;     // ROS2 publish 횟수 (pub 스레드 전용)
  std::chrono::steady_clock::time_point count_start_ = std::chrono::steady_clock::now();

  // ROS2
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
};

// ---------------------------------------------------------------------------
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImagePublishNode5>());
  rclcpp::shutdown();
  return 0;
}
