#include "car1_rknn_perception/ocr_node.hpp"

#include <chrono>
#include <cstring>
#include <utility>

#include <opencv2/imgcodecs.hpp>

#include <cv_bridge/cv_bridge.h>

namespace car1_rknn_perception
{

OcrNode::OcrNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("ocr_node", options)
{
  rgb_topic_             = declare_parameter<std::string>("rgb_topic", "/ascamera_hp60c/camera_publisher/rgb0/image");
  det_model_             = declare_parameter<std::string>("det_model", "");
  rec_model_             = declare_parameter<std::string>("rec_model", "");
  publish_period_        = declare_parameter<double>("publish_period", 0.0);
  default_conf_threshold_ = declare_parameter<float>("conf_threshold", 0.5f);

  if (det_model_.empty() || rec_model_.empty()) {
    RCLCPP_FATAL(get_logger(), "det_model / rec_model parameters must be set");
    throw std::runtime_error("missing model paths");
  }

  // --- 加载 det + rec 模型 ---
  OcrEngineConfig cfg;
  cfg.det_model = det_model_;
  cfg.rec_model = rec_model_;
  std::string err;
  auto t0 = std::chrono::steady_clock::now();
  if (!engine_.init(cfg, err)) {
    RCLCPP_FATAL(get_logger(), "OCR engine init failed: %s", err.c_str());
    throw std::runtime_error(err);
  }
  ready_ = true;
  RCLCPP_INFO(get_logger(), "OCR models loaded in %ld ms (det=%s, rec=%s)",
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t0).count(),
    det_model_.c_str(), rec_model_.c_str());

  // --- ROS 接口 ---
  rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
    rgb_topic_, rclcpp::SensorDataQoS(),
    std::bind(&OcrNode::rgbCallback, this, std::placeholders::_1));

  ocr_srv_ = create_service<car1_brics_msgs::srv::OcrInfer>(
    "~/ocr",
    std::bind(&OcrNode::handleInfer, this,
              std::placeholders::_1, std::placeholders::_2));

  result_pub_ = create_publisher<car1_brics_msgs::msg::OcrResult>(
    "/brics/ocr_result", rclcpp::SensorDataQoS());

  if (publish_period_ > 0.0) {
    pub_timer_ = create_wall_timer(
      std::chrono::duration<double>(publish_period_),
      std::bind(&OcrNode::publishLoop, this));
    RCLCPP_INFO(get_logger(), "publish /brics/ocr_result every %.1f s", publish_period_);
  }

  RCLCPP_INFO(get_logger(),
    "OCR node ready. rgb_topic=%s   service=%s/ocr   pub=/brics/ocr_result",
    rgb_topic_.c_str(), get_fully_qualified_name());
}

OcrNode::~OcrNode()
{
  if (ready_) {
    // PaddleOcrEngine 析构中释放 rknn 上下文
    ready_ = false;
  }
}

void OcrNode::rgbCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  try {
    auto cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    std::lock_guard<std::mutex> lock(frame_mutex_);
    latest_frame_bgr_ = cv_ptr->image.clone();
    latest_frame_stamp_ = msg->header.stamp;
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "cv_bridge convert failed: %s", e.what());
  }
}

bool OcrNode::loadImage(
  const std::shared_ptr<car1_brics_msgs::srv::OcrInfer::Request> & req,
  cv::Mat & out_bgr, std::string & err)
{
  if (!req->image_path.empty()) {
    cv::Mat img = cv::imread(req->image_path);
    if (img.empty()) {
      err = "cv::imread failed: " + req->image_path;
      return false;
    }
    out_bgr = img;
    return true;
  }
  if (req->image.width > 0 && req->image.height > 0 && !req->image.data.empty()) {
    try {
      auto cv_ptr = cv_bridge::toCvCopy(req->image, "bgr8");
      out_bgr = cv_ptr->image;
      return true;
    } catch (const std::exception & e) {
      err = std::string("cv_bridge failed on request image: ") + e.what();
      return false;
    }
  }
  if (req->use_latest_camera_frame) {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (latest_frame_bgr_.empty()) {
      err = "no camera frame received yet on " + rgb_topic_;
      return false;
    }
    out_bgr = latest_frame_bgr_.clone();
    return true;
  }
  err = "no image source: set image_path, image, or use_latest_camera_frame";
  return false;
}

void OcrNode::handleInfer(
  const std::shared_ptr<car1_brics_msgs::srv::OcrInfer::Request> req,
  std::shared_ptr<car1_brics_msgs::srv::OcrInfer::Response> res)
{
  std::lock_guard<std::mutex> infer_lock(infer_mutex_);

  cv::Mat bgr;
  std::string err;
  if (!loadImage(req, bgr, err)) {
    res->success = false;
    res->error = err;
    RCLCPP_WARN(get_logger(), "loadImage: %s", err.c_str());
    return;
  }

  auto t0 = std::chrono::steady_clock::now();
  std::vector<OcrLineResult> lines;
  if (!engine_.detect(bgr, lines, err)) {
    res->success = false;
    res->error = err;
    RCLCPP_ERROR(get_logger(), "OCR inference failed: %s", err.c_str());
    return;
  }
  auto t1 = std::chrono::steady_clock::now();
  res->infer_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();

  float threshold = req->conf_threshold > 0.0f ? req->conf_threshold : default_conf_threshold_;
  for (const auto & line : lines) {
    if (line.confidence < threshold) continue;
    car1_brics_msgs::msg::OcrLine msg;
    msg.text = line.text;
    msg.confidence = line.confidence;
    for (int i = 0; i < 8; i++) msg.box[i] = line.box[i];
    res->lines.push_back(msg);
  }
  res->success = true;
  res->error = "";

  RCLCPP_INFO(get_logger(), "OCR done: %zu lines, %.1f ms", res->lines.size(), res->infer_ms);
  for (const auto & line : res->lines) {
    RCLCPP_INFO(get_logger(), "  [%.2f] %s", line.confidence, line.text.c_str());
  }
}

void OcrNode::publishLoop()
{
  if (!ready_) return;
  if (!infer_mutex_.try_lock()) return;  // 推理忙则跳过本周期，避免阻塞 executor

  cv::Mat bgr;
  builtin_interfaces::msg::Time stamp;
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (latest_frame_bgr_.empty()) {
      infer_mutex_.unlock();
      return;
    }
    bgr = latest_frame_bgr_.clone();
    stamp = latest_frame_stamp_;
  }

  std::string err;
  std::vector<OcrLineResult> lines;
  if (!engine_.detect(bgr, lines, err)) {
    RCLCPP_ERROR(get_logger(), "publish OCR failed: %s", err.c_str());
    infer_mutex_.unlock();
    return;
  }

  car1_brics_msgs::msg::OcrResult out;
  out.header.stamp = stamp;
  out.header.frame_id = "camera_rgb_optical_frame";
  for (const auto & line : lines) {
    if (line.confidence < default_conf_threshold_) continue;
    car1_brics_msgs::msg::OcrLine msg;
    msg.text = line.text;
    msg.confidence = line.confidence;
    for (int i = 0; i < 8; i++) msg.box[i] = line.box[i];
    out.lines.push_back(msg);
  }
  result_pub_->publish(out);
  infer_mutex_.unlock();
}

}  // namespace car1_rknn_perception
