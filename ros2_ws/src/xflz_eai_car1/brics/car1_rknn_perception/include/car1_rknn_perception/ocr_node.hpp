#ifndef CAR1_RKNN_PERCEPTION_OCR_NODE_HPP
#define CAR1_RKNN_PERCEPTION_OCR_NODE_HPP

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include <car1_brics_msgs/msg/ocr_line.hpp>
#include <car1_brics_msgs/msg/ocr_result.hpp>
#include <car1_brics_msgs/srv/ocr_infer.hpp>

#include <opencv2/core.hpp>

#include "ppocr/ppocr_system.h"

namespace car1_rknn_perception
{

class OcrNode : public rclcpp::Node
{
public:
  explicit OcrNode(const rclcpp::NodeOptions & options);
  ~OcrNode() override;

private:
  void rgbCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void handleInfer(
    const std::shared_ptr<car1_brics_msgs::srv::OcrInfer::Request> req,
    std::shared_ptr<car1_brics_msgs::srv::OcrInfer::Response> res);
  bool loadImage(
    const std::shared_ptr<car1_brics_msgs::srv::OcrInfer::Request> & req,
    cv::Mat & out_bgr, std::string & err);
  void publishLoop();  // 定时发布最新帧 OCR 结果（推理忙则跳过本周期）

  // 参数
  std::string rgb_topic_;
  std::string det_model_;
  std::string rec_model_;
  double publish_period_;       // 秒，<=0 关闭周期话题
  float default_conf_threshold_;  // 服务未指定时的置信度阈值

  PaddleOcrEngine engine_;
  bool ready_ = false;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  rclcpp::Service<car1_brics_msgs::srv::OcrInfer>::SharedPtr ocr_srv_;
  rclcpp::Publisher<car1_brics_msgs::msg::OcrResult>::SharedPtr result_pub_;
  rclcpp::TimerBase::SharedPtr pub_timer_;

  std::mutex frame_mutex_;
  cv::Mat latest_frame_bgr_;
  builtin_interfaces::msg::Time latest_frame_stamp_;

  // 推理串行化：service 回调与周期发布共用，避免并发占用 NPU
  std::mutex infer_mutex_;
};

}  // namespace car1_rknn_perception

#endif  // CAR1_RKNN_PERCEPTION_OCR_NODE_HPP
