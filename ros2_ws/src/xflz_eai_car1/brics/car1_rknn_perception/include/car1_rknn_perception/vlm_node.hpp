#ifndef CAR1_RKNN_PERCEPTION__VLM_NODE_HPP_
#define CAR1_RKNN_PERCEPTION__VLM_NODE_HPP_

#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/opencv.hpp>

#include "car1_brics_msgs/srv/vlm_infer.hpp"
#include "image_enc.h"
#include "rkllm.h"

namespace car1_rknn_perception
{

class VlmNode : public rclcpp::Node
{
public:
  explicit VlmNode(const rclcpp::NodeOptions & options);
  ~VlmNode() override;

  // Only public for the C-callback trampoline.
  void appendToken(const char * text);
  void markFinished();
  void markError();

private:
  using VlmInfer = car1_brics_msgs::srv::VlmInfer;

  void rgbCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void handleInfer(
    const std::shared_ptr<VlmInfer::Request> req,
    std::shared_ptr<VlmInfer::Response> res);

  bool loadImage(
    const std::shared_ptr<VlmInfer::Request> & req,
    cv::Mat & out_bgr,
    std::string & err);

  bool encodeImage(const cv::Mat & bgr, float * out_embed);

  void applyChatTemplate(const std::string & system_prompt);

  static cv::Mat expand2square(const cv::Mat & img, const cv::Scalar & bg);

  // Params
  std::string rgb_topic_;
  std::string encoder_model_;
  std::string llm_model_;
  std::string platform_;
  int core_num_{3};
  int max_new_tokens_{512};
  int max_context_len_{4096};
  std::string default_system_prompt_;
  std::string prompt_prefix_;
  std::string prompt_postfix_;
  std::string img_start_tok_;
  std::string img_end_tok_;
  std::string img_content_tok_;
  bool classifier_mode_{false};

  // Handles
  LLMHandle llm_handle_{nullptr};
  rknn_app_context_t rknn_ctx_{};
  bool rknn_ready_{false};

  // Cached latest frame
  std::mutex frame_mutex_;
  cv::Mat latest_frame_bgr_;
  rclcpp::Time latest_frame_stamp_{0, 0, RCL_ROS_TIME};

  // Serialize rkllm_run
  std::mutex infer_mutex_;

  // Per-inference accumulator (guarded by infer_mutex_)
  std::string current_answer_;
  bool current_finished_{false};
  bool current_error_{false};

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  rclcpp::Service<VlmInfer>::SharedPtr infer_srv_;
};

}  // namespace car1_rknn_perception

#endif  // CAR1_RKNN_PERCEPTION__VLM_NODE_HPP_
