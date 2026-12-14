#include "car1_rknn_perception/vlm_node.hpp"

#include <chrono>
#include <cstring>
#include <fstream>
#include <regex>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>

namespace car1_rknn_perception
{

namespace
{
int rkllmResultCallback(RKLLMResult * result, void * userdata, LLMCallState state)
{
  auto * node = static_cast<VlmNode *>(userdata);
  if (state == RKLLM_RUN_NORMAL) {
    if (result && result->text) {
      node->appendToken(result->text);
    }
  } else if (state == RKLLM_RUN_FINISH) {
    node->markFinished();
  } else if (state == RKLLM_RUN_ERROR) {
    node->markError();
  }
  return 0;
}
}  // namespace

VlmNode::VlmNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("vlm_classifier", options)
{
  rgb_topic_             = declare_parameter<std::string>("rgb_topic", "/ascamera_hp60c/camera_publisher/rgb0/image");
  encoder_model_         = declare_parameter<std::string>("encoder_model", "");
  llm_model_             = declare_parameter<std::string>("llm_model", "");
  platform_              = declare_parameter<std::string>("platform", "rk3576");
  core_num_              = declare_parameter<int>("core_num", 3);
  max_new_tokens_        = declare_parameter<int>("max_new_tokens", 512);
  max_context_len_       = declare_parameter<int>("max_context_len", 4096);
  default_system_prompt_ = declare_parameter<std::string>("default_system_prompt", "");
  prompt_prefix_         = declare_parameter<std::string>("prompt_prefix",  "<|im_start|>user\n");
  prompt_postfix_        = declare_parameter<std::string>("prompt_postfix", "<|im_end|>\n<|im_start|>assistant\n");
  img_start_tok_         = declare_parameter<std::string>("img_start",   "<|vision_start|>");
  img_end_tok_           = declare_parameter<std::string>("img_end",     "<|vision_end|>");
  img_content_tok_       = declare_parameter<std::string>("img_content", "<|image_pad|>");
  classifier_mode_       = declare_parameter<bool>("classifier_mode", false);

  if (encoder_model_.empty() || llm_model_.empty()) {
    RCLCPP_FATAL(get_logger(), "encoder_model / llm_model parameters must be set");
    throw std::runtime_error("missing model paths");
  }

  // --- LLM init ---
  RKLLMParam llm_param = rkllm_createDefaultParam();
  llm_param.model_path       = llm_model_.c_str();
  llm_param.top_k            = 1;
  llm_param.max_new_tokens   = max_new_tokens_;
  llm_param.max_context_len  = max_context_len_;
  llm_param.skip_special_token = true;
  if (platform_ == "rk3588" || platform_ == "rk3576") {
    llm_param.extend_param.base_domain_id = 1;
  } else {
    llm_param.extend_param.base_domain_id = 0;
  }

  RKLLMCallback cb{};
  cb.result_callback = rkllmResultCallback;

  auto t0 = std::chrono::steady_clock::now();
  int ret = rkllm_init(&llm_handle_, &llm_param, &cb);
  if (ret != 0) {
    RCLCPP_FATAL(get_logger(), "rkllm_init failed: %d", ret);
    throw std::runtime_error("rkllm_init failed");
  }
  RCLCPP_INFO(get_logger(), "LLM loaded in %ld ms",
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t0).count());

  if (!default_system_prompt_.empty()) {
    applyChatTemplate(default_system_prompt_);
    RCLCPP_INFO(get_logger(), "Default system prompt installed (%zu chars)",
                default_system_prompt_.size());
  } else {
    RCLCPP_WARN(get_logger(), "No default_system_prompt set; model will run without one");
  }

  // --- image encoder init ---
  std::memset(&rknn_ctx_, 0, sizeof(rknn_ctx_));
  t0 = std::chrono::steady_clock::now();
  ret = init_imgenc(encoder_model_.c_str(), &rknn_ctx_, core_num_);
  if (ret != 0) {
    RCLCPP_FATAL(get_logger(), "init_imgenc failed: %d (model=%s)", ret, encoder_model_.c_str());
    throw std::runtime_error("init_imgenc failed");
  }
  rknn_ready_ = true;
  RCLCPP_INFO(get_logger(), "ImgEnc loaded in %ld ms",
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t0).count());

  // --- ROS interfaces ---
  rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
    rgb_topic_, rclcpp::SensorDataQoS(),
    std::bind(&VlmNode::rgbCallback, this, std::placeholders::_1));

  infer_srv_ = create_service<VlmInfer>(
    "~/infer",
    std::bind(&VlmNode::handleInfer, this,
              std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(get_logger(),
    "VLM node ready. rgb_topic=%s   service=%s/infer",
    rgb_topic_.c_str(), get_fully_qualified_name());
}

VlmNode::~VlmNode()
{
  if (llm_handle_) {
    rkllm_destroy(llm_handle_);
    llm_handle_ = nullptr;
  }
  if (rknn_ready_) {
    release_imgenc(&rknn_ctx_);
    rknn_ready_ = false;
  }
}

void VlmNode::applyChatTemplate(const std::string & system_prompt)
{
  std::string sys_full = "<|im_start|>system\n" + system_prompt + "<|im_end|>\n";
  rkllm_set_chat_template(llm_handle_,
                          sys_full.c_str(),
                          prompt_prefix_.c_str(),
                          prompt_postfix_.c_str());
}

void VlmNode::rgbCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  try {
    auto cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    std::lock_guard<std::mutex> lock(frame_mutex_);
    latest_frame_bgr_  = cv_ptr->image.clone();
    latest_frame_stamp_ = msg->header.stamp;
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "cv_bridge convert failed: %s", e.what());
  }
}

cv::Mat VlmNode::expand2square(const cv::Mat & img, const cv::Scalar & bg)
{
  if (img.cols == img.rows) return img.clone();
  int side = std::max(img.cols, img.rows);
  cv::Mat out(side, side, img.type(), bg);
  int x = (side - img.cols) / 2;
  int y = (side - img.rows) / 2;
  img.copyTo(out(cv::Rect(x, y, img.cols, img.rows)));
  return out;
}

bool VlmNode::loadImage(
  const std::shared_ptr<VlmInfer::Request> & req,
  cv::Mat & out_bgr,
  std::string & err)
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

bool VlmNode::encodeImage(const cv::Mat & bgr, float * out_embed)
{
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  cv::Mat square = expand2square(rgb, cv::Scalar(127.5, 127.5, 127.5));
  cv::Mat resized;
  cv::resize(square, resized,
             cv::Size(rknn_ctx_.model_width, rknn_ctx_.model_height),
             0, 0, cv::INTER_LINEAR);
  int ret = run_imgenc(&rknn_ctx_, resized.data, out_embed);
  if (ret != 0) {
    RCLCPP_ERROR(get_logger(), "run_imgenc failed: %d", ret);
    return false;
  }
  return true;
}

void VlmNode::appendToken(const char * text) { current_answer_ += text; }
void VlmNode::markFinished()                 { current_finished_ = true; }
void VlmNode::markError()                    { current_error_ = true; }

void VlmNode::handleInfer(
  const std::shared_ptr<VlmInfer::Request> req,
  std::shared_ptr<VlmInfer::Response> res)
{
  std::lock_guard<std::mutex> infer_lock(infer_mutex_);

  // 1. load image
  cv::Mat bgr;
  std::string err;
  if (!loadImage(req, bgr, err)) {
    res->success = false;
    res->error   = err;
    RCLCPP_WARN(get_logger(), "loadImage: %s", err.c_str());
    return;
  }

  // 2. optional system prompt override
  if (!req->system_prompt.empty()) {
    applyChatTemplate(req->system_prompt);
    if (req->sticky_system_prompt) {
      default_system_prompt_ = req->system_prompt;
      RCLCPP_INFO(get_logger(), "system prompt overridden (sticky)");
    } else {
      RCLCPP_INFO(get_logger(), "system prompt overridden (one-shot)");
    }
  }

  // 3. encode
  const int n_image_tokens  = rknn_ctx_.model_image_token;
  const int image_embed_len = rknn_ctx_.model_embed_size;
  const int n_embed_output  = rknn_ctx_.io_num.n_output;
  const int embed_size = n_image_tokens * image_embed_len * n_embed_output;
  std::vector<float> img_embed(embed_size, 0.0f);

  auto t0 = std::chrono::steady_clock::now();
  if (!encodeImage(bgr, img_embed.data())) {
    res->success = false;
    res->error = "run_imgenc failed";
    // restore sticky if we changed it one-shot: not needed — applyChatTemplate only sets
    // rkllm's internal template; there's no rkllm_get, so we can't restore. We leave
    // the last-applied template in place. Callers who want the default back can pass
    // it in system_prompt again.
    return;
  }
  auto t1 = std::chrono::steady_clock::now();
  res->encode_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();

  // 4. build prompt (auto-prepend <image> if missing so callers can omit it)
  std::string prompt = req->prompt;
  if (prompt.find("<image>") == std::string::npos) {
    prompt = "<image>" + prompt;
  }

  RKLLMInput rk_input{};
  rk_input.input_type = RKLLM_INPUT_MULTIMODAL;
  rk_input.role = "user";
  rk_input.multimodal_input.prompt          = const_cast<char *>(prompt.c_str());
  rk_input.multimodal_input.image.image_embed     = img_embed.data();
  rk_input.multimodal_input.image.n_image_tokens  = n_image_tokens;
  rk_input.multimodal_input.image.n_image         = 1;
  rk_input.multimodal_input.image.image_start     = const_cast<char *>(img_start_tok_.c_str());
  rk_input.multimodal_input.image.image_end       = const_cast<char *>(img_end_tok_.c_str());
  rk_input.multimodal_input.image.image_content   = const_cast<char *>(img_content_tok_.c_str());
  rk_input.multimodal_input.image.image_height    = rknn_ctx_.model_height;
  rk_input.multimodal_input.image.image_width     = rknn_ctx_.model_width;

  RKLLMInferParam rk_infer{};
  rk_infer.mode         = RKLLM_INFER_GENERATE;
  rk_infer.keep_history = 0;

  // 5. run (blocking; tokens accumulate via callback)
  current_answer_.clear();
  current_finished_ = false;
  current_error_    = false;

  t0 = std::chrono::steady_clock::now();
  int ret = rkllm_run(llm_handle_, &rk_input, &rk_infer, this);
  t1 = std::chrono::steady_clock::now();
  res->infer_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();

  if (ret != 0 || current_error_) {
    res->success = false;
    res->error   = "rkllm_run failed (ret=" + std::to_string(ret) + ")";
    res->answer  = current_answer_;
    return;
  }

  // 6. clean output: strip <think>...</think>, trim whitespace
  std::string cleaned = std::regex_replace(
    current_answer_,
    std::regex(R"(<think>[\s\S]*?</think>)"),
    "");
  // trim
  auto not_space = [](unsigned char c) { return !std::isspace(c); };
  cleaned.erase(cleaned.begin(),
                std::find_if(cleaned.begin(), cleaned.end(), not_space));
  cleaned.erase(std::find_if(cleaned.rbegin(), cleaned.rend(), not_space).base(),
                cleaned.end());

  // 7. classifier_mode: extract first [1-3]
  if (classifier_mode_) {
    std::smatch m;
    if (std::regex_search(cleaned, m, std::regex("[123]"))) {
      res->success = true;
      res->answer  = m.str(0);
    } else {
      res->success = false;
      res->answer  = "0";
      res->error   = "classifier_mode: no digit [1-3] found in model output. raw='" +
                     current_answer_ + "'";
      RCLCPP_WARN(get_logger(), "%s", res->error.c_str());
      return;
    }
  } else {
    res->success = true;
    res->answer  = cleaned;
  }

  RCLCPP_INFO(get_logger(),
    "infer done: encode=%.1fms infer=%.1fms answer='%s'",
    res->encode_ms, res->infer_ms, res->answer.c_str());
}

}  // namespace car1_rknn_perception

