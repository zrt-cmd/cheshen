// PPOCR-System 移植头文件（rknn_model_zoo PPOCR-System/cpp）
// - 后处理类型与声明来自官方 demo（postprocess.cc 依赖本文件的这些符号）
// - PaddleOcrEngine 是基于 cv::Mat 的高层推理引擎（替代官方 image_buffer_t 流程）
#ifndef CAR1_RKNN_PERCEPTION_PPOCR_SYSTEM_H
#define CAR1_RKNN_PERCEPTION_PPOCR_SYSTEM_H

#include <string>
#include <vector>
#include <opencv2/core.hpp>

#include "rknn_api.h"

#define MODEL_OUT_CHANNEL 6625  // 与 dict.h ocr_dict 长度一致
#define TEXT_SCORE 0.5          // 识别置信度过滤阈值

// ---------------------------------------------------------------------------
// 后处理类型（postprocess.cc 需要）
// ---------------------------------------------------------------------------
typedef struct rknn_point_t
{
    int x;
    int y;
} rknn_point_t;

typedef struct rknn_quad_t
{
    rknn_point_t left_top;
    rknn_point_t right_top;
    rknn_point_t left_bottom;
    rknn_point_t right_bottom;
    float score;
} rknn_quad_t;

typedef struct {
    rknn_quad_t box[1000];
    int count;
} ppocr_det_result;

typedef struct ppocr_det_postprocess_params {
    float threshold;
    float box_threshold;
    bool use_dilate;
    char* db_score_mode;
    char* db_box_type;
    float db_unclip_ratio;
} ppocr_det_postprocess_params;

typedef struct ppocr_rec_result
{
    char str[512];
    int str_size;
    float score;
} ppocr_rec_result;

// DBNet 后处理：det 输出概率图 -> 文本检测框（坐标已按 scale_w/h 放大到原图）
int dbnet_postprocess(float* output, int det_out_w, int det_out_h, float db_threshold, float db_box_threshold, bool use_dilation,
                      const std::string& db_score_mode, const float& db_unclip_ratio, const std::string& db_box_type,
                      float scale_w, float scale_h, ppocr_det_result* results);
// CTC 解码：rec 输出 -> 文本字符串
int rec_postprocess(float* out_data, int out_channel, int out_seq_len, ppocr_rec_result* text);

// ---------------------------------------------------------------------------
// 高层 OCR 推理引擎（cv::Mat 接口）
// ---------------------------------------------------------------------------
struct OcrEngineConfig
{
    std::string det_model;       // det rknn 路径
    std::string rec_model;       // rec rknn 路径
    float det_threshold = 0.3f;      // 像素阈值
    float det_box_threshold = 0.6f;  // 框阈值
    float unclip_ratio = 1.5f;       // 外扩比例
    int core_num = 3;                // NPU 核数（当前未用，保留对齐 VLM 惯例）
};

struct OcrLineResult
{
    std::string text;
    float confidence;
    int box[8];  // 四角 (x,y)*4：左上、右上、右下、左下
};

class PaddleOcrEngine
{
public:
    PaddleOcrEngine() = default;
    ~PaddleOcrEngine();

    // 加载 det + rec 两个 rknn 模型，失败返回 false 并填 err
    bool init(const OcrEngineConfig& cfg, std::string& err);

    // 对 BGR 图像做 OCR，结果填 lines（按行排序）。推理本身成功即返回 true，
    // 即使未检测到文本；真正的错误（模型未就绪/推理失败）返回 false 并填 err。
    bool detect(const cv::Mat& bgr, std::vector<OcrLineResult>& lines, std::string& err);

private:
    // 单模型 rknn 上下文
    struct RknnCtx
    {
        rknn_context ctx = 0;
        rknn_input_output_num io_num{};
        rknn_tensor_attr* input_attrs = nullptr;
        rknn_tensor_attr* output_attrs = nullptr;
        int model_channel = 0;
        int model_width = 0;
        int model_height = 0;
    };

    bool loadModel(const std::string& path, RknnCtx& out, std::string& err);
    void releaseModel(RknnCtx& ctx);
    bool detInfer(const cv::Mat& bgr, RknnCtx& ctx, ppocr_det_result& result, std::string& err);
    bool recInfer(const cv::Mat& crop_rgb, RknnCtx& ctx, ppocr_rec_result& result, std::string& err);

    RknnCtx det_ctx_;
    RknnCtx rec_ctx_;
    bool ready_ = false;
};

#endif  // CAR1_RKNN_PERCEPTION_PPOCR_SYSTEM_H
