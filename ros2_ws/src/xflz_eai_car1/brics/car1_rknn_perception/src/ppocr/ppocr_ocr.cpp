// PPOCR-System 推理引擎实现（cv::Mat 接口，替代官方 image_buffer_t 流程）
// 流程：det 全图 -> dbnet_postprocess 出框 -> 按行排序 -> GetRotateCropImage 校正裁剪
//       -> rec 逐行识别 -> 过滤低置信度 -> 输出 {box, text, score}
#include "ppocr/ppocr_system.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>

#include <opencv2/opencv.hpp>

namespace
{

// 按"自上而下、自左而右"排序文本框，供 rec 顺序识别
bool CompareBox(const std::array<int, 8>& a, const std::array<int, 8>& b)
{
    if (a[1] < b[1]) return true;
    if (a[1] == b[1]) return a[0] < b[0];
    return false;
}

void SortBoxes(std::vector<std::array<int, 8>>* boxes)
{
    std::sort(boxes->begin(), boxes->end(), CompareBox);
    if (boxes->empty()) return;
    for (size_t i = 0; i < boxes->size() - 1; i++) {
        for (int j = static_cast<int>(i); j >= 0; j--) {
            if (std::abs((*boxes)[j + 1][1] - (*boxes)[j][1]) < 10 &&
                (*boxes)[j + 1][0] < (*boxes)[j][0]) {
                std::swap((*boxes)[j], (*boxes)[j + 1]);
            }
        }
    }
}

// 透视校正裁剪检测框内的文本行，返回 RGB crop
cv::Mat GetRotateCropImage(const cv::Mat& src, const std::array<int, 8>& box)
{
    std::vector<std::vector<int>> points;
    for (int i = 0; i < 4; ++i) {
        points.push_back({box[2 * i], box[2 * i + 1]});
    }
    int xs[4] = {box[0], box[2], box[4], box[6]};
    int ys[4] = {box[1], box[3], box[5], box[7]};
    int left = *std::min_element(xs, xs + 4);
    int right = *std::max_element(xs, xs + 4);
    int top = *std::min_element(ys, ys + 4);
    int bottom = *std::max_element(ys, ys + 4);

    cv::Mat img_crop;
    src(cv::Rect(left, top, right - left, bottom - top)).copyTo(img_crop);

    for (int i = 0; i < 4; i++) {
        points[i][0] -= left;
        points[i][1] -= top;
    }

    int crop_w = static_cast<int>(std::sqrt(std::pow(points[0][0] - points[1][0], 2) +
                                            std::pow(points[0][1] - points[1][1], 2)));
    int crop_h = static_cast<int>(std::sqrt(std::pow(points[0][0] - points[3][0], 2) +
                                            std::pow(points[0][1] - points[3][1], 2)));

    cv::Point2f pts_std[4] = {
        cv::Point2f(0, 0),
        cv::Point2f(static_cast<float>(crop_w), 0),
        cv::Point2f(static_cast<float>(crop_w), static_cast<float>(crop_h)),
        cv::Point2f(0, static_cast<float>(crop_h))};
    cv::Point2f pts[4] = {
        cv::Point2f(static_cast<float>(points[0][0]), static_cast<float>(points[0][1])),
        cv::Point2f(static_cast<float>(points[1][0]), static_cast<float>(points[1][1])),
        cv::Point2f(static_cast<float>(points[2][0]), static_cast<float>(points[2][1])),
        cv::Point2f(static_cast<float>(points[3][0]), static_cast<float>(points[3][1]))};

    cv::Mat M = cv::getPerspectiveTransform(pts, pts_std);
    cv::Mat dst;
    cv::warpPerspective(img_crop, dst, M,
                        cv::Size(crop_w, crop_h), cv::BORDER_REPLICATE);

    if (static_cast<float>(dst.rows) >= static_cast<float>(dst.cols) * 1.5) {
        cv::Mat rotated;
        cv::transpose(dst, rotated);
        cv::flip(rotated, rotated, 0);
        return rotated;
    }
    return dst;
}

}  // namespace

PaddleOcrEngine::~PaddleOcrEngine()
{
    if (ready_) {
        releaseModel(det_ctx_);
        releaseModel(rec_ctx_);
        ready_ = false;
    }
}

bool PaddleOcrEngine::loadModel(const std::string& path, RknnCtx& out, std::string& err)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f.is_open()) {
        err = "cannot open model: " + path;
        return false;
    }
    std::streamsize size = f.tellg();
    f.seekg(0, std::ios::beg);
    std::vector<char> buf(size);
    if (!f.read(buf.data(), size)) {
        err = "failed to read model: " + path;
        return false;
    }

    int ret = rknn_init(&out.ctx, buf.data(), static_cast<int>(size), 0, nullptr);
    if (ret < 0) {
        err = "rknn_init failed ret=" + std::to_string(ret) + " (" + path + ")";
        return false;
    }

    ret = rknn_query(out.ctx, RKNN_QUERY_IN_OUT_NUM, &out.io_num, sizeof(out.io_num));
    if (ret != RKNN_SUCC) {
        err = "rknn_query IN_OUT_NUM failed ret=" + std::to_string(ret);
        rknn_destroy(out.ctx);
        out.ctx = 0;
        return false;
    }

    rknn_tensor_attr input_attrs[out.io_num.n_input];
    rknn_tensor_attr output_attrs[out.io_num.n_output];
    std::memset(input_attrs, 0, sizeof(input_attrs));
    std::memset(output_attrs, 0, sizeof(output_attrs));
    for (uint32_t i = 0; i < out.io_num.n_input; i++) {
        input_attrs[i].index = i;
        ret = rknn_query(out.ctx, RKNN_QUERY_INPUT_ATTR, &input_attrs[i], sizeof(rknn_tensor_attr));
        if (ret != RKNN_SUCC) {
            err = "rknn_query INPUT_ATTR failed";
            rknn_destroy(out.ctx);
            out.ctx = 0;
            return false;
        }
    }
    for (uint32_t i = 0; i < out.io_num.n_output; i++) {
        output_attrs[i].index = i;
        ret = rknn_query(out.ctx, RKNN_QUERY_OUTPUT_ATTR, &output_attrs[i], sizeof(rknn_tensor_attr));
        if (ret != RKNN_SUCC) {
            err = "rknn_query OUTPUT_ATTR failed";
            rknn_destroy(out.ctx);
            out.ctx = 0;
            return false;
        }
    }

    out.input_attrs = static_cast<rknn_tensor_attr*>(std::malloc(out.io_num.n_input * sizeof(rknn_tensor_attr)));
    out.output_attrs = static_cast<rknn_tensor_attr*>(std::malloc(out.io_num.n_output * sizeof(rknn_tensor_attr)));
    std::memcpy(out.input_attrs, input_attrs, out.io_num.n_input * sizeof(rknn_tensor_attr));
    std::memcpy(out.output_attrs, output_attrs, out.io_num.n_output * sizeof(rknn_tensor_attr));

    const auto& in = input_attrs[0];
    if (in.fmt == RKNN_TENSOR_NCHW) {
        out.model_channel = in.dims[1];
        out.model_height = in.dims[2];
        out.model_width = in.dims[3];
    } else {
        out.model_height = in.dims[1];
        out.model_width = in.dims[2];
        out.model_channel = in.dims[3];
    }
    return true;
}

void PaddleOcrEngine::releaseModel(RknnCtx& ctx)
{
    if (ctx.input_attrs != nullptr) { std::free(ctx.input_attrs); ctx.input_attrs = nullptr; }
    if (ctx.output_attrs != nullptr) { std::free(ctx.output_attrs); ctx.output_attrs = nullptr; }
    if (ctx.ctx != 0) { rknn_destroy(ctx.ctx); ctx.ctx = 0; }
}

bool PaddleOcrEngine::init(const OcrEngineConfig& cfg, std::string& err)
{
    if (!loadModel(cfg.det_model, det_ctx_, err)) return false;
    if (!loadModel(cfg.rec_model, rec_ctx_, err)) {
        releaseModel(det_ctx_);
        return false;
    }
    ready_ = true;
    return true;
}

bool PaddleOcrEngine::detInfer(const cv::Mat& bgr, RknnCtx& ctx, ppocr_det_result& result, std::string& err)
{
    cv::Mat rgb, resized;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    cv::resize(rgb, resized, cv::Size(ctx.model_width, ctx.model_height), 0, 0, cv::INTER_LINEAR);

    rknn_input inputs[1];
    rknn_output outputs[1];
    std::memset(inputs, 0, sizeof(inputs));
    std::memset(outputs, 0, sizeof(outputs));

    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].size = static_cast<uint32_t>(resized.cols * resized.rows * resized.channels());
    inputs[0].buf = resized.data;

    float scale_w = static_cast<float>(bgr.cols) / static_cast<float>(ctx.model_width);
    float scale_h = static_cast<float>(bgr.rows) / static_cast<float>(ctx.model_height);

    if (rknn_inputs_set(ctx.ctx, 1, inputs) < 0) { err = "det rknn_inputs_set failed"; return false; }
    if (rknn_run(ctx.ctx, nullptr) < 0) { err = "det rknn_run failed"; return false; }

    outputs[0].want_float = 1;
    if (rknn_outputs_get(ctx.ctx, 1, outputs, nullptr) < 0) { err = "det rknn_outputs_get failed"; return false; }

    ppocr_det_postprocess_params params;
    params.threshold = 0.3f;
    params.box_threshold = 0.6f;
    params.use_dilate = false;
    params.db_score_mode = const_cast<char*>("slow");
    params.db_box_type = const_cast<char*>("poly");
    params.db_unclip_ratio = 1.5f;

    dbnet_postprocess(static_cast<float*>(outputs[0].buf), ctx.model_width, ctx.model_height,
                      params.threshold, params.box_threshold, params.use_dilate,
                      params.db_score_mode, params.db_unclip_ratio, params.db_box_type,
                      scale_w, scale_h, &result);

    rknn_outputs_release(ctx.ctx, 1, outputs);
    return true;
}

bool PaddleOcrEngine::recInfer(const cv::Mat& crop_rgb, RknnCtx& ctx, ppocr_rec_result& result, std::string& err)
{
    int imgW = ctx.model_width, imgH = ctx.model_height;
    float ratio = static_cast<float>(crop_rgb.cols) / static_cast<float>(crop_rgb.rows);
    int resized_w = (std::ceil(imgH * ratio) > imgW) ? imgW : std::ceil(imgH * ratio);

    cv::Mat resized;
    cv::resize(crop_rgb, resized, cv::Size(resized_w, imgH));
    resized.convertTo(resized, CV_32FC3);
    resized = (resized - 127.5) / 127.5;
    if (resized_w < imgW) {
        cv::copyMakeBorder(resized, resized, 0, 0, 0, imgW - resized_w, cv::BORDER_CONSTANT, 0);
    }

    rknn_input inputs[1];
    rknn_output outputs[1];
    std::memset(inputs, 0, sizeof(inputs));
    std::memset(outputs, 0, sizeof(outputs));

    inputs[0].index = 0;
    inputs[0].type = RKNN_TENSOR_FLOAT32;
    inputs[0].fmt = RKNN_TENSOR_NHWC;
    inputs[0].size = static_cast<uint32_t>(imgW * imgH * 3 * sizeof(float));
    inputs[0].buf = std::malloc(inputs[0].size);
    if (inputs[0].buf == nullptr) { err = "rec malloc failed"; return false; }
    std::memcpy(inputs[0].buf, resized.data, inputs[0].size);

    bool ok = true;
    if (rknn_inputs_set(ctx.ctx, 1, inputs) < 0) { err = "rec rknn_inputs_set failed"; ok = false; }
    else if (rknn_run(ctx.ctx, nullptr) < 0) { err = "rec rknn_run failed"; ok = false; }
    else {
        outputs[0].want_float = 1;
        if (rknn_outputs_get(ctx.ctx, 1, outputs, nullptr) < 0) { err = "rec rknn_outputs_get failed"; ok = false; }
        else {
            int out_len_seq = imgW / 8;
            rec_postprocess(static_cast<float*>(outputs[0].buf), MODEL_OUT_CHANNEL, out_len_seq, &result);
            rknn_outputs_release(ctx.ctx, 1, outputs);
        }
    }
    std::free(inputs[0].buf);
    return ok;
}

bool PaddleOcrEngine::detect(const cv::Mat& bgr, std::vector<OcrLineResult>& lines, std::string& err)
{
    lines.clear();
    if (!ready_) { err = "engine not initialized"; return false; }
    if (bgr.empty()) { err = "empty input image"; return false; }

    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);

    ppocr_det_result det_result;
    if (!detInfer(bgr, det_ctx_, det_result, err)) return false;
    if (det_result.count == 0) return true;  // 未检测到文本，非错误

    std::vector<std::array<int, 8>> boxes_result;
    for (int i = 0; i < det_result.count; i++) {
        std::array<int, 8> box;
        box[0] = det_result.box[i].left_top.x;
        box[1] = det_result.box[i].left_top.y;
        box[2] = det_result.box[i].right_top.x;
        box[3] = det_result.box[i].right_top.y;
        box[4] = det_result.box[i].right_bottom.x;
        box[5] = det_result.box[i].right_bottom.y;
        box[6] = det_result.box[i].left_bottom.x;
        box[7] = det_result.box[i].left_bottom.y;
        boxes_result.emplace_back(box);
    }
    SortBoxes(&boxes_result);

    for (const auto& box : boxes_result) {
        cv::Mat crop = GetRotateCropImage(rgb, box);
        ppocr_rec_result rec_result;
        rec_result.score = 1.0f;
        if (!recInfer(crop, rec_ctx_, rec_result, err)) return false;
        if (rec_result.score < TEXT_SCORE) continue;

        OcrLineResult line;
        line.text = rec_result.str;
        line.confidence = rec_result.score;
        for (int k = 0; k < 8; k++) line.box[k] = box[k];
        lines.emplace_back(std::move(line));
    }
    return true;
}
