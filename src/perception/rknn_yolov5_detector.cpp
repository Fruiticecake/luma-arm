#include "luma/perception/rknn_yolov5_detector.hpp"

#include <rknn_api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <numeric>

#include <opencv2/imgproc.hpp>

namespace luma::perception {

namespace {

constexpr int kNumClasses = 80;
constexpr int kNumAnchors = 3;
constexpr int kBoxInfoLen = 5 + kNumClasses;

constexpr std::array<const char*, kNumClasses> kCocoLabels = {
    "person",        "bicycle",       "car",           "motorbike",
    "aeroplane",     "bus",           "train",         "truck",
    "boat",          "traffic light", "fire hydrant",  "stop sign",
    "parking meter", "bench",         "bird",          "cat",
    "dog",           "horse",         "sheep",         "cow",
    "elephant",      "bear",          "zebra",         "giraffe",
    "backpack",      "umbrella",      "handbag",       "tie",
    "suitcase",      "frisbee",       "skis",          "snowboard",
    "sports ball",   "kite",          "baseball bat",  "baseball glove",
    "skateboard",    "surfboard",     "tennis racket", "bottle",
    "wine glass",    "cup",           "fork",          "knife",
    "spoon",         "bowl",          "banana",        "apple",
    "sandwich",      "orange",        "broccoli",      "carrot",
    "hot dog",       "pizza",         "donut",         "cake",
    "chair",         "sofa",          "pottedplant",   "bed",
    "diningtable",   "toilet",        "tvmonitor",     "laptop",
    "mouse",         "remote",        "keyboard",      "cell phone",
    "microwave",     "oven",          "toaster",       "sink",
    "refrigerator",  "book",          "clock",         "vase",
    "scissors",      "teddy bear",    "hair drier",    "toothbrush",
};

constexpr std::array<const char*, 3> kLuma3ClassLabels = {
    "person",
    "book",
    "cell phone",
};

constexpr float kAnchors[3][kNumAnchors][2] = {
    {{10.0f, 13.0f}, {16.0f, 30.0f}, {33.0f, 23.0f}},
    {{30.0f, 61.0f}, {62.0f, 45.0f}, {59.0f, 119.0f}},
    {{116.0f, 90.0f}, {156.0f, 198.0f}, {373.0f, 326.0f}},
};

inline float fastSigmoid(float x) noexcept {
    const float clamped = std::clamp(x, -40.0f, 40.0f);
    return 1.0f / (1.0f + std::exp(-clamped));
}

inline float maybeSigmoid(float x, bool apply_sigmoid) noexcept {
    return apply_sigmoid ? fastSigmoid(x) : x;
}

float computeIoU(const Detection& a, const Detection& b) noexcept {
    const float xx1 = std::max(a.x1, b.x1);
    const float yy1 = std::max(a.y1, b.y1);
    const float xx2 = std::min(a.x2, b.x2);
    const float yy2 = std::min(a.y2, b.y2);
    const float w = std::max(0.0f, xx2 - xx1);
    const float h = std::max(0.0f, yy2 - yy1);
    const float inter = w * h;
    const float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    const float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    return inter / (area_a + area_b - inter + 1e-6f);
}

rknn_core_mask toRknnCoreMask(int mask) noexcept {
    switch (mask) {
        case 1:
            return RKNN_NPU_CORE_0;
        case 2:
            return RKNN_NPU_CORE_1;
        case 4:
            return RKNN_NPU_CORE_2;
        case 3:
            return RKNN_NPU_CORE_0_1;
        case 7:
            return RKNN_NPU_CORE_0_1_2;
        default:
            return RKNN_NPU_CORE_AUTO;
    }
}

}  // namespace

RknnYolov5Detector::~RknnYolov5Detector() {
    release();
}

void RknnYolov5Detector::release() noexcept {
    if (initialized_ && ctx_ != 0) {
        rknn_destroy(static_cast<rknn_context>(ctx_));
    }
    ctx_ = 0;
    initialized_ = false;
    is_dfl_model_ = false;
    out_attrs_.clear();
}

core::Status RknnYolov5Detector::init(const std::string& model_path, Yolov5Config cfg) {
    release();
    cfg_ = cfg;

    if (model_path.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "Empty RKNN model path");
    }

    rknn_context ctx = 0;
    int ret = rknn_init(&ctx, const_cast<char*>(model_path.c_str()), 0, 0, nullptr);
    if (ret != RKNN_SUCC) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "rknn_init failed, code=" + std::to_string(ret));
    }
    ctx_ = static_cast<uint64_t>(ctx);
    initialized_ = true;

    ret = rknn_set_core_mask(ctx, toRknnCoreMask(cfg_.npu_core_mask));
    if (ret != RKNN_SUCC) {
        release();
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "rknn_set_core_mask failed, code=" + std::to_string(ret));
    }

    rknn_sdk_version ver{};
    ret = rknn_query(ctx, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver));
    if (ret == RKNN_SUCC) {
        sdk_version_ = std::string("API=") + ver.api_version + ", DRV=" + ver.drv_version;
    } else {
        sdk_version_ = "unknown";
    }

    rknn_input_output_num io_num{};
    ret = rknn_query(ctx, RKNN_QUERY_IN_OUT_NUM, &io_num, sizeof(io_num));
    if (ret != RKNN_SUCC || io_num.n_input < 1 ||
        (io_num.n_output != 3 && io_num.n_output != 6 && io_num.n_output != 9)) {
        release();
        return core::Status::Error(core::ErrorCode::kNotSupported,
                                   "Expected 1 input and 3/6/9 YOLO output tensors");
    }
    is_dfl_model_ = (io_num.n_output == 6 || io_num.n_output == 9);

    rknn_tensor_attr in_attr{};
    in_attr.index = 0;
    ret = rknn_query(ctx, RKNN_QUERY_INPUT_ATTR, &in_attr, sizeof(in_attr));
    if (ret == RKNN_SUCC && in_attr.n_dims == 4) {
        if (in_attr.fmt == RKNN_TENSOR_NCHW) {
            input_height_ = static_cast<int>(in_attr.dims[2]);
            input_width_ = static_cast<int>(in_attr.dims[3]);
        } else {
            input_height_ = static_cast<int>(in_attr.dims[1]);
            input_width_ = static_cast<int>(in_attr.dims[2]);
        }
    }
    if (input_width_ <= 0 || input_height_ <= 0) {
        input_width_ = 640;
        input_height_ = 640;
    }

    out_attrs_.resize(io_num.n_output);
    for (uint32_t i = 0; i < io_num.n_output; ++i) {
        rknn_tensor_attr attr{};
        attr.index = i;
        ret = rknn_query(ctx, RKNN_QUERY_OUTPUT_ATTR, &attr, sizeof(attr));
        if (ret != RKNN_SUCC || attr.n_dims < 4) {
            release();
            return core::Status::Error(core::ErrorCode::kNotSupported,
                                       "Failed to query RKNN 4D output tensor attr");
        }
        OutputAttrInfo info{};
        info.n_elems = attr.n_elems;
        if (is_dfl_model_) {
            if (attr.fmt == RKNN_TENSOR_NHWC) {
                info.grid_h = static_cast<int>(attr.dims[1]);
                info.grid_w = static_cast<int>(attr.dims[2]);
                info.channels = static_cast<int>(attr.dims[3]);
                info.is_nchw = false;
            } else {
                info.channels = static_cast<int>(attr.dims[1]);
                info.grid_h = static_cast<int>(attr.dims[2]);
                info.grid_w = static_cast<int>(attr.dims[3]);
                info.is_nchw = true;
            }
        } else if (attr.dims[1] == static_cast<uint32_t>(kNumAnchors * kBoxInfoLen)) {
            info.channels = static_cast<int>(attr.dims[1]);
            info.grid_h = static_cast<int>(attr.dims[2]);
            info.grid_w = static_cast<int>(attr.dims[3]);
            info.is_nchw = true;
        } else {
            info.grid_h = static_cast<int>(attr.dims[1]);
            info.grid_w = static_cast<int>(attr.dims[2]);
            info.channels = static_cast<int>(attr.dims[3]);
            info.is_nchw = false;
        }
        out_attrs_[i] = info;
    }

    letterbox_bgr_.create(input_height_, input_width_, CV_8UC3);
    letterbox_rgb_.create(input_height_, input_width_, CV_8UC3);
    return core::Status::Ok();
}

core::Status RknnYolov5Detector::detect(const cv::Mat& bgr_image, DetectionFrame& out) {
    if (!initialized_) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "Detector not initialized");
    }
    if (bgr_image.empty() || bgr_image.channels() != 3) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "Input image must be non-empty 3-channel BGR");
    }

    out.detections.clear();
    out.image_width = bgr_image.cols;
    out.image_height = bgr_image.rows;

    using Clock = std::chrono::steady_clock;
    const auto t_pre0 = Clock::now();

    const float ratio = std::min(static_cast<float>(input_height_) / static_cast<float>(bgr_image.rows),
                                 static_cast<float>(input_width_) / static_cast<float>(bgr_image.cols));
    const int unpad_w = static_cast<int>(std::lround(static_cast<float>(bgr_image.cols) * ratio));
    const int unpad_h = static_cast<int>(std::lround(static_cast<float>(bgr_image.rows) * ratio));
    const float dw = static_cast<float>(input_width_ - unpad_w) * 0.5f;
    const float dh = static_cast<float>(input_height_ - unpad_h) * 0.5f;

    const int top = static_cast<int>(std::lround(dh - 0.1f));
    const int bottom = input_height_ - unpad_h - top;
    const int left = static_cast<int>(std::lround(dw - 0.1f));
    const int right = input_width_ - unpad_w - left;

    if (bgr_image.cols == unpad_w && bgr_image.rows == unpad_h &&
        top == 0 && bottom == 0 && left == 0 && right == 0) {
        cv::cvtColor(bgr_image, letterbox_rgb_, cv::COLOR_BGR2RGB);
    } else {
        cv::Mat resized;
        const cv::Mat* src_ptr = &bgr_image;
        if (bgr_image.cols != unpad_w || bgr_image.rows != unpad_h) {
            cv::resize(bgr_image, resized, cv::Size(unpad_w, unpad_h), 0.0, 0.0, cv::INTER_LINEAR);
            src_ptr = &resized;
        }
        cv::copyMakeBorder(*src_ptr, letterbox_bgr_, top, bottom, left, right, cv::BORDER_CONSTANT,
                           cv::Scalar(114, 114, 114));
        cv::cvtColor(letterbox_bgr_, letterbox_rgb_, cv::COLOR_BGR2RGB);
    }
    if (!letterbox_rgb_.isContinuous()) {
        letterbox_rgb_ = letterbox_rgb_.clone();
    }
    const auto t_pre1 = Clock::now();

    rknn_input inputs[1]{};
    inputs[0].index = 0;
    inputs[0].buf = letterbox_rgb_.data;
    inputs[0].size = static_cast<uint32_t>(letterbox_rgb_.total() * letterbox_rgb_.elemSize());
    inputs[0].pass_through = 0;
    inputs[0].type = RKNN_TENSOR_UINT8;
    inputs[0].fmt = RKNN_TENSOR_NHWC;

    const auto ctx = static_cast<rknn_context>(ctx_);
    int ret = rknn_inputs_set(ctx, 1, inputs);
    if (ret != RKNN_SUCC) {
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "rknn_inputs_set failed, code=" + std::to_string(ret));
    }

    const auto t_npu0 = Clock::now();
    ret = rknn_run(ctx, nullptr);
    const auto t_npu1 = Clock::now();
    if (ret != RKNN_SUCC) {
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "rknn_run failed, code=" + std::to_string(ret));
    }

    const uint32_t n_outputs = static_cast<uint32_t>(out_attrs_.size());
    std::vector<rknn_output> outputs(n_outputs);
    for (uint32_t i = 0; i < n_outputs; ++i) {
        outputs[i].index = i;
        outputs[i].want_float = 1;
        outputs[i].is_prealloc = 0;
    }
    ret = rknn_outputs_get(ctx, n_outputs, outputs.data(), nullptr);
    if (ret != RKNN_SUCC) {
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "rknn_outputs_get failed, code=" + std::to_string(ret));
    }

    const auto t_post0 = Clock::now();
    std::vector<Detection> candidates;
    candidates.reserve(64);

    if (is_dfl_model_) {
        const size_t per_branch = out_attrs_.size() / 3;
        for (size_t branch = 0; branch < 3; ++branch) {
            const size_t box_idx = branch * per_branch;
            const size_t score_idx = branch * per_branch + 1;
            const auto& box_info = out_attrs_[box_idx];
            const auto& score_info = out_attrs_[score_idx];
            const auto* box_data = static_cast<const float*>(outputs[box_idx].buf);
            const auto* score_data = static_cast<const float*>(outputs[score_idx].buf);
            const float* score_sum_data = nullptr;
            if (per_branch == 3) {
                score_sum_data = static_cast<const float*>(outputs[branch * per_branch + 2].buf);
            }
            if (box_data == nullptr || score_data == nullptr || box_info.grid_h <= 0 ||
                box_info.grid_w <= 0 || box_info.channels < 4 || (box_info.channels % 4) != 0) {
                continue;
            }

            const int dfl_len = box_info.channels / 4;
            if (dfl_len <= 0 || dfl_len > 32) {
                continue;
            }
            const int gh = box_info.grid_h;
            const int gw = box_info.grid_w;
            const int hw = gh * gw;
            const float stride_x = static_cast<float>(input_width_) / static_cast<float>(gw);
            const float stride_y = static_cast<float>(input_height_) / static_cast<float>(gh);
            const bool is_3cls = (score_info.channels == static_cast<int>(kLuma3ClassLabels.size()));
            const int score_ch =
                is_3cls ? static_cast<int>(kLuma3ClassLabels.size())
                        : std::min(score_info.channels, kNumClasses);

            for (int gy = 0; gy < gh; ++gy) {
                for (int gx = 0; gx < gw; ++gx) {
                    const int spatial = gy * gw + gx;
                    if (score_sum_data != nullptr && score_sum_data[spatial] < cfg_.conf_threshold) {
                        continue;
                    }

                    int best_cls = -1;
                    float best_score = cfg_.conf_threshold;
                    if (score_info.is_nchw) {
                        for (int c = 0; c < score_ch; ++c) {
                            const float s = score_data[c * hw + spatial];
                            if (s >= best_score) {
                                best_score = s;
                                best_cls = c;
                            }
                        }
                    } else {
                        const int base = spatial * score_info.channels;
                        for (int c = 0; c < score_ch; ++c) {
                            const float s = score_data[base + c];
                            if (s >= best_score) {
                                best_score = s;
                                best_cls = c;
                            }
                        }
                    }

                    if (best_cls < 0) {
                        continue;
                    }

                    std::array<float, 4> decoded_box{};
                    for (int b = 0; b < 4; ++b) {
                        std::array<float, 32> logits{};
                        float max_logit = -1e9f;
                        for (int k = 0; k < dfl_len; ++k) {
                            const int ch = b * dfl_len + k;
                            const float v = box_info.is_nchw
                                                ? box_data[ch * hw + spatial]
                                                : box_data[spatial * box_info.channels + ch];
                            logits[static_cast<size_t>(k)] = v;
                            if (v > max_logit) {
                                max_logit = v;
                            }
                        }
                        float exp_sum = 0.0f;
                        float acc = 0.0f;
                        for (int k = 0; k < dfl_len; ++k) {
                            const float e = std::exp(logits[static_cast<size_t>(k)] - max_logit);
                            exp_sum += e;
                            acc += e * static_cast<float>(k);
                        }
                        decoded_box[static_cast<size_t>(b)] = (exp_sum > 0.0f) ? (acc / exp_sum) : 0.0f;
                    }

                    const float x1 = (-decoded_box[0] + static_cast<float>(gx) + 0.5f) * stride_x;
                    const float y1 = (-decoded_box[1] + static_cast<float>(gy) + 0.5f) * stride_y;
                    const float x2 = (decoded_box[2] + static_cast<float>(gx) + 0.5f) * stride_x;
                    const float y2 = (decoded_box[3] + static_cast<float>(gy) + 0.5f) * stride_y;

                    Detection det{};
                    det.class_id = best_cls;
                    det.label = is_3cls ? kLuma3ClassLabels[static_cast<size_t>(best_cls)]
                                        : kCocoLabels[static_cast<size_t>(best_cls)];
                    det.confidence = best_score;
                    det.x1 = std::clamp((x1 - dw) / ratio, 0.0f,
                                        static_cast<float>(bgr_image.cols));
                    det.y1 = std::clamp((y1 - dh) / ratio, 0.0f,
                                        static_cast<float>(bgr_image.rows));
                    det.x2 = std::clamp((x2 - dw) / ratio, 0.0f,
                                        static_cast<float>(bgr_image.cols));
                    det.y2 = std::clamp((y2 - dh) / ratio, 0.0f,
                                        static_cast<float>(bgr_image.rows));
                    candidates.push_back(std::move(det));
                }
            }
        }
    } else {
        for (size_t head = 0; head < 3; ++head) {
            const auto& info = out_attrs_[head];
            const auto* data = static_cast<const float*>(outputs[head].buf);
            if (data == nullptr || info.grid_h <= 0 || info.grid_w <= 0) {
                continue;
            }

            // 检查当前 head 是 raw logits 还是已完成 sigmoid
            bool need_sigmoid = false;
            const size_t total = static_cast<size_t>(info.n_elems);
            for (size_t i = 0; i < total; i += 17) {
                const float v = data[i];
                if (v < -0.2f || v > 1.2f) {
                    need_sigmoid = true;
                    break;
                }
            }

            const int gh = info.grid_h;
            const int gw = info.grid_w;
            const int hw = gh * gw;
            const float stride_x = static_cast<float>(input_width_) / static_cast<float>(gw);
            const float stride_y = static_cast<float>(input_height_) / static_cast<float>(gh);

            for (int a = 0; a < kNumAnchors; ++a) {
                const float anc_w = kAnchors[head][a][0];
                const float anc_h = kAnchors[head][a][1];

                for (int gy = 0; gy < gh; ++gy) {
                    for (int gx = 0; gx < gw; ++gx) {
                        const int spatial = gy * gw + gx;
                        auto at = [&](int c) -> float {
                            if (info.is_nchw) {
                                const int idx = (a * kBoxInfoLen + c) * hw + spatial;
                                return data[idx];
                            }
                            const int idx = (spatial * kNumAnchors + a) * kBoxInfoLen + c;
                            return data[idx];
                        };

                        const float obj_conf = maybeSigmoid(at(4), need_sigmoid);
                        if (obj_conf < cfg_.conf_threshold) {
                            continue;
                        }

                        int best_cls = 0;
                        float best_cls_raw = at(5);
                        if (need_sigmoid) {
                            // logits 单调递增，先找最大 logit 再做一次 sigmoid 即可
                            for (int c = 1; c < kNumClasses; ++c) {
                                const float v = at(5 + c);
                                if (v > best_cls_raw) {
                                    best_cls_raw = v;
                                    best_cls = c;
                                }
                            }
                            best_cls_raw = fastSigmoid(best_cls_raw);
                        } else {
                            for (int c = 1; c < kNumClasses; ++c) {
                                const float v = at(5 + c);
                                if (v > best_cls_raw) {
                                    best_cls_raw = v;
                                    best_cls = c;
                                }
                            }
                        }

                        const float final_conf = obj_conf * best_cls_raw;
                        if (final_conf < cfg_.conf_threshold) {
                            continue;
                        }

                        const float tx = maybeSigmoid(at(0), need_sigmoid);
                        const float ty = maybeSigmoid(at(1), need_sigmoid);
                        const float tw = maybeSigmoid(at(2), need_sigmoid);
                        const float th = maybeSigmoid(at(3), need_sigmoid);

                        const float cx = (tx * 2.0f - 0.5f + static_cast<float>(gx)) * stride_x;
                        const float cy = (ty * 2.0f - 0.5f + static_cast<float>(gy)) * stride_y;
                        const float bw = (tw * 2.0f) * (tw * 2.0f) * anc_w;
                        const float bh = (th * 2.0f) * (th * 2.0f) * anc_h;

                        Detection det{};
                        det.class_id = best_cls;
                        det.label = kCocoLabels[static_cast<size_t>(best_cls)];
                        det.confidence = final_conf;
                        det.x1 = std::clamp((cx - bw * 0.5f - dw) / ratio, 0.0f,
                                            static_cast<float>(bgr_image.cols));
                        det.y1 = std::clamp((cy - bh * 0.5f - dh) / ratio, 0.0f,
                                            static_cast<float>(bgr_image.rows));
                        det.x2 = std::clamp((cx + bw * 0.5f - dw) / ratio, 0.0f,
                                            static_cast<float>(bgr_image.cols));
                        det.y2 = std::clamp((cy + bh * 0.5f - dh) / ratio, 0.0f,
                                            static_cast<float>(bgr_image.rows));
                        candidates.push_back(std::move(det));
                    }
                }
            }
        }
    }

    rknn_outputs_release(ctx, n_outputs, outputs.data());

    // 按置信度降序 + 同类 NMS
    std::sort(candidates.begin(), candidates.end(),
              [](const Detection& a, const Detection& b) { return a.confidence > b.confidence; });

    std::vector<bool> suppressed(candidates.size(), false);
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (suppressed[i]) {
            continue;
        }
        out.detections.push_back(candidates[i]);
        for (size_t j = i + 1; j < candidates.size(); ++j) {
            if (suppressed[j] || candidates[i].class_id != candidates[j].class_id) {
                continue;
            }
            if (computeIoU(candidates[i], candidates[j]) > cfg_.nms_threshold) {
                suppressed[j] = true;
            }
        }
    }

    const auto t_post1 = Clock::now();
    out.timing.preprocess_ms =
        std::chrono::duration<double, std::milli>(t_pre1 - t_pre0).count();
    out.timing.npu_ms =
        std::chrono::duration<double, std::milli>(t_npu1 - t_npu0).count();
    out.timing.postprocess_ms =
        std::chrono::duration<double, std::milli>(t_post1 - t_post0).count();

    return core::Status::Ok();
}

}  // namespace luma::perception
