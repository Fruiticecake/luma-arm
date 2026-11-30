#include "luma/perception/vision_types.hpp"

#include <algorithm>
#include <cmath>

namespace luma::perception {

namespace {

bool isValidBox(const Detection& det) noexcept {
    return std::isfinite(det.confidence) && std::isfinite(det.x1) && std::isfinite(det.y1) &&
           std::isfinite(det.x2) && std::isfinite(det.y2) && det.x2 >= det.x1 && det.y2 >= det.y1;
}

}  // namespace

core::SceneStateMsg SceneBuilder::buildSceneState(const std::vector<Detection>& dets,
                                                  core::SteadyMs now_ms,
                                                  uint8_t camera_id) noexcept {
    core::SceneStateMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.camera_id = camera_id;

    for (const auto& det : dets) {
        if (det.label == "person" || det.class_id == 0) {
            msg.has_person = 1;
        } else if (det.label == "book" || det.class_id == 73) {
            msg.has_book = 1;
        } else if (det.label == "cell phone" || det.class_id == 67) {
            msg.has_phone = 1;
        }
    }

    return msg;
}

core::BookOffsetMsg SceneBuilder::buildTargetOffset(const std::vector<Detection>& dets,
                                                    int img_w,
                                                    int img_h,
                                                    core::SteadyMs now_ms,
                                                    uint32_t seq,
                                                    uint8_t camera_id,
                                                    const std::string& target_label) noexcept {
    core::BookOffsetMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.seq = seq;
    msg.camera_id = camera_id;
    msg.valid = 0;

    if (img_w <= 0 || img_h <= 0) {
        return msg;
    }

    const Detection* best = nullptr;
    for (const auto& det : dets) {
        if (!isValidBox(det)) {
            continue;
        }
        const bool match = (target_label == "any") || (det.label == target_label);
        if (!match) {
            continue;
        }
        if (best == nullptr || det.confidence > best->confidence) {
            best = &det;
        }
    }

    if (best == nullptr) {
        return msg;
    }

    const float w_f = static_cast<float>(img_w);
    const float h_f = static_cast<float>(img_h);
    const float cx = 0.5f * (best->x1 + best->x2);
    const float cy = 0.5f * (best->y1 + best->y2);
    const float box_area = (best->x2 - best->x1) * (best->y2 - best->y1);
    const float img_area = w_f * h_f;

    msg.dx_norm = std::clamp((cx / w_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.dy_norm = std::clamp((cy / h_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.area_ratio = std::clamp(box_area / img_area, 0.0f, 1.0f);
    msg.confidence = std::clamp(best->confidence, 0.0f, 1.0f);
    msg.valid = 1;
    return msg;
}

}  // namespace luma::perception
