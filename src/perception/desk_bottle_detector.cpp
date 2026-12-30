#include "luma/perception/desk_bottle_detector.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace luma::perception {

namespace {

bool containsLabel(const std::vector<std::string>& list, const std::string& target) {
    return std::find(list.begin(), list.end(), target) != list.end();
}

bool hasAnySpecificBottleLabel(const std::vector<std::string>& list) {
    for (const auto& s : list) {
        if (s.rfind("bottle_", 0) == 0) {
            return true;
        }
    }
    return false;
}

}  // namespace

DeskBottleDetector::DeskBottleDetector(DeskBottleDetectorConfig cfg) : cfg_(std::move(cfg)) {}

void DeskBottleDetector::applySuppressionMasks(cv::Mat& mask,
                                               const std::vector<Detection>& yolo_dets,
                                               int img_w,
                                               int img_h) const {
    for (const auto& d : yolo_dets) {
        if (d.confidence < cfg_.mask_min_conf) {
            continue;
        }
        const bool suppress =
            (cfg_.mask_yolo_person && d.label == "person") ||
            (cfg_.mask_yolo_keyboard && d.label == "keyboard");
        if (!suppress) {
            continue;
        }
        const int x1 = std::max(0, std::min(img_w, static_cast<int>(std::floor(d.x1))));
        const int y1 = std::max(0, std::min(img_h, static_cast<int>(std::floor(d.y1))));
        const int x2 = std::max(x1, std::min(img_w, static_cast<int>(std::ceil(d.x2))));
        const int y2 = std::max(y1, std::min(img_h, static_cast<int>(std::ceil(d.y2))));
        if (x2 > x1 && y2 > y1) {
            mask(cv::Rect(x1, y1, x2 - x1, y2 - y1)).setTo(0);
        }
    }
}

std::vector<Detection> DeskBottleDetector::detectGlobal(
    const cv::Mat& bgr,
    const algo::HomographyMapper& homography,
    const std::vector<Detection>& yolo_dets,
    bool use_bottom_anchor,
    const std::vector<std::string>& allowed_labels) const {
    std::vector<Detection> out;
    if (bgr.empty() || bgr.cols <= 0 || bgr.rows <= 0 || !homography.isValid()) {
        return out;
    }

    const bool legacy_generic_only =
        !allowed_labels.empty() && containsLabel(allowed_labels, "bottle") &&
        !hasAnySpecificBottleLabel(allowed_labels);

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    const cv::Mat k_open = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    const cv::Mat k_close = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(11, 11));
    const float inv_w = 1.0f / static_cast<float>(bgr.cols);
    const float inv_h = 1.0f / static_cast<float>(bgr.rows);

    for (const auto& prof : cfg_.global_profiles) {
        const bool explicitly_allowed =
            allowed_labels.empty() || containsLabel(allowed_labels, "any") ||
            containsLabel(allowed_labels, prof.label) || legacy_generic_only;
        if (!explicitly_allowed) {
            continue;
        }

        cv::Mat mask;
        cv::inRange(hsv, cv::Scalar(prof.h_min, prof.s_min, prof.v_min),
                    cv::Scalar(prof.h_max, prof.s_max, prof.v_max), mask);
        const int top_cut = std::max(
            0, std::min(bgr.rows, static_cast<int>(static_cast<float>(bgr.rows) *
                                                   cfg_.global_roi_ymin_norm)));
        if (top_cut > 0) {
            mask(cv::Rect(0, 0, bgr.cols, top_cut)).setTo(0);
        }
        applySuppressionMasks(mask, yolo_dets, bgr.cols, bgr.rows);
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, k_open);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, k_close);

        cv::Mat labels;
        cv::Mat stats;
        cv::Mat centroids;
        const int n_comp =
            cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);

        int best_idx = -1;
        double best_score = 0.0;
        for (int i = 1; i < n_comp; ++i) {
            const int area = stats.at<int>(i, cv::CC_STAT_AREA);
            const int bx = stats.at<int>(i, cv::CC_STAT_LEFT);
            const int by = stats.at<int>(i, cv::CC_STAT_TOP);
            const int bw = stats.at<int>(i, cv::CC_STAT_WIDTH);
            const int bh = stats.at<int>(i, cv::CC_STAT_HEIGHT);
            if (area < cfg_.global_min_area || bw < 18 || bh < 18 || bw > 260 || bh > 260) {
                continue;
            }
            const float aspect = static_cast<float>(bw) / static_cast<float>(bh);
            if (aspect < 0.30f || aspect > 3.0f) {
                continue;
            }
            const float u = (static_cast<float>(bx) + 0.5f * static_cast<float>(bw)) * inv_w;
            const float ay = use_bottom_anchor
                                 ? (static_cast<float>(by) + 0.92f * static_cast<float>(bh))
                                 : (static_cast<float>(by) + 0.5f * static_cast<float>(bh));
            const float v = ay * inv_h;
            const auto xy = homography.mapNormalizedToDesk(u, v);
            if (!xy.has_value()) {
                continue;
            }
            if (xy->x < cfg_.workspace_x_min_mm || xy->x > cfg_.workspace_x_max_mm ||
                xy->y < cfg_.workspace_y_min_mm || xy->y > cfg_.workspace_y_max_mm) {
                continue;
            }
            double score = static_cast<double>(area);
            // 若该色块落在 YOLO bottle/cup 检测框内，给予 2.5x 语义加权，进一步压制扁平同色杂物
            const float cx_px = static_cast<float>(bx) + 0.5f * static_cast<float>(bw);
            const float cy_px = static_cast<float>(by) + 0.5f * static_cast<float>(bh);
            for (const auto& yd : yolo_dets) {
                if (yd.confidence >= cfg_.mask_min_conf &&
                    (yd.label == "bottle" || yd.label == "cup") &&
                    cx_px >= yd.x1 && cx_px <= yd.x2 && cy_px >= yd.y1 && cy_px <= yd.y2) {
                    score *= 2.5;
                    break;
                }
            }
            if (score > best_score) {
                best_score = score;
                best_idx = i;
            }
        }

        if (best_idx >= 0) {
            Detection det{};
            det.class_id = 39;  // COCO bottle
            det.label = legacy_generic_only ? std::string("bottle") : prof.label;
            det.confidence = 0.85f;
            det.x1 = static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_LEFT));
            det.y1 = static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_TOP));
            det.x2 = det.x1 + static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_WIDTH));
            det.y2 = det.y1 + static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_HEIGHT));
            out.push_back(std::move(det));
        }
    }

    return out;
}

std::optional<Detection> DeskBottleDetector::detectWrist(
    const cv::Mat& bgr,
    float gripper_mask_ratio,
    const std::vector<Detection>& yolo_dets,
    const std::string& expected_label) const {
    if (bgr.empty() || bgr.cols <= 0 || bgr.rows <= 0) {
        return std::nullopt;
    }

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    const cv::Mat k_open = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    const cv::Mat k_close = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(11, 11));
    const int y_cut = std::max(
        0, std::min(bgr.rows, static_cast<int>(static_cast<float>(bgr.rows) * gripper_mask_ratio)));
    const double ref_cx = 0.5 * static_cast<double>(bgr.cols);
    const double ref_cy = 0.42 * static_cast<double>(bgr.rows);

    const bool filter_specific =
        !expected_label.empty() && expected_label != "any" && expected_label != "bottle";

    std::optional<Detection> best_det;
    double best_score = 0.0;

    for (const auto& prof : cfg_.wrist_profiles) {
        if (filter_specific && prof.label != expected_label) {
            continue;
        }

        cv::Mat mask;
        cv::inRange(hsv, cv::Scalar(prof.h_min, prof.s_min, prof.v_min),
                    cv::Scalar(prof.h_max, prof.s_max, prof.v_max), mask);
        if (y_cut < bgr.rows) {
            mask(cv::Rect(0, y_cut, bgr.cols, bgr.rows - y_cut)).setTo(0);
        }
        applySuppressionMasks(mask, yolo_dets, bgr.cols, bgr.rows);
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, k_open);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, k_close);

        cv::Mat labels;
        cv::Mat stats;
        cv::Mat centroids;
        const int n_comp =
            cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);

        for (int i = 1; i < n_comp; ++i) {
            const int area = stats.at<int>(i, cv::CC_STAT_AREA);
            const int bx = stats.at<int>(i, cv::CC_STAT_LEFT);
            const int bw = stats.at<int>(i, cv::CC_STAT_WIDTH);
            const int bh = stats.at<int>(i, cv::CC_STAT_HEIGHT);
            if (area < cfg_.wrist_min_area || bw < 18 || bh < 18) {
                continue;
            }
            if (prof.reject_left_wood_strip) {
                const int img_area = bgr.cols * bgr.rows;
                if ((bx <= 18 && bh > static_cast<int>(0.35 * static_cast<double>(bgr.rows))) ||
                    area > static_cast<int>(0.40 * static_cast<double>(img_area))) {
                    continue;
                }
            }
            const float aspect = static_cast<float>(bw) / static_cast<float>(bh);
            if (aspect < 0.35f || aspect > 2.8f) {
                continue;
            }
            const double cx = centroids.at<double>(i, 0);
            const double cy = centroids.at<double>(i, 1);
            const double dist_norm =
                std::hypot((cx - ref_cx) / static_cast<double>(bgr.cols),
                           (cy - ref_cy) / static_cast<double>(bgr.rows));
            const double score = static_cast<double>(area) / (1.0 + 3.5 * dist_norm);
            if (score > best_score) {
                best_score = score;
                Detection det{};
                det.class_id = 39;
                det.label = prof.label;
                det.confidence = 0.85f;
                det.x1 = static_cast<float>(bx);
                det.y1 = static_cast<float>(stats.at<int>(i, cv::CC_STAT_TOP));
                det.x2 = det.x1 + static_cast<float>(bw);
                det.y2 = det.y1 + static_cast<float>(bh);
                best_det = std::move(det);
            }
        }
    }

    return best_det;
}

}  // namespace luma::perception
