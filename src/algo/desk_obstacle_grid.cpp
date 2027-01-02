#include "luma/algo/desk_obstacle_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <sstream>
#include <utility>

namespace luma::algo {

namespace {

constexpr float kEps = 1e-4f;

float pointToSegmentDist2D(float px,
                           float py,
                           float ax,
                           float ay,
                           float bx,
                           float by) noexcept {
    const float vx = bx - ax;
    const float vy = by - ay;
    const float wx = px - ax;
    const float wy = py - ay;
    const float len2 = vx * vx + vy * vy;
    if (len2 <= kEps) {
        return std::hypot(px - ax, py - ay);
    }
    const float t = std::clamp((wx * vx + wy * vy) / len2, 0.0f, 1.0f);
    const float proj_x = ax + t * vx;
    const float proj_y = ay + t * vy;
    return std::hypot(px - proj_x, py - proj_y);
}

}  // namespace

DeskObstacleGrid::DeskObstacleGrid(DeskObstacleGridConfig cfg) {
    setConfig(std::move(cfg));
}

void DeskObstacleGrid::setConfig(DeskObstacleGridConfig cfg) {
    cfg.cell_size_mm = std::max(2.0f, cfg.cell_size_mm);
    if (cfg.x_max_mm <= cfg.x_min_mm + cfg.cell_size_mm) {
        cfg.x_max_mm = cfg.x_min_mm + 100.0f;
    }
    if (cfg.y_max_mm <= cfg.y_min_mm + cfg.cell_size_mm) {
        cfg.y_max_mm = cfg.y_min_mm + 100.0f;
    }
    cfg_ = std::move(cfg);
    rows_ = std::max(4, static_cast<int>(
                            std::ceil((cfg_.x_max_mm - cfg_.x_min_mm) / cfg_.cell_size_mm)));
    cols_ = std::max(4, static_cast<int>(
                            std::ceil((cfg_.y_max_mm - cfg_.y_min_mm) / cfg_.cell_size_mm)));
    rebuildGrid();
}

void DeskObstacleGrid::clear() noexcept {
    obstacles_.clear();
    std::fill(height_grid_.begin(), height_grid_.end(), 0.0f);
}

void DeskObstacleGrid::setObstacles(std::vector<DeskObstacle25D> obstacles) {
    obstacles_ = std::move(obstacles);
    rebuildGrid();
}

void DeskObstacleGrid::addObstacle(DeskObstacle25D obstacle) {
    obstacles_.push_back(std::move(obstacle));
    rebuildGrid();
}

bool DeskObstacleGrid::worldToCell(float x_mm, float y_mm, int& out_r, int& out_c) const noexcept {
    if (!std::isfinite(x_mm) || !std::isfinite(y_mm) || rows_ <= 0 || cols_ <= 0) {
        return false;
    }
    const int r = static_cast<int>(std::floor((x_mm - cfg_.x_min_mm) / cfg_.cell_size_mm));
    const int c = static_cast<int>(std::floor((y_mm - cfg_.y_min_mm) / cfg_.cell_size_mm));
    if (r < 0 || r >= rows_ || c < 0 || c >= cols_) {
        return false;
    }
    out_r = r;
    out_c = c;
    return true;
}

void DeskObstacleGrid::cellToWorldCenter(int r,
                                         int c,
                                         float& out_x_mm,
                                         float& out_y_mm) const noexcept {
    out_x_mm = cfg_.x_min_mm + (static_cast<float>(r) + 0.5f) * cfg_.cell_size_mm;
    out_y_mm = cfg_.y_min_mm + (static_cast<float>(c) + 0.5f) * cfg_.cell_size_mm;
}

void DeskObstacleGrid::rebuildGrid() {
    height_grid_.assign(static_cast<std::size_t>(rows_ * cols_), 0.0f);
    const float half_diag = 0.70710678f * cfg_.cell_size_mm;

    for (const auto& obs : obstacles_) {
        if (!std::isfinite(obs.x_mm) || !std::isfinite(obs.y_mm) || obs.height_mm <= 0.0f ||
            obs.radius_mm <= 0.0f) {
            continue;
        }
        const float eff_r = obs.radius_mm + half_diag;
        const int r_min = std::max(
            0, static_cast<int>(std::floor((obs.x_mm - eff_r - cfg_.x_min_mm) / cfg_.cell_size_mm)));
        const int r_max = std::min(
            rows_ - 1,
            static_cast<int>(std::floor((obs.x_mm + eff_r - cfg_.x_min_mm) / cfg_.cell_size_mm)));
        const int c_min = std::max(
            0, static_cast<int>(std::floor((obs.y_mm - eff_r - cfg_.y_min_mm) / cfg_.cell_size_mm)));
        const int c_max = std::min(
            cols_ - 1,
            static_cast<int>(std::floor((obs.y_mm + eff_r - cfg_.y_min_mm) / cfg_.cell_size_mm)));

        for (int r = r_min; r <= r_max; ++r) {
            for (int c = c_min; c <= c_max; ++c) {
                float cx = 0.0f;
                float cy = 0.0f;
                cellToWorldCenter(r, c, cx, cy);
                if (std::hypot(cx - obs.x_mm, cy - obs.y_mm) <= eff_r) {
                    float& cell_h =
                        height_grid_[static_cast<std::size_t>(r * cols_ + c)];
                    if (obs.height_mm > cell_h) {
                        cell_h = obs.height_mm;
                    }
                }
            }
        }
    }
}

float DeskObstacleGrid::obstacleHeightAt(float x_mm, float y_mm) const noexcept {
    int r = 0;
    int c = 0;
    if (!worldToCell(x_mm, y_mm, r, c)) {
        return 0.0f;
    }
    return height_grid_[static_cast<std::size_t>(r * cols_ + c)];
}

float DeskObstacleGrid::maxHeightInDisk(float cx_mm,
                                        float cy_mm,
                                        float radius_mm) const noexcept {
    float max_h = 0.0f;
    for (const auto& obs : obstacles_) {
        if (obs.height_mm <= 0.0f || obs.radius_mm <= 0.0f) {
            continue;
        }
        const float dist = std::hypot(cx_mm - obs.x_mm, cy_mm - obs.y_mm);
        if (dist <= radius_mm + obs.radius_mm) {
            max_h = std::max(max_h, obs.height_mm);
        }
    }
    return max_h;
}

float DeskObstacleGrid::maxObstacleHeightAlongSegment(float x0_mm,
                                                      float y0_mm,
                                                      float x1_mm,
                                                      float y1_mm,
                                                      float tube_radius_mm) const noexcept {
    float max_h = 0.0f;
    for (const auto& obs : obstacles_) {
        if (obs.height_mm <= 0.0f || obs.radius_mm <= 0.0f) {
            continue;
        }
        const float dist =
            pointToSegmentDist2D(obs.x_mm, obs.y_mm, x0_mm, y0_mm, x1_mm, y1_mm);
        if (dist < tube_radius_mm + obs.radius_mm) {
            max_h = std::max(max_h, obs.height_mm);
        }
    }
    return max_h;
}

OpenClawPrecheckResult DeskObstacleGrid::evaluateOpenClawGrasp(
    float target_x_mm,
    float target_y_mm,
    float grasp_z_mm,
    const PoseValidatorFn& pose_validator) const {
    OpenClawPrecheckResult res{};
    res.adjusted_x_mm = target_x_mm;
    res.adjusted_y_mm = target_y_mm;

    // Gripper finger bottom extends slightly below TCP Z during descent (conservative 25mm jaw tip)
    const float jaw_bottom_z = std::max(0.0f, grasp_z_mm - 25.0f);

    auto evalCandidate = [&](float cx, float cy, std::string& worst_id) -> float {
        float min_margin = std::numeric_limits<float>::infinity();
        worst_id.clear();
        for (const auto& obs : obstacles_) {
            // Obstacles strictly shorter than jaw_bottom_z - vertical_margin cannot interfere
            if (obs.height_mm + 5.0f < jaw_bottom_z) {
                continue;
            }
            const float dist = std::hypot(cx - obs.x_mm, cy - obs.y_mm);
            const float required =
                cfg_.open_claw_outer_radius_mm + obs.radius_mm + cfg_.claw_safety_margin_mm;
            const float margin = dist - required;
            if (margin < min_margin) {
                min_margin = margin;
                worst_id = obs.id.empty() ? obs.label : obs.id;
            }
        }
        return std::isfinite(min_margin) ? min_margin : 1000.0f;
    };

    std::string worst_id;
    const float nominal_margin = evalCandidate(target_x_mm, target_y_mm, worst_id);
    if (nominal_margin >= 0.0f) {
        res.status = ClawPrecheckStatus::kClear;
        res.min_radial_margin_mm = nominal_margin;
        res.detail = "open_claw_clear";
        return res;
    }

    res.blocking_obstacle_id = worst_id;

    // Search polar candidate offsets around (target_x_mm, target_y_mm) up to max_grasp_bias_mm:
    // prefer smallest shift magnitude that achieves >= 0 radial margin and passes pose_validator.
    constexpr int kAngleSteps = 24;
    constexpr float kTwoPi = 6.283185307f;
    bool found_bias = false;
    float best_bias_norm = std::numeric_limits<float>::infinity();
    float best_margin = -std::numeric_limits<float>::infinity();
    float best_x = target_x_mm;
    float best_y = target_y_mm;

    for (int r_step = 1; r_step <= 4; ++r_step) {
        const float shift_r =
            cfg_.max_grasp_bias_mm * (static_cast<float>(r_step) / 4.0f);
        for (int a = 0; a < kAngleSteps; ++a) {
            const float theta = kTwoPi * static_cast<float>(a) / static_cast<float>(kAngleSteps);
            const float cand_x = target_x_mm + shift_r * std::cos(theta);
            const float cand_y = target_y_mm + shift_r * std::sin(theta);
            if (pose_validator && !pose_validator(cand_x, cand_y, grasp_z_mm)) {
                continue;
            }
            std::string cand_id;
            const float m = evalCandidate(cand_x, cand_y, cand_id);
            if (m >= 0.0f) {
                if (!found_bias || shift_r < best_bias_norm - 0.1f ||
                    (std::fabs(shift_r - best_bias_norm) <= 0.1f && m > best_margin)) {
                    found_bias = true;
                    best_bias_norm = shift_r;
                    best_margin = m;
                    best_x = cand_x;
                    best_y = cand_y;
                }
            }
        }
        if (found_bias) {
            break;
        }
    }

    if (found_bias) {
        res.status = ClawPrecheckStatus::kBiasedClear;
        res.adjusted_x_mm = best_x;
        res.adjusted_y_mm = best_y;
        res.bias_x_mm = best_x - target_x_mm;
        res.bias_y_mm = best_y - target_y_mm;
        res.min_radial_margin_mm = best_margin;
        std::ostringstream oss;
        oss << "claw_bias_applied obstacle=" << res.blocking_obstacle_id
            << " bias_dx_mm=" << res.bias_x_mm << " bias_dy_mm=" << res.bias_y_mm;
        res.detail = oss.str();
        return res;
    }

    res.status = ClawPrecheckStatus::kCollisionBlocked;
    res.min_radial_margin_mm = nominal_margin;
    std::ostringstream oss;
    oss << "claw_interference_rejected obstacle=" << res.blocking_obstacle_id
        << " deficit_mm=" << (-nominal_margin);
    res.detail = oss.str();
    return res;
}

TrajectoryClearanceReport DeskObstacleGrid::verifyTrajectoryClearance(
    const CorridorWaypoint3f& start_pt,
    const std::vector<CorridorWaypoint3f>& waypoints) const noexcept {
    TrajectoryClearanceReport rep{};
    if (waypoints.empty() || obstacles_.empty()) {
        return rep;
    }

    std::vector<CorridorWaypoint3f> poly;
    poly.reserve(waypoints.size() + 1U);
    poly.push_back(start_pt);
    poly.insert(poly.end(), waypoints.begin(), waypoints.end());

    for (std::size_t seg = 0; seg + 1U < poly.size(); ++seg) {
        const auto& a = poly[seg];
        const auto& b = poly[seg + 1U];
        const float seg_len =
            std::sqrt((b.x_mm - a.x_mm) * (b.x_mm - a.x_mm) +
                      (b.y_mm - a.y_mm) * (b.y_mm - a.y_mm) +
                      (b.z_mm - a.z_mm) * (b.z_mm - a.z_mm));
        const int samples = std::max(4, static_cast<int>(std::ceil(seg_len / 5.0f)));

        for (int s = 0; s <= samples; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(samples);
            const float px = a.x_mm + t * (b.x_mm - a.x_mm);
            const float py = a.y_mm + t * (b.y_mm - a.y_mm);
            const float pz = a.z_mm + t * (b.z_mm - a.z_mm);
            const float payload_bottom_z = pz - cfg_.carried_payload_drop_mm;

            for (const auto& obs : obstacles_) {
                if (obs.height_mm <= 0.0f || obs.radius_mm <= 0.0f) {
                    continue;
                }
                const float radial_clearance =
                    std::hypot(px - obs.x_mm, py - obs.y_mm) -
                    (cfg_.payload_radius_mm + obs.radius_mm);
                const float vertical_clearance = payload_bottom_z - obs.height_mm;
                // In 2.5D cylinder geometry, clearing EITHER laterally OR vertically avoids collision:
                // positive separation = max(radial_clearance, vertical_clearance) when one >= 0!
                float clearance = 0.0f;
                if (radial_clearance >= 0.0f && vertical_clearance >= 0.0f) {
                    clearance = std::hypot(radial_clearance, vertical_clearance);
                } else {
                    clearance = std::max(radial_clearance, vertical_clearance);
                }

                if (clearance < rep.min_clearance_mm) {
                    rep.min_clearance_mm = clearance;
                    rep.closest_obstacle_id = obs.id.empty() ? obs.label : obs.id;
                    rep.worst_segment_index = seg;
                }
                if (clearance < 0.0f) {
                    rep.collision_free = false;
                }
            }
        }
    }

    return rep;
}

SafeCorridorPlan DeskObstacleGrid::planSafeCorridor(
    float start_x_mm,
    float start_y_mm,
    float goal_x_mm,
    float goal_y_mm,
    float goal_place_z_mm,
    const PoseValidatorFn& pose_validator) const {
    SafeCorridorPlan plan{};
    const float tube_radius = cfg_.payload_radius_mm + cfg_.horizontal_margin_mm;

    auto isPoseValid = [&](float x, float y, float z) -> bool {
        if (x < cfg_.x_min_mm || x > cfg_.x_max_mm || y < cfg_.y_min_mm || y > cfg_.y_max_mm) {
            return false;
        }
        return !pose_validator || pose_validator(x, y, z);
    };

    const float line_max_obs_h =
        maxObstacleHeightAlongSegment(start_x_mm, start_y_mm, goal_x_mm, goal_y_mm, tube_radius);
    plan.max_line_obstacle_height_mm = line_max_obs_h;

    const float required_overflight_z =
        (line_max_obs_h > 0.0f)
            ? (line_max_obs_h + cfg_.carried_payload_drop_mm + cfg_.vertical_margin_mm)
            : cfg_.nominal_transit_z_mm;

    // Case 1 & 2: Direct nominal transit OR Vertical Overflight to Z_clear <= max_overflight_z_mm
    if (required_overflight_z <= cfg_.max_overflight_z_mm) {
        const float cruise_z = std::max(cfg_.nominal_transit_z_mm, required_overflight_z);
        if (isPoseValid(start_x_mm, start_y_mm, cruise_z) &&
            isPoseValid(goal_x_mm, goal_y_mm, cruise_z) &&
            isPoseValid(goal_x_mm, goal_y_mm, goal_place_z_mm)) {
            // Ensure vertical landing column at goal is not physically occupied by an obstacle
            const float goal_obs_h = maxHeightInDisk(goal_x_mm, goal_y_mm, tube_radius);
            if (goal_obs_h <= 0.0f ||
                (goal_place_z_mm - cfg_.carried_payload_drop_mm) >=
                    goal_obs_h + cfg_.vertical_margin_mm) {
                plan.ok = true;
                plan.strategy = (cruise_z > cfg_.nominal_transit_z_mm + 0.5f)
                                    ? CorridorStrategy::kElevatedOverflight
                                    : CorridorStrategy::kDirectNominal;
                plan.cruise_z_mm = cruise_z;
                plan.waypoints.push_back(CorridorWaypoint3f{start_x_mm, start_y_mm, cruise_z});
                plan.waypoints.push_back(CorridorWaypoint3f{goal_x_mm, goal_y_mm, cruise_z});
                plan.waypoints.push_back(
                    CorridorWaypoint3f{goal_x_mm, goal_y_mm, goal_place_z_mm});

                const auto rep = verifyTrajectoryClearance(
                    CorridorWaypoint3f{start_x_mm, start_y_mm, cruise_z}, plan.waypoints);
                plan.min_clearance_mm = rep.min_clearance_mm;
                plan.diagnostic =
                    (plan.strategy == CorridorStrategy::kElevatedOverflight)
                        ? "elevated_vertical_overflight_corridor"
                        : "direct_nominal_corridor";
                return plan;
            }
        }
    }

    // Case 3: Tall obstacle exceeds vertical overflight ceiling -> 2.5D A* lateral bypass at cruise_z
    const float detour_z = std::min(cfg_.max_overflight_z_mm,
                                    std::max(cfg_.nominal_transit_z_mm, 260.0f));
    const float max_passable_obs_h =
        std::max(0.0f, detour_z - cfg_.carried_payload_drop_mm - cfg_.vertical_margin_mm);

    int sr = 0;
    int sc = 0;
    int gr = 0;
    int gc = 0;
    if (!worldToCell(start_x_mm, start_y_mm, sr, sc) ||
        !worldToCell(goal_x_mm, goal_y_mm, gr, gc) ||
        !isPoseValid(goal_x_mm, goal_y_mm, goal_place_z_mm)) {
        plan.ok = false;
        plan.strategy = CorridorStrategy::kBlocked;
        plan.diagnostic = "start_or_goal_outside_grid_or_safety_envelope";
        return plan;
    }

    const std::size_t total_cells = static_cast<std::size_t>(rows_ * cols_);
    std::vector<uint8_t> blocked(total_cells, 0U);
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            float wx = 0.0f;
            float wy = 0.0f;
            cellToWorldCenter(r, c, wx, wy);
            if (!isPoseValid(wx, wy, detour_z) ||
                maxHeightInDisk(wx, wy, tube_radius) > max_passable_obs_h) {
                blocked[static_cast<std::size_t>(r * cols_ + c)] = 1U;
            }
        }
    }

    const std::size_t start_idx = static_cast<std::size_t>(sr * cols_ + sc);
    const std::size_t goal_idx = static_cast<std::size_t>(gr * cols_ + gc);
    if (blocked[start_idx] != 0U || blocked[goal_idx] != 0U) {
        plan.ok = false;
        plan.strategy = CorridorStrategy::kBlocked;
        plan.diagnostic = "start_or_goal_collides_with_tall_obstacle";
        return plan;
    }

    struct AStarNode {
        float f_cost = 0.0f;
        int idx = 0;
        bool operator>(const AStarNode& other) const noexcept { return f_cost > other.f_cost; }
    };

    std::vector<float> g_score(total_cells, std::numeric_limits<float>::infinity());
    std::vector<int> parent(total_cells, -1);
    std::priority_queue<AStarNode, std::vector<AStarNode>, std::greater<AStarNode>> open_set;

    auto octileHeuristic = [&](int r, int c) -> float {
        const float dr = static_cast<float>(std::abs(r - gr));
        const float dc = static_cast<float>(std::abs(c - gc));
        return cfg_.cell_size_mm * (std::max(dr, dc) + 0.41421356f * std::min(dr, dc));
    };

    g_score[start_idx] = 0.0f;
    open_set.push(AStarNode{octileHeuristic(sr, sc), static_cast<int>(start_idx)});

    static constexpr int kDr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    static constexpr int kDc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

    bool reached = false;
    while (!open_set.empty()) {
        const AStarNode top = open_set.top();
        open_set.pop();
        if (static_cast<std::size_t>(top.idx) == goal_idx) {
            reached = true;
            break;
        }
        const int cr = top.idx / cols_;
        const int cc = top.idx - cr * cols_;
        const float cur_g = g_score[static_cast<std::size_t>(top.idx)];
        if (top.f_cost > cur_g + octileHeuristic(cr, cc) + 1.0f) {
            continue;
        }

        for (int dir = 0; dir < 8; ++dir) {
            const int nr = cr + kDr[dir];
            const int nc = cc + kDc[dir];
            if (nr < 0 || nr >= rows_ || nc < 0 || nc >= cols_) {
                continue;
            }
            const std::size_t n_idx = static_cast<std::size_t>(nr * cols_ + nc);
            if (blocked[n_idx] != 0U) {
                continue;
            }
            // Prevent diagonal corner-cutting across blocked orthogonal neighbors
            if (kDr[dir] != 0 && kDc[dir] != 0) {
                if (blocked[static_cast<std::size_t>(cr * cols_ + nc)] != 0U ||
                    blocked[static_cast<std::size_t>(nr * cols_ + cc)] != 0U) {
                    continue;
                }
            }
            const float step_cost =
                ((kDr[dir] != 0 && kDc[dir] != 0) ? 1.41421356f : 1.0f) * cfg_.cell_size_mm;
            const float cand_g = cur_g + step_cost;
            if (cand_g + 1e-3f < g_score[n_idx]) {
                g_score[n_idx] = cand_g;
                parent[n_idx] = top.idx;
                open_set.push(AStarNode{cand_g + octileHeuristic(nr, nc), static_cast<int>(n_idx)});
            }
        }
    }

    if (!reached) {
        plan.ok = false;
        plan.strategy = CorridorStrategy::kBlocked;
        plan.diagnostic = "no_collision_free_25d_corridor";
        return plan;
    }

    // Reconstruct raw grid path in world XY
    std::vector<std::pair<float, float>> raw_xy;
    int cur = static_cast<int>(goal_idx);
    while (cur >= 0) {
        float wx = 0.0f;
        float wy = 0.0f;
        if (static_cast<std::size_t>(cur) == start_idx) {
            wx = start_x_mm;
            wy = start_y_mm;
        } else if (static_cast<std::size_t>(cur) == goal_idx) {
            wx = goal_x_mm;
            wy = goal_y_mm;
        } else {
            cellToWorldCenter(cur / cols_, cur % cols_, wx, wy);
        }
        raw_xy.emplace_back(wx, wy);
        cur = parent[static_cast<std::size_t>(cur)];
    }
    std::reverse(raw_xy.begin(), raw_xy.end());

    // String-pulling line-of-sight shortcutting so output has minimal crisp detour waypoints!
    auto segmentClearAtDetourZ = [&](float ax, float ay, float bx, float by) -> bool {
        if (maxObstacleHeightAlongSegment(ax, ay, bx, by, tube_radius) > max_passable_obs_h) {
            return false;
        }
        const float d = std::hypot(bx - ax, by - ay);
        const int steps = std::max(2, static_cast<int>(std::ceil(d / cfg_.cell_size_mm)));
        for (int s = 1; s < steps; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(steps);
            if (!isPoseValid(ax + t * (bx - ax), ay + t * (by - ay), detour_z)) {
                return false;
            }
        }
        return true;
    };

    std::vector<std::pair<float, float>> simplified;
    simplified.push_back(raw_xy.front());
    std::size_t anchor = 0U;
    while (anchor + 1U < raw_xy.size()) {
        std::size_t farthest = anchor + 1U;
        for (std::size_t probe = raw_xy.size() - 1U; probe > anchor + 1U; --probe) {
            if (segmentClearAtDetourZ(raw_xy[anchor].first, raw_xy[anchor].second,
                                      raw_xy[probe].first, raw_xy[probe].second)) {
                farthest = probe;
                break;
            }
        }
        simplified.push_back(raw_xy[farthest]);
        anchor = farthest;
    }

    plan.ok = true;
    plan.strategy = CorridorStrategy::kLateralDetour;
    plan.cruise_z_mm = detour_z;
    for (const auto& xy : simplified) {
        plan.waypoints.push_back(CorridorWaypoint3f{xy.first, xy.second, detour_z});
    }
    plan.waypoints.push_back(CorridorWaypoint3f{goal_x_mm, goal_y_mm, goal_place_z_mm});

    const auto rep = verifyTrajectoryClearance(
        CorridorWaypoint3f{start_x_mm, start_y_mm, detour_z}, plan.waypoints);
    plan.min_clearance_mm = rep.min_clearance_mm;
    plan.diagnostic = "lateral_25d_astar_detour_corridor";
    return plan;
}

}  // namespace luma::algo
