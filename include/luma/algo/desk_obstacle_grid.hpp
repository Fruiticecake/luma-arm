#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::algo {

struct DeskObstacle25D {
    std::string id;
    std::string label;
    float x_mm = 0.0f;
    float y_mm = 0.0f;
    float radius_mm = 30.0f;
    float height_mm = 145.0f;  // Top Z height above desk plane (Z=0)
};

struct DeskObstacleGridConfig {
    float x_min_mm = 80.0f;
    float x_max_mm = 400.0f;
    float y_min_mm = -260.0f;
    float y_max_mm = 400.0f;
    float cell_size_mm = 10.0f;

    // Carried payload & gripper geometry during transit
    float payload_radius_mm = 30.0f;
    float carried_payload_drop_mm = 95.0f;  // Distance payload bottom hangs below gripper TCP Z
    float horizontal_margin_mm = 16.0f;     // Extra lateral safety buffer around obstacles
    float vertical_margin_mm = 25.0f;       // Extra vertical safety clearance above obstacle top

    float nominal_transit_z_mm = 250.0f;
    float max_overflight_z_mm = 365.0f;     // Above this ceiling, planner routes lateral 2.5D detour

    // Pre-grasp open-claw collision envelope geometry
    float open_claw_outer_radius_mm = 34.0f;  // Half-span of open gripper jaws + finger thickness
    float claw_safety_margin_mm = 6.0f;
    float max_grasp_bias_mm = 16.0f;          // Maximum lateral TCP shift while keeping bottle inside jaws
};

enum class CorridorStrategy : uint8_t {
    kDirectNominal = 0,       // Straight line at nominal_transit_z_mm is clear
    kElevatedOverflight = 1,  // Vertical climb to Z_clear > obstacle top, straight cruise, vertical descent
    kLateralDetour = 2,       // 2.5D A* horizontal bypass around tall obstacle + vertical takeoff/landing
    kBlocked = 3,             // No collision-free corridor exists within workspace bounds
};

struct CorridorWaypoint3f {
    float x_mm = 0.0f;
    float y_mm = 0.0f;
    float z_mm = 0.0f;
};

struct SafeCorridorPlan {
    bool ok = false;
    CorridorStrategy strategy = CorridorStrategy::kBlocked;
    float cruise_z_mm = 250.0f;
    float max_line_obstacle_height_mm = 0.0f;
    float min_clearance_mm = 0.0f;
    // Ordered 3D waypoints starting AFTER initial position:
    //   [0]: (start_x, start_y, cruise_z_mm)   -- vertical takeoff to safe Z_clear
    //   [1..k-1]: optional lateral detour waypoints at cruise_z_mm
    //   [k]: (goal_x, goal_y, cruise_z_mm)     -- over drop slot
    //   [k+1]: (goal_x, goal_y, goal_place_z)  -- vertical landing
    std::vector<CorridorWaypoint3f> waypoints;
    std::string diagnostic;
};

enum class ClawPrecheckStatus : uint8_t {
    kClear = 0,             // Nominal target XY has full open-claw clearance
    kBiasedClear = 1,       // Lateral offset within max_grasp_bias_mm resolves neighbor interference
    kCollisionBlocked = 2,  // Neighbor(s) too close; open claw would collide even with max safe bias
};

struct OpenClawPrecheckResult {
    ClawPrecheckStatus status = ClawPrecheckStatus::kClear;
    float adjusted_x_mm = 0.0f;
    float adjusted_y_mm = 0.0f;
    float bias_x_mm = 0.0f;
    float bias_y_mm = 0.0f;
    float min_radial_margin_mm = 0.0f;
    std::string blocking_obstacle_id;
    std::string detail;
};

struct TrajectoryClearanceReport {
    bool collision_free = true;
    float min_clearance_mm = 1e6f;
    std::string closest_obstacle_id;
    std::size_t worst_segment_index = 0;
};

// ============================================================================
// DeskObstacleGrid: 2.5D Desktop Height Occupancy Grid & Safe Corridor Planner (F25 / #60)
// ============================================================================
class DeskObstacleGrid final {
public:
    using PoseValidatorFn = std::function<bool(float x_mm, float y_mm, float z_mm)>;

    explicit DeskObstacleGrid(DeskObstacleGridConfig cfg = {});

    const DeskObstacleGridConfig& config() const noexcept { return cfg_; }
    void setConfig(DeskObstacleGridConfig cfg);

    void clear() noexcept;
    void setObstacles(std::vector<DeskObstacle25D> obstacles);
    void addObstacle(DeskObstacle25D obstacle);
    const std::vector<DeskObstacle25D>& obstacles() const noexcept { return obstacles_; }

    int rows() const noexcept { return rows_; }
    int cols() const noexcept { return cols_; }

    // Queries discretized 2.5D obstacle height (mm) at desk point (x_mm, y_mm).
    float obstacleHeightAt(float x_mm, float y_mm) const noexcept;

    // Queries maximum obstacle height inside a horizontal circular footprint (cx, cy, radius_mm).
    float maxHeightInDisk(float cx_mm, float cy_mm, float radius_mm) const noexcept;

    // Prechecks open-claw radial/vertical envelope at (target_x_mm, target_y_mm, grasp_z_mm)
    // before descending, suggesting a safe lateral bias or rejecting unsafe tight clusters.
    OpenClawPrecheckResult evaluateOpenClawGrasp(
        float target_x_mm,
        float target_y_mm,
        float grasp_z_mm,
        const PoseValidatorFn& pose_validator = {}) const;

    // Plans a collision-free "Vertical Takeoff -> Overflight / Lateral Detour -> Vertical Landing"
    // multi-waypoint trajectory from (start_x, start_y) to (goal_x, goal_y, goal_place_z).
    SafeCorridorPlan planSafeCorridor(float start_x_mm,
                                      float start_y_mm,
                                      float goal_x_mm,
                                      float goal_y_mm,
                                      float goal_place_z_mm,
                                      const PoseValidatorFn& pose_validator = {}) const;

    // Continuously samples a 3D polyline trajectory and computes exact minimum 2.5D clearance
    // between the carried payload/gripper cylinder and all obstacles.
    TrajectoryClearanceReport verifyTrajectoryClearance(
        const CorridorWaypoint3f& start_pt,
        const std::vector<CorridorWaypoint3f>& waypoints) const noexcept;

private:
    void rebuildGrid();
    bool worldToCell(float x_mm, float y_mm, int& out_r, int& out_c) const noexcept;
    void cellToWorldCenter(int r, int c, float& out_x_mm, float& out_y_mm) const noexcept;
    float maxObstacleHeightAlongSegment(float x0_mm,
                                        float y0_mm,
                                        float x1_mm,
                                        float y1_mm,
                                        float tube_radius_mm) const noexcept;

    DeskObstacleGridConfig cfg_;
    int rows_ = 0;
    int cols_ = 0;
    std::vector<float> height_grid_;
    std::vector<DeskObstacle25D> obstacles_;
};

}  // namespace luma::algo
