#pragma once
#include <vector>
#include <optional>
#include <cmath>

namespace racing {

struct Point2D { double x{0.0}, y{0.0}; };

struct VehicleState {
    Point2D pos;
    double  yaw{0.0};   // rad
    double  speed{0.0}; // m/s
};

struct SteeringCommand {
    double steering_angle; // rad
    double target_speed;   // m/s
};

class PurePursuit {
public:
    PurePursuit(double wheelbase_m, double lookahead_min_m,
                double lookahead_gain_s, double max_steer_rad);

    void setPath(std::vector<Point2D> path);

    // Returns nullopt when no valid lookahead point exists (end of path).
    std::optional<SteeringCommand> compute(const VehicleState& state) const;

    double lookaheadDistance(double speed) const;

private:
    std::optional<Point2D> findLookaheadPoint(const VehicleState& s, double ld) const;

    double wheelbase_;
    double ld_min_;
    double ld_gain_;
    double max_steer_;
    std::vector<Point2D> path_;
};

} // namespace racing
