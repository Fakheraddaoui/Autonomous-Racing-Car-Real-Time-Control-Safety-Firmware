#include "racing_path_planner/pure_pursuit.hpp"
#include <algorithm>

namespace racing {

PurePursuit::PurePursuit(double wheelbase_m, double lookahead_min_m,
                         double lookahead_gain_s, double max_steer_rad)
    : wheelbase_(wheelbase_m), ld_min_(lookahead_min_m),
      ld_gain_(lookahead_gain_s), max_steer_(max_steer_rad) {}

void PurePursuit::setPath(std::vector<Point2D> path) { path_ = std::move(path); }

double PurePursuit::lookaheadDistance(double speed) const
{
    return std::max(ld_min_, ld_gain_ * speed);
}

std::optional<Point2D> PurePursuit::findLookaheadPoint(const VehicleState& s, double ld) const
{
    // First path point at distance >= ld ahead of the vehicle.
    for (const auto& p : path_) {
        const double dx = p.x - s.pos.x;
        const double dy = p.y - s.pos.y;
        const double dist = std::hypot(dx, dy);
        // Must be in front of the vehicle (positive projection on heading)
        const double forward = dx * std::cos(s.yaw) + dy * std::sin(s.yaw);
        if (dist >= ld && forward > 0.0) return p;
    }
    return std::nullopt;
}

std::optional<SteeringCommand> PurePursuit::compute(const VehicleState& s) const
{
    if (path_.empty()) return std::nullopt;

    const double ld = lookaheadDistance(s.speed);
    const auto target = findLookaheadPoint(s, ld);
    if (!target) return std::nullopt;

    // Transform target into vehicle frame
    const double dx = target->x - s.pos.x;
    const double dy = target->y - s.pos.y;
    const double x_v =  dx * std::cos(s.yaw) + dy * std::sin(s.yaw);
    const double y_v = -dx * std::sin(s.yaw) + dy * std::cos(s.yaw);
    (void)x_v;

    const double curvature = 2.0 * y_v / (ld * ld);
    double steer = std::atan(wheelbase_ * curvature);
    steer = std::clamp(steer, -max_steer_, max_steer_);

    // Slow down in tight curves
    const double target_speed = std::max(1.0, 6.0 * (1.0 - std::abs(steer) / max_steer_));

    return SteeringCommand{steer, target_speed};
}

} // namespace racing
