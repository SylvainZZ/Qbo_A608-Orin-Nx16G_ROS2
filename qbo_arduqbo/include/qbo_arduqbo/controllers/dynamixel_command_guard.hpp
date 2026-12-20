#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>
#include <set>
#include "qbo_arduqbo/controllers/dynamixel_feedback.hpp"

namespace qboDxl {
constexpr double speedUnit = 0.111 * 6.283185307179586 / 60.0;
struct CommandPlan { int32_t goal = 0; int32_t speed = 0; };
struct JointLimits {
    double minAngle, maxAngle, radPerTick, maxSpeed;
    int neutral, cw, ccw;
    bool invert;
};
inline bool validLimits(const JointLimits &l) {
    return std::isfinite(l.minAngle) && std::isfinite(l.maxAngle) &&
        std::isfinite(l.radPerTick) && l.radPerTick > 0 &&
        std::isfinite(l.maxSpeed) && l.maxSpeed >= speedUnit &&
        l.minAngle <= l.maxAngle && positionValid(l.neutral) && jointMode(l.cw, l.ccw);
}
inline bool planCommand(double angle, double velocity, const JointLimits &l, CommandPlan &out) {
    if (!std::isfinite(angle) || !std::isfinite(velocity) || velocity <= 0 || !validLimits(l)) return false;
    const double sign = l.invert ? -1.0 : 1.0;
    const double a = sign * l.minAngle / l.radPerTick + l.neutral;
    const double b = sign * l.maxAngle / l.radPerTick + l.neutral;
    if (!std::isfinite(a) || !std::isfinite(b)) return false;
    const double lower = std::max(std::ceil(std::min(a,b)), static_cast<double>(l.cw));
    const double upper = std::min(std::floor(std::max(a,b)), static_cast<double>(l.ccw));
    if (lower > upper) return false;
    const double requested = sign * std::clamp(angle, l.minAngle, l.maxAngle) / l.radPerTick + l.neutral;
    if (!std::isfinite(requested)) return false;
    out.goal = static_cast<int32_t>(std::clamp(std::round(requested), lower, upper));
    const double counts = std::min(velocity, l.maxSpeed) / speedUnit;
    // AX joint mode: register 0 means maximum speed, never send it.
    out.speed = static_cast<int32_t>(std::clamp(std::floor(counts), 1.0, 1023.0));
    return true;
}
inline bool validMessage(const std::vector<std::string>& names, const std::vector<double>& positions,
                         const std::vector<double>& speeds, const std::set<std::string>& known) {
    if (names.empty() || names.size() != positions.size() ||
        (!speeds.empty() && speeds.size() != names.size())) return false;
    std::set<std::string> seen;
    for (size_t i=0; i<names.size(); ++i) {
        if (!known.count(names[i]) || !seen.insert(names[i]).second || !std::isfinite(positions[i])) return false;
        if (!speeds.empty() && (!std::isfinite(speeds[i]) || speeds[i] < 0)) return false;
    }
    return true;
}
enum class WriteResult { Ok, SpeedFailed, GoalFailed, EnableFailed };
// A sleeping servo must have a valid target and speed before enabling torque.
// A failed prerequisite never triggers a subsequent write.
template<class WriteSpeed, class WriteGoal, class Enable>
WriteResult applyCommand(const CommandPlan &p, bool wake, WriteSpeed speed, WriteGoal goal, Enable enable) {
    if (!speed(p.speed)) return WriteResult::SpeedFailed;
    if (!goal(p.goal)) return WriteResult::GoalFailed;
    if (wake && !enable()) return WriteResult::EnableFailed;
    return WriteResult::Ok;
}
}
