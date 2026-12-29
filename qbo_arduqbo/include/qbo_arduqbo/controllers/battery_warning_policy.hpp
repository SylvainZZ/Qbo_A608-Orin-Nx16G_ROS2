#pragma once

#include <algorithm>
#include <cmath>

namespace qbo_battery_warning {

// This is a bounded SOFTWARE diagnostic override, not a battery or charger limit.
// Never permit a live request to lower the warning below the startup setting.
inline double upper_bound(double baseline, double nominal) {
    return std::max(baseline, nominal + 1.0);
}

inline bool allowed(double requested, double baseline, double critical, double nominal) {
    return std::isfinite(requested) && std::isfinite(baseline) &&
           std::isfinite(critical) && std::isfinite(nominal) &&
           critical > 0.0 && nominal > 0.0 && baseline >= critical &&
           std::isfinite(upper_bound(baseline, nominal)) &&
           requested >= baseline && requested <= upper_bound(baseline, nominal);
}

// The raised warning is only exercised during coherent battery operation.
// As soon as external supply is declared, use the unmodified startup warning,
// including during FULL. Never suppress a genuine warning/critical condition.
inline double effective(double requested, double baseline, bool valid,
                        unsigned charge_mode, bool external_power) {
    return valid && charge_mode == 4 && !external_power ? requested : baseline;
}

enum class Health { POWER_PC_OFF, EMPTY, LOW, OK };

inline Health classify(bool pc_on, double voltage, double critical, double warning) {
    if (!pc_on) return Health::POWER_PC_OFF;
    if (voltage < critical) return Health::EMPTY;
    if (voltage <= warning) return Health::LOW;
    return Health::OK;
}

}  // namespace qbo_battery_warning
