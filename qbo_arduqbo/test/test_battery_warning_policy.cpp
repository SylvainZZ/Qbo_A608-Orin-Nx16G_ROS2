#include "qbo_arduqbo/controllers/battery_warning_policy.hpp"
#include <iostream>
#include <cstdlib>
#include <limits>

int main() {
    using namespace qbo_battery_warning;
    const double critical = 11.5, baseline = 12.2, nominal = 13.2, raised = 13.4;
    auto check = [](bool ok, const char* text) {
        if (!ok) { std::cerr << "FAIL: " << text << '\n'; std::exit(1); }
        std::cout << "PASS: " << text << '\n';
    };
    check(allowed(baseline, baseline, critical, nominal), "startup value may be restored");
    check(allowed(raised, baseline, critical, nominal), "bounded upward override");
    check(allowed(upper_bound(baseline, nominal), baseline, critical, nominal), "upper bound inclusive");
    check(!allowed(12.1, baseline, critical, nominal), "cannot weaken startup warning");
    check(!allowed(11.5, baseline, critical, nominal), "cannot lower to critical");
    check(!allowed(15.0, baseline, critical, nominal), "raising beyond software bound rejected");
    check(!allowed(std::numeric_limits<double>::quiet_NaN(), baseline, critical, nominal), "NaN rejected");
    check(!allowed(std::numeric_limits<double>::infinity(), baseline, critical, nominal), "infinity rejected");
    check(!allowed(raised, 10.0, critical, nominal), "invalid startup ordering rejects override");
    auto warn = effective(raised, baseline, true, 4, false);
    check(warn == raised && classify(true, 13.1, critical, warn) == Health::LOW, "real normal voltage with raised warning");
    check(classify(true, 13.1, critical, baseline) == Health::OK, "original classification restored");
    check(classify(true, 11.49, critical, warn) == Health::EMPTY, "critical unchanged");
    check(classify(false, 13.1, critical, warn) == Health::POWER_PC_OFF, "power-off error takes precedence");
    check(classify(true, baseline, critical, baseline) == Health::LOW, "warning inclusive as before");
    check(classify(true, critical, critical, baseline) == Health::LOW, "critical strict boundary unchanged");
    for (unsigned mode : {1u, 2u, 3u}) {
        check(effective(raised, baseline, true, mode, true) == baseline, "external supply uses baseline");
    }
    check(effective(raised, baseline, true, 4, true) == baseline, "contradictory flags cannot apply override");
    check(effective(raised, baseline, true, 0, false) == baseline, "unknown charge mode cannot apply override");
    check(effective(raised, baseline, false, 4, false) == baseline, "invalid parameter falls back visibly");
    check(classify(true, 12.0, critical, effective(raised, baseline, true, 1, true)) == Health::LOW,
          "genuine low warning on charger not suppressed");
}
