#pragma once

#include <cmath>
#include <cstdint>

namespace qboDxl {
inline bool axModel(uint16_t model) { return model == 12 || model == 18; }
inline bool positionValid(int32_t value) { return value >= 0 && value <= 1023; }
inline bool directedValid(int32_t value) { return value >= 0 && value <= 2047; }
inline bool jointMode(int32_t cw, int32_t ccw) {
    return positionValid(cw) && positionValid(ccw) && cw < ccw;
}
inline double signedMagnitude(int32_t raw, bool invert) {
    const double sign = ((raw & 1024) != 0) != invert ? -1.0 : 1.0;
    return sign * (raw & 1023);
}
// AX joint mode: one speed count = 0.111 rpm. Direction bit 10 is CW.
inline double speedRadPerSec(int32_t raw, bool invert) {
    return directedValid(raw) ? signedMagnitude(raw, invert) * (0.111 * 6.283185307179586 / 60.0) : NAN;
}
// Load is an inferred output ratio, not measured current or torque.
inline double loadPercent(int32_t raw) {
    return directedValid(raw) ? (raw & 1023) * 100.0 / 1023.0 : NAN;
}

enum class Health { RegisterFailure, UnsupportedMode, Temperature, Voltage, Feedback,
                    TorqueMismatch, LimitMismatch, PositionError, Idle, Ok };

inline Health evaluate(bool read_ok, bool joint_mode, bool feedback_ok,
                       double temperature, double voltage, double temp_warn,
                       double volt_min, double volt_max, bool torque, bool software_torque,
                       int actual_limit, int configured_limit, int error, int error_threshold) {
    if (!read_ok) return Health::RegisterFailure;
    if (!joint_mode) return Health::UnsupportedMode;
    if (temperature > temp_warn) return Health::Temperature;
    if (voltage < volt_min || voltage > volt_max) return Health::Voltage;
    if (!feedback_ok) return Health::Feedback;
    if (torque != software_torque) return Health::TorqueMismatch;
    if (actual_limit != configured_limit) return Health::LimitMismatch;
    if (torque && std::abs(error) > error_threshold) return Health::PositionError;
    return torque ? Health::Ok : Health::Idle;
}
}
