#include "qbo_arduqbo/controllers/battery_controller.hpp"
#include "qbo_arduqbo/controllers/battery_warning_policy.hpp"
#include <chrono>
#include <sstream>
#include <cmath>
#include <exception>

using namespace std::chrono_literals;

CBatteryController::CBatteryController(
    std::shared_ptr<QboDuinoDriver> driver,
    const rclcpp::NodeOptions & options)
    : rclcpp::Node("battery_ctrl", "qbo_arduqbo", options),
      updater_(
          this->get_node_base_interface(),
          this->get_node_clock_interface(),
          this->get_node_logging_interface(),
          this->get_node_parameters_interface(),
          this->get_node_timers_interface(),
          this->get_node_topics_interface(),
          1.0),
      driver_(driver),
      level_(0),
      stat_(0)
{
    // Reading parameters
    get_parameter("error_battery_level", error_battery_level_);
    get_parameter("warn_battery_level", warn_battery_baseline_);
    get_parameter("capacity_ah", capacity_ah_);
    get_parameter("nominal_voltage", nominal_voltage_);
    get_parameter("battery_type", battery_type_);
    get_parameter("voltage_filter_size", voltage_filter_size_);

    // Validation only: do not update a cached value from a pre-commit callback.
    // The diagnostic reads the committed ROS parameter on its normal tick.
    parameter_callback_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & parameters) {
            return validateParameters(parameters);
        });

    // Diagnostics
    updater_.setHardwareID("Qboard_3");
    updater_.add("Battery Status", this, &CBatteryController::diagnosticCallback);

    RCLCPP_INFO(this->get_logger(), "✅ CBatteryController initialized with:\n"
                                "       - Battery type: %s\n"
                                "       - Nominal voltage: %.2f V\n"
                                "       - Capacity: %.2f Ah\n"
                                "       - Warning level: %.2f V\n"
                                "       - Error level: %.2f V\n"
                                "       - Voltage filter size: %d samples",
            battery_type_.c_str(), nominal_voltage_, capacity_ah_,
            warn_battery_baseline_, error_battery_level_, voltage_filter_size_);
}

rcl_interfaces::msg::SetParametersResult CBatteryController::validateParameters(
    const std::vector<rclcpp::Parameter> & parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & parameter : parameters) {
        if (parameter.get_name() == "error_battery_level") {
            result.successful = false;
            result.reason = "Critical battery threshold is fixed at startup";
            return result;
        }
        if (parameter.get_name() == "warn_battery_level" &&
            (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
             !qbo_battery_warning::allowed(parameter.as_double(), warn_battery_baseline_,
                                           error_battery_level_, nominal_voltage_))) {
            result.successful = false;
            result.reason = "Warning threshold must be a finite double between startup warning and software upper bound";
            return result;
        }
    }
    return result;
}

std::string formatDouble(double value, int precision = 2)
{
    std::ostringstream out;
    out.precision(precision);
    out << std::fixed << value;
    return out.str();
}

void CBatteryController::diagnosticCallback(diagnostic_updater::DiagnosticStatusWrapper &status)
{
    int code=driver_->getBattery(level_,stat_);
    if (code<0) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE, "Battery Controller: No communication with the Qboard_3");
        return;
    }

    double voltage_raw = level_ / 10.0;

    // Ajouter la nouvelle valeur à l'historique
    voltage_history_.push_back(voltage_raw);

    // Limiter la taille de l'historique
    if (voltage_history_.size() > static_cast<size_t>(voltage_filter_size_)) {
        voltage_history_.pop_front();
    }

    // Calculer la moyenne des valeurs
    double voltage = std::accumulate(voltage_history_.begin(), voltage_history_.end(), 0.0) / voltage_history_.size();

    status.add("Voltage", formatDouble(voltage)); // in volts
    status.add("Type", battery_type_); // e.g. "Li-ion", "NiMH", or other
    status.add("Nominal Voltage", formatDouble(nominal_voltage_)); // in volts
    status.add("Capacity", formatDouble(capacity_ah_)); // in Ah
    status.add("Status", std::to_string(stat_));

    uint8_t charge_mode = (stat_ >> 3) & 0x07;  // bits 5-3
    bool ext_power = (stat_ >> 2) & 0x01;       // bit 2
    bool pc_on     = (stat_ >> 1) & 0x01;       // bit 1
    bool boards_on = stat_ & 0x01;              // bit 0

    status.add("Charge Mode", std::to_string(charge_mode));
    status.add("External Power", ext_power ? "True" : "False");
    status.add("Power PC", pc_on ? "True" : "False");
    status.add("Power Qboard", boards_on ? "True" : "False");

    std::string charge_desc;
    switch (charge_mode) {
        case 1:
            charge_desc = "Charging (constant current)";
            break;
        case 2:
            charge_desc = "Charging (constant voltage)";
            break;
        case 3:
            charge_desc = "Fully charged";
            break;
        case 4:
            charge_desc = "Battery operation";
            break;
        default:
            charge_desc = "Unknown/invalid charge mode";
            break;
    }
    status.add("Charge Mode Description", charge_desc);

    // Read the committed value, not a parameter proposal. Only the diagnostic
    // warning is dynamic; never write to the QBoards or change the error limit.
    double requested_warning = warn_battery_baseline_;
    bool valid_warning = false;
    try {
        valid_warning = get_parameter("warn_battery_level", requested_warning) &&
            qbo_battery_warning::allowed(requested_warning, warn_battery_baseline_,
                                         error_battery_level_, nominal_voltage_);
    } catch (const std::exception &) {
        // Fall back to the original startup behaviour, visibly in diagnostics.
        requested_warning = warn_battery_baseline_;
    }
    const double warning = qbo_battery_warning::effective(
        requested_warning, warn_battery_baseline_, valid_warning, charge_mode, ext_power);
    status.add("Warning Threshold V", formatDouble(warning));
    status.add("Warning Threshold Requested V", valid_warning ? formatDouble(requested_warning) : "Unavailable");
    status.add("Warning Threshold Baseline V", formatDouble(warn_battery_baseline_));
    status.add("Warning Threshold Limit V", formatDouble(
        qbo_battery_warning::upper_bound(warn_battery_baseline_, nominal_voltage_)));
    status.add("Critical Threshold V", formatDouble(error_battery_level_));
    status.add("Warning Threshold Valid", valid_warning ? "True" : "False");
    status.add("Warning Threshold Override", warning > warn_battery_baseline_ ? "True" : "False");

    switch (qbo_battery_warning::classify(pc_on, voltage, error_battery_level_, warning)) {
        case qbo_battery_warning::Health::POWER_PC_OFF:
            status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Battery Controller: Power PC Off");
            break;
        case qbo_battery_warning::Health::EMPTY:
            status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Battery Controller: Empty battery");
            break;
        case qbo_battery_warning::Health::LOW:
            status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Battery Controller: Low battery");
            break;
        case qbo_battery_warning::Health::OK:
            status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Battery Controller: Battery OK");
            break;
    }
}
