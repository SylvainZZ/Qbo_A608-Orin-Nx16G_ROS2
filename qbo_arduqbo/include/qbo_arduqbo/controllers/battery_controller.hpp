#pragma once

#include "rclcpp/rclcpp.hpp"
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_updater/publisher.hpp>

#include "qbo_arduqbo/drivers/qboduino_driver.h"


#include <deque>
#include <numeric>
#include <vector>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

class CBatteryController : public rclcpp::Node {
public:
    CBatteryController(
        std::shared_ptr<QboDuinoDriver> driver,
        const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    void diagnosticCallback(diagnostic_updater::DiagnosticStatusWrapper &status);
    rcl_interfaces::msg::SetParametersResult validateParameters(
        const std::vector<rclcpp::Parameter> & parameters);

    // ROS2
    diagnostic_updater::Updater updater_;

    // Driver série vers la base Q.bo
    std::shared_ptr<QboDuinoDriver> driver_;

    // État batterie brut
    // std::string name_;
    float level_;
    uint8_t stat_;

    double error_battery_level_ = 12.0;
    double warn_battery_baseline_ = 12.0;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
    double capacity_ah_= 12.0;
    double nominal_voltage_= 12.0;
    std::string battery_type_ = "Unknown";

    // Filtrage de la tension
    std::deque<double> voltage_history_;
    int voltage_filter_size_ = 10;

};
