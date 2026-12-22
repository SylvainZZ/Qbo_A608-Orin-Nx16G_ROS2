#pragma once

#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <qbo_msgs/msg/nose.hpp>
#include <qbo_msgs/srv/test_leds.hpp>
#include "qbo_arduqbo/drivers/qboduino_driver.h"
#include "qbo_arduqbo/drivers/head_coordinator.hpp"
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>



class NoseController : public rclcpp::Node {
public:
  NoseController(std::shared_ptr<QboDuinoDriver> driver, const rclcpp::NodeOptions & options = rclcpp::NodeOptions(), std::shared_ptr<HeadCoordinator> head = nullptr);

private:
  // Souscription au topic du nez
  rclcpp::Subscription<qbo_msgs::msg::Nose>::SharedPtr nose_sub_;
  rclcpp::Service<qbo_msgs::srv::TestLeds>::SharedPtr test_leds_srv_;

  std::shared_ptr<QboDuinoDriver> driver_;
  std::shared_ptr<HeadCoordinator> head_;
  qboHead::Action legacy_;

  // Diagnostic
  diagnostic_updater::Updater updater_;


  // Paramètres
  double rate_{5.0};
  std::string topic_{"nose_ctrl/cmd_nose"};

  // Callback ROS
  void setNose(const qbo_msgs::msg::Nose::SharedPtr msg);
  void testNoseLedsCallback(const std::shared_ptr<qbo_msgs::srv::TestLeds::Request>,
                           std::shared_ptr<qbo_msgs::srv::TestLeds::Response>);
  void produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
};

