#pragma once

#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <qbo_msgs/msg/mouth.hpp>
#include <qbo_msgs/srv/test_leds.hpp>
#include <qbo_msgs/srv/set_mouth_animation.hpp>
#include <qbo_msgs/srv/mouth_animation_frame.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include "qbo_arduqbo/drivers/qboduino_driver.h"
#include "qbo_arduqbo/drivers/head_coordinator.hpp"
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/diagnostic_status_wrapper.hpp>

class MouthController : public rclcpp::Node {
public:
  MouthController(std::shared_ptr<QboDuinoDriver> driver, const rclcpp::NodeOptions & options = rclcpp::NodeOptions(), std::shared_ptr<HeadCoordinator> head = nullptr);

private:
  // Souscription au topic bouche
  rclcpp::Subscription<qbo_msgs::msg::Mouth>::SharedPtr mouth_sub_;
  rclcpp::Service<qbo_msgs::srv::TestLeds>::SharedPtr test_leds_srv_;
  std::shared_ptr<QboDuinoDriver> driver_;
  std::shared_ptr<HeadCoordinator> head_;
  qboHead::Action legacy_;

  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr level_sub_;
  rclcpp::Service<qbo_msgs::srv::SetMouthAnimation>::SharedPtr arm_srv_, alias_srv_;
  rclcpp::Service<qbo_msgs::srv::MouthAnimationFrame>::SharedPtr session_srv_;
  void armCallback(const std::shared_ptr<qbo_msgs::srv::SetMouthAnimation::Request>,
                   std::shared_ptr<qbo_msgs::srv::SetMouthAnimation::Response>);
  // Paramètres
  double rate_{5.0};
  std::string topic_{"mouth_ctrl/cmd_mouth"};

  // Callback ROS
  void setMouth(const qbo_msgs::msg::Mouth::SharedPtr msg);
  void testMouthLedsCallback(const std::shared_ptr<qbo_msgs::srv::TestLeds::Request>,
                           std::shared_ptr<qbo_msgs::srv::TestLeds::Response>);

  // Diagnostic updater
  diagnostic_updater::Updater updater_;
  void produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
};

