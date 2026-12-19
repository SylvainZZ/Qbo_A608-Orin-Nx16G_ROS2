// base_controller_ros2.cpp
#include "qbo_arduqbo/controllers/base_controller.hpp"
#include <stdexcept>

BaseController::BaseController(std::shared_ptr<QboDuinoDriver> driver, const rclcpp::NodeOptions & options)
  : Node("base_ctrl", "qbo_arduqbo", options),
    driver_(driver),
    broadcast_tf_(true),
    x_(0.0), y_(0.0), th_(0.0),
    updater_(
        this->get_node_base_interface(),
        this->get_node_clock_interface(),
        this->get_node_logging_interface(),
        this->get_node_parameters_interface(),
        this->get_node_timers_interface(),
        this->get_node_topics_interface(),
        1.0
    )
  {

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    // Lecture des paramètres
    get_parameter("rate", rate_);
    get_parameter("topic", cmd_topic_);
    get_parameter("odom_topic", odom_topic_);
    get_parameter("tf_odom_broadcast", broadcast_tf_);
    if (!has_parameter("cmd_vel_timeout")) {
        declare_parameter<double>("cmd_vel_timeout", 0.5);
    }
    get_parameter("cmd_vel_timeout", cmd_vel_timeout_);
    if (!std::isfinite(cmd_vel_timeout_) || cmd_vel_timeout_ <= 0.0 || cmd_vel_timeout_ > 1.0) {
        throw std::invalid_argument("cmd_vel_timeout must be in (0, 1] seconds");
    }

    twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic_, 10, std::bind(&BaseController::twistCallback, this, std::placeholders::_1));

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);

    reset_stall_srv_ = create_service<std_srvs::srv::Empty>(
      this->get_name() + std::string("/unlock_motors_stall"),
      std::bind(&BaseController::resetStallService, this, std::placeholders::_1, std::placeholders::_2));

    stop_base_srv_ = create_service<std_srvs::srv::Empty>(
      this->get_name() + std::string("/stop_base"),
      std::bind(&BaseController::stopBaseService, this, std::placeholders::_1, std::placeholders::_2));

    set_odometry_srv_ = this->create_service<qbo_msgs::srv::SetOdometry>(
      this->get_name() + std::string("/set_odometry"),
      std::bind(&BaseController::setOdometryService, this, std::placeholders::_1, std::placeholders::_2));

    updater_.setHardwareID("Qboard_1");
    updater_.add("Base Status", this, &BaseController::diagnosticCallback);

    timer_ = create_wall_timer(std::chrono::milliseconds((int)(1000.0 / rate_)), std::bind(&BaseController::timerCallback, this));

    publishStaticTF();
    last_time_ = now();

      // Initialiser odometry message
    last_time_ = now();

    odom_.header.stamp = last_time_;
    odom_.header.frame_id = "odom";
    odom_.child_frame_id = "base_footprint";

    // Position initiale
    odom_.pose.pose.position.x = 0.0;
    odom_.pose.pose.position.y = 0.0;
    odom_.pose.pose.position.z = 0.0;

    geometry_msgs::msg::Quaternion q = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1));
    odom_.pose.pose.orientation = q;

    // Covariance de la position
    odom_.pose.covariance = {
        0.0015, 0, 0, 0, 0, 0,
        0, 0.0015, 0, 0, 0, 0,
        0, 0, 1e-6, 0, 0, 0,
        0, 0, 0, 1e-6, 0, 0,
        0, 0, 0, 0, 1e-6, 0,
        0, 0, 0, 0, 0, 0.05
    };

    // Covariance de la vitesse
    odom_.twist.covariance = {
        0.0015, 0, 0, 0, 0, 0,
        0, 1e-6, 0, 0, 0, 0,
        0, 0, 1e-6, 0, 0, 0,
        0, 0, 0, 1e-6, 0, 0,
        0, 0, 0, 0, 1e-6, 0,
        0, 0, 0, 0, 0, 0.05
    };

    // Static TF base_footprint → base_link
    geometry_msgs::msg::TransformStamped static_tf;
    static_tf.header.stamp = now();
    static_tf.header.frame_id = "base_footprint";
    static_tf.child_frame_id = "base_link";
    static_tf.transform.translation.x = 0.0;
    static_tf.transform.translation.y = 0.0;
    static_tf.transform.translation.z = 0.02;

    tf2::Quaternion q_static;
    q_static.setRPY(0, 0, 0);
    static_tf.transform.rotation = tf2::toMsg(q_static);

    static_tf_broadcaster_->sendTransform(static_tf);

    RCLCPP_INFO(this->get_logger(), "✅ BaseController initialized with:\n"
                                "       - Rate: %.2f Hz\n"
                                "       - Command topic: %s\n"
                                "       - Odometry topic: %s\n"
                                "       - TF broadcast: %s",
            rate_, cmd_topic_.c_str(), odom_topic_.c_str(), broadcast_tf_ ? "enabled" : "disabled");
}

void BaseController::twistCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
    const float linear = static_cast<float>(msg->linear.x);
    const float angular = static_cast<float>(msg->angular.z);
    // Allow an explicit zero even when odometry is unavailable.
    if (!last_odometry_ok_ && (linear != 0.0f || angular != 0.0f)) {
        command_guard_.requestStop();
        return;
    }
    if (!command_guard_.submit(linear, angular, BaseCommandGuard::Clock::now())) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Velocity rejected: invalid values or stop awaiting acknowledgement");
    }
}

bool BaseController::dispatchMotorCommand() {
    const bool ok = command_guard_.dispatch(
        BaseCommandGuard::Clock::now(), cmd_vel_timeout_,
        [this](float linear, float angular) { return driver_->setSpeed(linear, angular); });
    if (!ok) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
            "Motor command failed; stop pending, will retry zero");
    }
    return ok;
}

void BaseController::timerCallback() {
    // Process a requested stop and the monotonic watchdog before reading odometry.
    if (!dispatchMotorCommand()) {
        return;
    }
    rclcpp::Time now = this->now();
    double elapsed = (now - last_time_).seconds();
    if (elapsed <= 0.0) {
        last_time_ = now;
        return;
    }

    float x, y, th;
    int code = driver_->getOdometry(x, y, th);
    if (code < 0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(th)) {
        last_odometry_ok_ = false;
        RCLCPP_ERROR(get_logger(), "Unable to get valid odometry from the base controller board, code: %d", code);
        if (command_guard_.motionRequested()) {
            command_guard_.requestStop();
            dispatchMotorCommand();
        }
        return;
    }

    last_odometry_ok_ = true;

    double prev_x = x_;
    double prev_y = y_;
    double prev_th = th_;

    x_ = x;
    y_ = y;
    th_ = th;

    double delta_x = x_ - prev_x;
    double delta_y = y_ - prev_y;
    double delta_th = th_ - prev_th;

    while (delta_th > M_PI) delta_th -= 2.0 * M_PI;
    while (delta_th < -M_PI) delta_th += 2.0 * M_PI;

    double vx_world = delta_x / elapsed;
    double vy_world = delta_y / elapsed;

    double dx_signed = std::cos(th_) * vx_world + std::sin(th_) * vy_world;
    double dth = delta_th / elapsed;

    tf2::Quaternion q_tf;
    q_tf.setRPY(0, 0, th_);
    geometry_msgs::msg::Quaternion q = tf2::toMsg(q_tf);

    odom_.header.stamp = now;
    odom_.header.frame_id = "odom";
    odom_.child_frame_id = "base_footprint";
    odom_.pose.pose.position.x = x_;
    odom_.pose.pose.position.y = y_;
    odom_.pose.pose.orientation = q;
    odom_.twist.twist.linear.x = dx_signed;
    odom_.twist.twist.angular.z = dth;
    odom_pub_->publish(odom_);

    if (broadcast_tf_) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = now;
        tf.header.frame_id = "odom";
        tf.child_frame_id = "base_footprint";
        tf.transform.translation.x = x_;
        tf.transform.translation.y = y_;
        tf.transform.translation.z = 0.0;
        tf.transform.rotation = q;
        tf_broadcaster_->sendTransform(tf);
    }

    last_estimated_motor_power_ = estimateMotorsPowerFromOdometry(dx_signed, dth);
}

void BaseController::publishStaticTF() {
    if (static_tf_sent_) return;

    geometry_msgs::msg::TransformStamped static_tf;
    static_tf.header.stamp = now();
    static_tf.header.frame_id = "base_footprint";
    static_tf.child_frame_id = "base_link";
    static_tf.transform.translation.z = 0.02;
    tf2::Quaternion q;
    q.setRPY(0, 0, 0);
    static_tf.transform.rotation = tf2::toMsg(q);
    static_tf_broadcaster_->sendTransform(static_tf);
    static_tf_sent_ = true;
}

double BaseController::estimateMotorsPowerFromOdometry(double linear_speed, double angular_speed)
{
    // Constantes physiques
    const double robot_mass = 8.0;        // kg
    const double gravity = 9.81;          // m/s²
    const double rolling_resistance = 0.015; // coefficient Cr
    const double motor_efficiency = 0.7;  // hypothétique rendement moteur
    // const double voltage = 12.0;          // V

    // Force de résistance
    double F_r = robot_mass * gravity * rolling_resistance; // en N

    // Puissance mécanique nécessaire
    double power_mech = F_r * std::abs(linear_speed); // en W

    // Ajout (optionnel) d’un terme pour tourner (effort inertiel)
    double power_turn = 2.0 * std::abs(angular_speed); // empirique
    power_mech += power_turn;

    // Estimation de la puissance électrique consommée
    double power_elec = power_mech / motor_efficiency;

    return power_elec;
}


void BaseController::diagnosticCallback(diagnostic_updater::DiagnosticStatusWrapper &status)
{
    uint8_t motors_state = 0;
    bool ok = driver_->getMotorsState(motors_state) >= 0;

    bool left_motor_ok = motors_state & 0x01;
    bool right_motor_ok = motors_state & 0x02;

    if (!left_motor_ok || !right_motor_ok) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                      ok ? "Motor error detected" : "Motor communication error");
    } else if (command_guard_.writeFailed()) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                      "Motor command communication error; stop pending");
    } else if (command_guard_.stopPending()) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                      "Stop awaiting acknowledgement");
    } else if (command_guard_.timedOut()) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                      "Velocity command timeout; stop sent");
    } else if (!last_odometry_ok_) {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                      "Odometry read failed");
    } else {
        status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK,
                      "Base controller operational");
    }

    // 🟢 Etat dynamique
    status.add("Left Motor OK", left_motor_ok ? "yes" : "no");
    status.add("Right Motor OK", right_motor_ok ? "yes" : "no");
    status.add("Command watchdog (s)", cmd_vel_timeout_);
    status.add("Command timed out", command_guard_.timedOut() ? "yes" : "no");
    status.add("Stop pending", command_guard_.stopPending() ? "yes" : "no");
    status.add("Last motor command failed", command_guard_.writeFailed() ? "yes" : "no");

    // 🟣 Infos techniques statiques
    status.add("Motor Model", "EMG30");
    status.add("Rated Voltage", "12V");
    status.add("Rated Torque", "1.5 kg.cm");
    status.add("Rated Speed", "170 rpm");
    status.add("No-load Speed", "216 rpm");
    status.add("Stall Current", "2.5 A");
    status.add("Reduction Gearbox", "30:1");
    status.add("Encoder CPR", "360 counts/turn");
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << last_estimated_motor_power_ << " W";
    status.add("Estimated Motor Power", oss.str());

    // 🔴 Si un ou deux moteurs sont KO, message global explicite
    if (!left_motor_ok || !right_motor_ok) {
        std::string msg = std::string(!left_motor_ok ? "Left motor error" : "") +
                          std::string((!left_motor_ok && !right_motor_ok) ? " & " : "") +
                          std::string(!right_motor_ok ? "Right motor error" : "");
        status.message = msg;
    }
}

bool BaseController::resetStallService(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response>)
{
    int code = driver_->resetStall();
    if (code < 0) {
        RCLCPP_ERROR(this->get_logger(), "Unable to send stall reset command to the base controller board");
        return false;
    } else {
        RCLCPP_INFO(this->get_logger(), "Stall reset command sent to the base controller board");
        return true;
    }
}

bool BaseController::stopBaseService(const std::shared_ptr<std_srvs::srv::Empty::Request>,
                              std::shared_ptr<std_srvs::srv::Empty::Response>) {
    command_guard_.requestStop();
    // Empty has no success field. A service response alone is not a stop acknowledgement.
    if (dispatchMotorCommand()) {
        RCLCPP_INFO(get_logger(), "Base stop command acknowledged by board");
    } else {
        RCLCPP_ERROR(get_logger(), "Base stop not acknowledged; zero remains pending");
    }
    return true;
}

bool BaseController::setOdometryService(
    const std::shared_ptr<qbo_msgs::srv::SetOdometry::Request> req,
    std::shared_ptr<qbo_msgs::srv::SetOdometry::Response> res)
{
    float x = req->x;
    float y = req->y;
    float theta = req->theta;

    RCLCPP_INFO(this->get_logger(), "Received odometry reset/set request: x=%.2f, y=%.2f, theta=%.2f", x, y, theta);

    int code = driver_->setOdometry(x, y, theta);
    if (code < 0)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to set odometry on the base controller board, code: %d", code);
        res->success = false;
        return false;
    } else {
        RCLCPP_INFO(this->get_logger(), "Set odometry command sent to the base controller board");
    }

    x_ = x;
    y_ = y;
    th_ = theta;

    tf2::Quaternion q;
    q.setRPY(0, 0, theta);

    res->success = true;
    return true;
}
