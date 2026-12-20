#include "qbo_arduqbo/controllers/dynamixel_controller.hpp"
#include "qbo_arduqbo/controllers/dynamixel_feedback.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

using std::placeholders::_1;
using std::placeholders::_2;
using namespace std::chrono_literals;

DynamixelServo::DynamixelServo(const std::shared_ptr<rclcpp::Node> & node,
                               const std::string & name,
                               DynamixelWorkbench* wb)
    : name_(name), joint_name_(name), node_(node), dxl_wb_(wb)
{
    id_ = 1;
    neutral_ = 512;
    ticks_ = 1024;
    max_angle_ = radians(20.0);
    min_angle_ = radians(-20.0);
    max_speed_ = radians(180.0);
    invert_ = false;
    angle_ = 0.0f;
    range_ = radians(40.0);
    rad_per_tick_ = range_ / ticks_;
    torque_limit_ = 1023;

    servo_torque_enable_srv_ = node_->create_service<qbo_msgs::srv::TorqueEnable>(
        name_ + "/torque_enable",
        std::bind(&DynamixelServo::servoTorqueEnable, this, _1, _2)
    );

    param_callback_handle_ = node_->add_on_set_parameters_callback(
    std::bind(&DynamixelServo::onParameterChange, this, std::placeholders::_1));

}

DynamixelServo::~DynamixelServo() = default;

bool DynamixelServo::servoTorqueEnable(
    const std::shared_ptr<qbo_msgs::srv::TorqueEnable::Request> req,
    std::shared_ptr<qbo_msgs::srv::TorqueEnable::Response> res)
{
    if (req->torque_enable)
        res->success = dxl_wb_->torqueOn(id_);
    else
        res->success = dxl_wb_->itemWrite(id_, "Torque_Enable", 0);

    return true;
}

void DynamixelServo::setParams(const std::string & joint_name)
{
    std::string base = "dynamixel.motors." + joint_name + ".";

    // ID du moteur
    node_->get_parameter(base + "id", id_);

    // Inversion logique
    node_->get_parameter(base + "invert", invert_);

    // Position neutre (tick central)
    node_->get_parameter(base + "neutral", neutral_);

    // Résolution
    node_->get_parameter(base + "ticks", ticks_);

    // Angle max (en degrés -> rad)
    double max_deg = 30.0;
    node_->get_parameter(base + "max_angle_degrees", max_deg);
    max_angle_ = radians(max_deg);

    // Angle min (en degrés -> rad)
    double min_deg = -30.0;
    node_->get_parameter(base + "min_angle_degrees", min_deg);
    min_angle_ = radians(min_deg);

    // Amplitude totale (en degrés -> rad)
    double range_deg = 60.0;
    node_->get_parameter(base + "range", range_deg);
    range_ = radians(range_deg);

    // Vitesse maximale autorisée (en rad/s)
    double speed_val = radians(180.0);  // par défaut : 2 tours/s
    node_->get_parameter(base + "max_speed", speed_val);
    max_speed_ = speed_val;

    // Limite de couple
    int torque_limit = 1023;
    node_->get_parameter(base + "torque_limit", torque_limit);
    torque_limit_ = torque_limit;

    // Calcul du ratio radian <-> tick
    rad_per_tick_ = range_ / static_cast<double>(ticks_);

    // Summary log
    RCLCPP_INFO(node_->get_logger(),
        "[%s] Parameters loaded: id=%d, invert=%s, neutral=%d, min=%.2f rad, max=%.2f rad, ticks=%d, range=%.2f rad, torque_limit=%d, max_speed=%.2f rad/s",
        joint_name.c_str(), id_, invert_ ? "true" : "false", neutral_,
        min_angle_, max_angle_, ticks_, range_, torque_limit_, max_speed_);
}


rcl_interfaces::msg::SetParametersResult DynamixelServo::onParameterChange(
    const std::vector<rclcpp::Parameter> & parameters)
{
    auto result = rcl_interfaces::msg::SetParametersResult();
    result.successful = true;

    for (const auto &param : parameters)
    {
        const auto &key = param.get_name();
        const std::string base = "dynamixel.motors." + name_ + ".";

        if (key == base + "max_angle_degrees") {
            max_angle_ = radians(param.as_double());
        }
        else if (key == base + "min_angle_degrees") {
            min_angle_ = radians(param.as_double());
        }
        else if (key == base + "neutral") {
            neutral_ = param.as_int();
        }
        else if (key == base + "torque_limit") {
            torque_limit_ = param.as_int();
            dxl_wb_->writeRegister(id_, "Torque_Limit", torque_limit_);
        }
        else {
            continue;
        }
        rad_per_tick_ = range_ / ticks_;

        // Dynamic value rendering (by type)
        std::ostringstream value_stream;
        switch (param.get_type()) {
            case rclcpp::ParameterType::PARAMETER_INTEGER:
                value_stream << param.as_int();
                break;
            case rclcpp::ParameterType::PARAMETER_DOUBLE:
                value_stream << param.as_double();
                break;
            default:
                value_stream << "<unsupported type>";
                break;
        }
        RCLCPP_INFO(node_->get_logger(), "[%s] 🔄 Parameter updated: %s = %s", name_.c_str(), key.c_str(), value_stream.str().c_str());
    }

    return result;
}


void DynamixelServo::setAngle(float ang, float velocity)
{
    RCLCPP_INFO(node_->get_logger(), "[%s] 🧪 setAngle() called with ang=%.2f, vel=%.2f, max_speed=%.2f",
            joint_name_.c_str(), ang, velocity, max_speed_);

    // 🔺 Limitation des angles
    if (ang > max_angle_) {
        RCLCPP_WARN(node_->get_logger(),
            "[%s] 🔺 Angle %.2f rad exceeds max (%.2f rad). Clamped.",
            joint_name_.c_str(), ang, max_angle_);
        ang = max_angle_;
    }
    if (ang < min_angle_) {
        RCLCPP_WARN(node_->get_logger(),
            "[%s] 🔻 Angle %.2f rad is below min (%.2f rad). Clamped.",
            joint_name_.c_str(), ang, min_angle_);
        ang = min_angle_;
    }

    // 🛑 Limitation de la vitesse
    if (velocity > max_speed_) {
        RCLCPP_WARN(node_->get_logger(),
            "[%s] ⚠️ Speed %.2f rad/s exceeds max (%.2f rad/s). Clamped.",
            joint_name_.c_str(), velocity, max_speed_);
        velocity = max_speed_;
    }

    // ↩️ Inversion si nécessaire
    if (invert_) ang = -ang;

    // 🎯 Conversion angle → ticks
    int goal_ticks = static_cast<int>(std::round(ang / rad_per_tick_)) + neutral_;

    // ⚙️ Conversion vitesse → registre Dynamixel (AX-12/18 logic)
    const float MAX_AX_SPEED_RAD = 12.0f;  // 114 RPM ≈ 12 rad/s

    float speed_ratio = std::clamp(velocity / MAX_AX_SPEED_RAD, 0.0f, 1.0f);
    int speed_val = static_cast<int>(std::round(speed_ratio * 1023));
    if (speed_val == 0) speed_val = 1;

    // ✅ Écriture sur les registres
    dxl_wb_->writeRegister(id_, "Torque_Limit", torque_limit_);
    dxl_wb_->itemWrite(id_, "Goal_Position", goal_ticks);
    dxl_wb_->itemWrite(id_, "Moving_Speed", speed_val);

    // 📊 Visible execution log (INFO level by design)
    // RCLCPP_INFO(node_->get_logger(),
    //     "[%s] 🎯 Pos=%.2f rad (%d ticks), Vit=%.2f rad/s (cmd=%d)",
    //     joint_name_.c_str(), ang, goal_ticks, velocity, speed_val);
}

//
// DynamixelController
//

DynamixelController::DynamixelController(const std::shared_ptr<rclcpp::Node> & node)
    : node_(node)
{
    usb_port_ = node_->get_parameter("dynamixel.usb_port").as_string();
    baud_rate_ = node_->get_parameter("dynamixel.baud_rate").as_int();
    protocol_version_ = node_->get_parameter("dynamixel.protocol_version").as_double();

    // Initialisation Workbench
    if (!dxl_wb_.init(usb_port_.c_str(), baud_rate_)) {
        throw std::runtime_error("DynamixelWorkbench init failed");
    }
    dxl_wb_.setPacketHandler(1.0);

    joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    joint_cmd_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "/cmd_joints", 10, std::bind(&DynamixelController::jointCmdCallback, this, _1));

    int joint_timer_rate = 30;
    node_->get_parameter("dynamixel_joint_rate_hz", joint_timer_rate);

    auto period = std::chrono::milliseconds(static_cast<int>(1000.0 / joint_timer_rate));
    joint_state_timer_ = node_->create_wall_timer(period, std::bind(&DynamixelController::publishJointStates, this));

    node_->get_parameter("auto_torque_off", auto_torque_off_);
    node_->get_parameter("auto_torque_off_timeout", timeout_sec_);
    last_cmd_time_ = steady_clock_.now();
    inactivity_timer_ = node_->create_wall_timer(std::chrono::milliseconds(500), std::bind(&DynamixelController::checkInactivity, this));

    // Callback pour paramètres dynamiques
    controller_param_callback_handle_ = node_->add_on_set_parameters_callback(
        std::bind(&DynamixelController::onParameterChange, this, std::placeholders::_1));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

    std::vector<std::string> keys;
    node_->get_parameter("dynamixel.motor_keys", keys);

    std::map<std::string, std::string> motor_to_joint;

    for (const auto &key : keys) {
        std::string joint_name = key;
        node_->get_parameter("dynamixel.motors." + key + ".name", joint_name);
        motor_to_joint[key] = joint_name;
    }

    diagnostics_ = std::make_shared<diagnostic_updater::Updater>(node_);
    diagnostics_->setHardwareID("qbo_dynamixel");

    // Paramètres communs de diagnostic
    double temp_warn = 65.0, volt_min = 9.0, volt_max = 12.0;
    int error_thresh = 20;

    node_->get_parameter("diagnostic_temp_warn", temp_warn);
    node_->get_parameter("diagnostic_voltage_min", volt_min);
    node_->get_parameter("diagnostic_voltage_max", volt_max);
    node_->get_parameter("diagnostic_position_error", error_thresh);

    // Boucle unique
    for (const auto &[motor_key, joint_name] : motor_to_joint) {
        RCLCPP_INFO(node_->get_logger(), "⏺ Loading servo: %s", joint_name.c_str());
        auto servo = std::make_unique<DynamixelServo>(node_, joint_name, &dxl_wb_);
        servo->setParams(motor_key);

        if (dxl_wb_.ping(servo->id_, &servo->model_number_)) {
            RCLCPP_INFO(node_->get_logger(), "✔️ ID %d detected (model %d)", servo->id_, servo->model_number_);
        } else {
            RCLCPP_ERROR(node_->get_logger(), "❌ Ping failed for ID %d", servo->id_);
        }

        servo->setAngle(0.0f, 0.8f);

        diagnostics_->add(servo->joint_name_, [this, servo = servo.get(), temp_warn, volt_min, volt_max, error_thresh]
                        (diagnostic_updater::DiagnosticStatusWrapper & stat) {
            // All reads use independent values; an unsuccessful read never supplies a value.
            std::string failed;
            auto read = [&](const char *name, int32_t &value, int32_t max_value) {
                if (dxl_wb_.itemRead(servo->id_, name, &value) &&
                    value >= 0 && value <= max_value) return true;
                if (!failed.empty()) failed += ", ";
                failed += name;
                return false;
            };
            auto field = [&](const char *key, bool ok, int32_t value) {
                stat.add(key, ok ? std::to_string(value) : "Unavailable");
            };
            int32_t goal=0, position=0, raw_load=0, temp=0, voltage=0, moving=0;
            int32_t torque=0, limit=0, cw=0, ccw=0;
            const bool goal_ok = read("Goal_Position", goal, 1023);
            const bool position_ok = read("Present_Position", position, 1023);
            const bool load_ok = read("Present_Load", raw_load, 2047);
            const bool temp_ok = read("Present_Temperature", temp, 255);
            const bool volt_ok = read("Present_Voltage", voltage, 255);
            const bool moving_ok = read("Moving", moving, 1);
            const bool torque_ok = read("Torque_Enable", torque, 1);
            const bool limit_ok = read("Torque_Limit", limit, 1023);
            const bool cw_ok = read("CW_Angle_Limit", cw, 1023);
            const bool ccw_ok = read("CCW_Angle_Limit", ccw, 1023);
            servo->ax_joint_mode_ = cw_ok && ccw_ok && qboDxl::axModel(servo->model_number_) &&
                                   qboDxl::jointMode(cw, ccw);
            const bool read_ok = failed.empty();
            const int error = goal_ok && position_ok ? goal - position : 0;
            const double volt = voltage / 10.0;

            stat.add("ID", servo->id_);
            field("Temperature", temp_ok, temp);
            if (volt_ok) stat.addf("Voltage", "%.1f", volt);
            else stat.add("Voltage", "Unavailable");
            field("Position Error", goal_ok && position_ok, error);
            stat.add("Moving", moving_ok ? (moving ? "True" : "False") : "Unavailable");
            field("Torque Limit (Torque_Limit)", limit_ok, limit);
            stat.add("Torque Limit Configured", servo->torque_limit_);
            stat.add("Torque Enabled", torque_ok ? (torque ? "True" : "False") : "Unavailable");
            stat.add("Torque Enabled (software)", servo->isTorqueEnabled() ? "True" : "False");
            field("CW Angle Limit", cw_ok, cw);
            field("CCW Angle Limit", ccw_ok, ccw);
            stat.add("Operating Mode", servo->ax_joint_mode_ ? "AX joint" :
                (cw_ok && ccw_ok && cw == 0 && ccw == 0 ? "Wheel" : "Unknown or unsupported"));
            stat.add("Register Read Errors", read_ok ? "None" : failed);
            stat.add("Position Feedback", servo->position_feedback_ok_ ? "Valid" : "Unavailable");
            stat.add("Speed Feedback", servo->speed_feedback_ok_ ? "Valid" : "Unavailable");
            field("Raw Load", load_ok, raw_load);
            if (load_ok && servo->ax_joint_mode_) {
                stat.addf("Load (%)", "%.1f", qboDxl::loadPercent(raw_load));
                stat.add("Load Direction", (raw_load & 1023) == 0 ? "None" :
                    ((raw_load & 1024) ? "CW" : "CCW"));
            } else {
                stat.add("Load (%)", "Unavailable");
                stat.add("Load Direction", "Unavailable");
            }
            // The AX has no current measurement. Do not present an arbitrary
            // load-to-current approximation as a reliable electrical diagnostic.
            stat.add("Estimated Power", "Unavailable");
            stat.add("Power Measurement", "Not available on AX");

            // Model-specific info
            std::string model_name = "Unknown", stall_torque = "-", rpm = "-", gear = "-";

            switch (servo->model_number_) {
                case 18:
                    model_name = "AX-18A";
                    stall_torque = "1.8 N·m";
                    rpm = "97 RPM";
                    gear = "254:1";
                    break;
                case 12:
                    model_name = "AX-12A";
                    stall_torque = "1.5 N·m";
                    rpm = "59 RPM";
                    gear = "254:1";
                    break;
                default:
                    model_name = "Unknown model";
                    break;
            }

            stat.add("_Model", model_name);
            stat.add("_Stall Torque", stall_torque);
            stat.add("_No-load Speed", rpm);
            stat.add("_Gear Ratio", gear);

            // Communication and electrical alerts must not be hidden by idle.
            using H = qboDxl::Health;
            using D = diagnostic_msgs::msg::DiagnosticStatus;
            switch (qboDxl::evaluate(read_ok, servo->ax_joint_mode_,
                    servo->position_feedback_ok_ && servo->speed_feedback_ok_, temp, volt,
                    temp_warn, volt_min, volt_max, torque != 0, servo->isTorqueEnabled(),
                    limit, servo->torque_limit_, error, error_thresh)) {
                case H::RegisterFailure: stat.summary(D::ERROR, "Register read failed"); break;
                case H::UnsupportedMode: stat.summary(D::ERROR, "Unsupported or unknown joint mode"); break;
                case H::Temperature: stat.summary(D::WARN, "High temperature"); break;
                case H::Voltage: stat.summary(D::WARN, "Voltage out of range"); break;
                case H::Feedback: stat.summary(D::WARN, "Joint feedback unavailable"); break;
                case H::TorqueMismatch: stat.summary(D::WARN, "Torque state mismatch"); break;
                case H::LimitMismatch: stat.summary(D::WARN, "Torque limit mismatch"); break;
                case H::PositionError: stat.summary(D::WARN, "High position error"); break;
                case H::Idle: stat.summary(D::OK, "Torque disabled (idle)"); break;
                case H::Ok: stat.summary(D::OK, "OK"); break;
            }
        });

        servos_.push_back(std::move(servo));
    }
}

void DynamixelController::jointCmdCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // RCLCPP_INFO(node_->get_logger(), "JointState reçu à t=%.3f", node_->now().seconds());

    last_cmd_time_ = steady_clock_.now();  // mise à jour du timer de veille

    if (msg->name.size() != msg->position.size()) {
        RCLCPP_WARN(node_->get_logger(), "Name and position arrays do not have the same size!");
        return;
    }

    bool velocityIncluded = (msg->velocity.size() == msg->position.size());
    if (!velocityIncluded) {
        RCLCPP_WARN(node_->get_logger(), "Velocity is missing or incomplete, default value 1.0 is used.");
    }

    // RCLCPP_INFO(node_->get_logger(), "Commande exécutée à t=%.3f", node_->now().seconds());

    for (size_t i = 0; i < msg->name.size(); i++) {
        const std::string & name = msg->name[i];
        float pos = msg->position[i];
        float vel = velocityIncluded ? msg->velocity[i] : 1.0f;

        for (auto &servo : servos_) {
            if (servo->joint_name_ == name) {

                // ✅ Réactivation du torque si désactivé
                if (!servo->isTorqueEnabled() && auto_torque_off_) {
                    auto req = std::make_shared<qbo_msgs::srv::TorqueEnable::Request>();
                    auto res = std::make_shared<qbo_msgs::srv::TorqueEnable::Response>();
                    req->torque_enable = true;

                    if (servo->servoTorqueEnable(req, res) && res->success) {
                        servo->setTorqueEnabled(true);
                        RCLCPP_INFO(node_->get_logger(),
                            "[%s] ⚡️ Torque re-enabled after command.",
                            servo->getName().c_str());
                    }
                }

                servo->setAngle(pos, vel);
                break;
            }
        }
    }
}


void DynamixelController::publishJointStates()
{
    auto now = node_->now();
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now;
    msg.header.frame_id = "head";

    bool all_positions_ok = true;
    bool all_speeds_ok = true;
    std::vector<geometry_msgs::msg::TransformStamped> transforms;

    for (const auto &servo : servos_) {
        int32_t ticks = 0, speed = 0;
        // The slow diagnostic cycle checks the AX model and angle-limit mode.
        const bool position_ok = servo->ax_joint_mode_ &&
            dxl_wb_.itemRead(servo->id_, "Present_Position", &ticks) &&
            qboDxl::positionValid(ticks);
        const bool speed_ok = servo->ax_joint_mode_ &&
            dxl_wb_.itemRead(servo->id_, "Present_Speed", &speed) &&
            qboDxl::directedValid(speed);
        servo->position_feedback_ok_ = position_ok;
        servo->speed_feedback_ok_ = speed_ok;
        all_positions_ok &= position_ok;
        all_speeds_ok &= speed_ok;

        if (!position_ok) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                "Position unavailable for ID %d; joint_states and TF sample withheld", servo->id_);
            continue;
        }
        float angle = (ticks - servo->neutral_) * servo->rad_per_tick_;
        if (servo->invert_) angle = -angle;
        if (!std::isfinite(angle)) {
            servo->position_feedback_ok_ = false;
            all_positions_ok = false;
            continue;
        }
        msg.name.push_back(servo->joint_name_);
        msg.position.push_back(angle);
        servo->angle_ = angle;
        if (speed_ok) msg.velocity.push_back(qboDxl::speedRadPerSec(speed, servo->invert_));
        // The AX load is not an effort measurement in N.m; effort stays empty.

        // ✅ TF dynamique
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = now;

        tf2::Quaternion q;
        if (servo->joint_name_ == "head_pan_joint") {
            tf_msg.header.frame_id = "base_link";
            tf_msg.child_frame_id = "base_pan_link";
            tf_msg.transform.translation.x = 0.045;
            tf_msg.transform.translation.y = 0.0;
            tf_msg.transform.translation.z = 0.35;
            q.setRPY(0.0, 0.0, angle);  // rotation autour de Z
        } else if (servo->joint_name_ == "head_tilt_joint") {
            tf_msg.header.frame_id = "base_pan_link";
            tf_msg.child_frame_id = "head_tilt_link";
            tf_msg.transform.translation.x = 0.0;
            tf_msg.transform.translation.y = 0.0;
            tf_msg.transform.translation.z = 0.0;
            q.setRPY(0.0, angle, 0.0);  // rotation autour de Y
        } else {
            continue;
        }

        tf_msg.transform.rotation = tf2::toMsg(q);
        transforms.push_back(tf_msg);
    }

    // Do not publish an incomplete joint-state vector or a fresh TF built from
    // stale positions. An unavailable velocity is expressed by an empty array.
    if (!all_positions_ok || msg.name.empty()) return;
    if (!all_speeds_ok) msg.velocity.clear();
    for (const auto &tf_msg : transforms) tf_broadcaster_->sendTransform(tf_msg);
    joint_state_pub_->publish(msg);
}

rcl_interfaces::msg::SetParametersResult DynamixelController::onParameterChange(
    const std::vector<rclcpp::Parameter> & parameters)
{
    auto result = rcl_interfaces::msg::SetParametersResult();
    result.successful = true;

    for (const auto &param : parameters)
    {
        const auto &key = param.get_name();

        if (key == "auto_torque_off") {
            auto_torque_off_ = param.as_bool();
            RCLCPP_INFO(node_->get_logger(),
                "🔄 Parameter updated: auto_torque_off = %s",
                auto_torque_off_ ? "true" : "false");
        }
        else if (key == "auto_torque_off_timeout") {
            timeout_sec_ = param.as_double();
            RCLCPP_INFO(node_->get_logger(),
                "🔄 Parameter updated: auto_torque_off_timeout = %.2f seconds",
                timeout_sec_);
        }
    }

    return result;
}

void DynamixelController::checkInactivity()
{

    if (!auto_torque_off_) {
        return;  // désactivé par paramètre
    }

    auto now = steady_clock_.now();

    if ((now - last_cmd_time_).seconds() > timeout_sec_) {
        for (auto &servo : servos_) {
            if (!servo->isTorqueEnabled()) {
                continue;  // déjà désactivé
            }

            auto req = std::make_shared<qbo_msgs::srv::TorqueEnable::Request>();
            auto res = std::make_shared<qbo_msgs::srv::TorqueEnable::Response>();
            req->torque_enable = false;

            bool result = servo->servoTorqueEnable(req, res);

            if (result && res->success) {
                RCLCPP_WARN(node_->get_logger(),
                    "[%s] ⏸️ Torque disabled after inactivity.",
                    servo->getName().c_str());
                servo->setTorqueEnabled(false);  // ajoute une fonction pour suivre l'état
            }
        }
    }
}



DynamixelController::~DynamixelController() = default;

