#include "qbo_arduqbo/controllers/dynamixel_controller.hpp"
#include "qbo_arduqbo/controllers/dynamixel_feedback.hpp"
#include "qbo_arduqbo/controllers/dynamixel_command_guard.hpp"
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
    if (!req->torque_enable) {
        manual_disabled_ = true;
        res->success = writeTorque(false);
    } else if (!startup_ready_ || command_fault_) {
        res->success = false;
    } else if (!readTorque()) {
        command_error_="Torque state read failed before enable";
        res->success = false;
    } else if (isTorqueEnabled()) {
        manual_disabled_=false;
        last_activity_ = std::chrono::steady_clock::now();
        res->success = true;
    } else {
        // Explicit enable holds the current measured position, not an old goal.
        int32_t present = 0;
        if (!refreshMode() || !dxl_wb_->itemRead(id_, "Present_Position", &present) ||
            !qboDxl::positionValid(present) || !std::isfinite(rad_per_tick_) || rad_per_tick_ <= 0) {
            command_error_ = "Cannot read position before torque enable";
            res->success = false;
        } else {
            const double angle = (present - neutral_) * static_cast<double>(rad_per_tick_) * (invert_ ? -1 : 1);
            // Never unexpectedly move a manually positioned head to the nearest limit.
            qboDxl::CommandPlan plan;
            const qboDxl::JointLimits limits{min_angle_,max_angle_,rad_per_tick_,max_speed_,neutral_,cw_limit_,ccw_limit_,invert_};
            const bool was_disabled=manual_disabled_;
            manual_disabled_=false; // explicit request, not a follower auto-wake
            res->success = qboDxl::planCommand(angle,0.8,limits,plan) && plan.goal == present && setAngle(angle,0.8,true);
            if (!res->success) manual_disabled_=was_disabled;
            if (!res->success && command_error_.empty()) command_error_ = "Current position outside allowed limits";
        }
    }

    return true;
}

void DynamixelServo::setParams(const std::string & joint_name)
{
    motor_key_ = joint_name;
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

    auto fail = [&](const char *why) { result.successful=false; result.reason=why; return result; };
    for (const auto &param : parameters) {
        const std::string base = "dynamixel.motors." + motor_key_ + ".";
        const std::string legacy = "dynamixel.motors." + name_ + ".";
        const auto &key=param.get_name();
        std::string field;
        if (key.rfind(base,0)==0) field=key.substr(base.size());
        else if (key.rfind(legacy,0)==0) field=key.substr(legacy.size());
        else continue;
        // A single update prevents partial application across servo callbacks.
        if (parameters.size()!=1) return fail("Change one motor parameter at a time");
        if (!startup_ready_ || command_fault_ || !refreshMode() || !readTorque() || torque_enabled_)
            return fail("Motor must be initialized, healthy and torque disabled");
        float min_angle=min_angle_, max_angle=max_angle_;
        int neutral=neutral_, torque_limit=torque_limit_;
        if (field=="min_angle_degrees" || field=="max_angle_degrees") {
            if (param.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE || !std::isfinite(param.as_double()))
                return fail("Angle must be finite double");
            if (field=="min_angle_degrees") min_angle=radians(param.as_double());
            else max_angle=radians(param.as_double());
        } else if (field=="neutral" || field=="torque_limit") {
            if (param.get_type()!=rclcpp::ParameterType::PARAMETER_INTEGER || param.as_int()<0 || param.as_int()>1023)
                return fail("Register value outside 0..1023");
            if (field=="neutral") neutral=param.as_int();
            else torque_limit=param.as_int();
        } else return fail("This motor parameter requires YAML and restart");
        const qboDxl::JointLimits proposed{min_angle,max_angle,rad_per_tick_,max_speed_,neutral,cw_limit_,ccw_limit_,invert_};
        qboDxl::CommandPlan plan;
        if (min_angle>0 || max_angle<0 || !qboDxl::planCommand(0,0.8,proposed,plan) || plan.goal!=neutral || torque_limit<=0)
            return fail("Invalid motor limits or neutral");
        if (field=="torque_limit") {
            int32_t actual=0;
            if (!dxl_wb_->itemRead(id_,"Torque_Limit",&actual) || actual<=0 || actual>1023)
                return fail("Existing torque limit unavailable or zero");
            if (actual!=torque_limit && (!dxl_wb_->itemWrite(id_,"Torque_Limit",torque_limit) ||
                !dxl_wb_->itemRead(id_,"Torque_Limit",&actual) || actual!=torque_limit)) {
                command_error_="Torque limit update not confirmed"; command_fault_=true;
                return fail("Torque limit write not confirmed");
            }
        }
        min_angle_=min_angle; max_angle_=max_angle; neutral_=neutral; torque_limit_=torque_limit;
    }

    return result;
}


bool DynamixelServo::refreshMode()
{
    int32_t cw=0, ccw=0;
    ax_joint_mode_ = qboDxl::axModel(model_number_) &&
        dxl_wb_->itemRead(id_, "CW_Angle_Limit", &cw) &&
        dxl_wb_->itemRead(id_, "CCW_Angle_Limit", &ccw) && qboDxl::jointMode(cw,ccw);
    if (ax_joint_mode_) { cw_limit_=cw; ccw_limit_=ccw; }
    return ax_joint_mode_;
}

bool DynamixelServo::readTorque()
{
    if (!qboDxl::axModel(model_number_)) { torque_known_=false; return false; }
    int32_t val=0;
    torque_known_ = dxl_wb_->itemRead(id_, "Torque_Enable", &val) && (val==0 || val==1);
    if (torque_known_) torque_enabled_ = val==1;
    return torque_known_;
}

bool DynamixelServo::writeTorque(bool enable)
{
    if (!qboDxl::axModel(model_number_)) return false;
    const bool acknowledged = dxl_wb_->itemWrite(id_, "Torque_Enable", enable ? 1 : 0);
    const bool confirmed = readTorque() && torque_enabled_ == enable;
    if (!acknowledged || !confirmed) {
        command_fault_=true;
        command_error_ = enable ? "Torque enable not confirmed" : "Torque disable not confirmed";
        return false;
    }
    if (enable) last_activity_ = std::chrono::steady_clock::now();
    return true;
}

bool DynamixelServo::idleExpired(double seconds) const
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now()-last_activity_).count() > seconds;
}

bool DynamixelServo::initialize()
{
    auto failStartup=[&](const char *why){command_error_=why; command_fault_=true; return false;};
    if (!refreshMode() || !readTorque()) return failStartup("Startup mode or torque read failed");
    const qboDxl::JointLimits limits{min_angle_,max_angle_,rad_per_tick_,max_speed_,neutral_,cw_limit_,ccw_limit_,invert_};
    qboDxl::CommandPlan neutral;
    if (!qboDxl::planCommand(0.0,0.8,limits,neutral) || neutral.goal != neutral_ ||
        torque_limit_ <= 0 || torque_limit_ > 1023) return failStartup("Invalid startup calibration");
    int32_t actual_limit=0;
    if (!dxl_wb_->itemRead(id_,"Torque_Limit",&actual_limit) || actual_limit<=0 || actual_limit>1023) {
        return failStartup("Startup torque limit unavailable or zero");
    }
    // Apply configured limit once, never repeatedly or to clear a possible alarm shutdown.
    if (actual_limit!=torque_limit_) {
        if (!dxl_wb_->itemWrite(id_,"Torque_Limit",torque_limit_) ||
            !dxl_wb_->itemRead(id_,"Torque_Limit",&actual_limit) || actual_limit!=torque_limit_) {
            return failStartup("Startup torque limit write not confirmed");
        }
    }
    last_activity_=std::chrono::steady_clock::now();
    // Preserve startup centring only when torque was already enabled.
    // Do not automatically wake a physically disabled servo at startup.
    startup_ready_=true;
    if (torque_enabled_ && !setAngle(0.0,0.8,false)) { startup_ready_=false; command_fault_=true; }
    return startup_ready_;
}

bool DynamixelServo::setAngle(double ang, double velocity, bool allow_wake)
{
    auto reject = [&](const char *why) {
        command_error_=why;
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "[%s] %s", joint_name_.c_str(), why);
        return false;
    };
    if (!startup_ready_ || command_fault_ || manual_disabled_) return false;
    if (!ax_joint_mode_) return reject("Joint mode unavailable");
    qboDxl::CommandPlan plan;
    const qboDxl::JointLimits limits{min_angle_,max_angle_,rad_per_tick_,max_speed_,neutral_,cw_limit_,ccw_limit_,invert_};
    if (!qboDxl::planCommand(ang,velocity,limits,plan)) return reject("Invalid joint command or calibration");
    if (!readTorque()) return reject("Torque state read failed");
    if (!torque_enabled_ && !allow_wake) return reject("Torque disabled; explicit enable required");
    int32_t actual_limit=0;
    if (!dxl_wb_->itemRead(id_,"Torque_Limit",&actual_limit) || actual_limit!=torque_limit_ || actual_limit<=0)
        return reject("Torque limit mismatch or unavailable");
    const bool wake=!torque_enabled_;
    const auto result=qboDxl::applyCommand(plan,wake,
        [&](int32_t v){return dxl_wb_->itemWrite(id_,"Moving_Speed",v);},
        [&](int32_t v){return dxl_wb_->itemWrite(id_,"Goal_Position",v);},
        [&](){return writeTorque(true);});
    if (result!=qboDxl::WriteResult::Ok) {
        // Failure may mean an ambiguous partial write. Attempt to disable torque;
        // report whether that was actually confirmed (never assume a stop).
        command_fault_=true; // no automatic re-enable after an ambiguous hardware write
        const bool disabled=writeTorque(false);
        const char *why=result==qboDxl::WriteResult::SpeedFailed?"Speed write failed":
            result==qboDxl::WriteResult::GoalFailed?"Position write failed":"Torque enable failed";
        command_error_=std::string(why)+(disabled?"; torque disabled":"; torque disable NOT confirmed");
        RCLCPP_ERROR(node_->get_logger(), "[%s] %s",joint_name_.c_str(),command_error_.c_str());
        return false;
    }
    last_activity_=std::chrono::steady_clock::now();
    command_error_.clear();
    return true;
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

    if (joint_timer_rate <= 0 || joint_timer_rate > 1000) throw std::runtime_error("Invalid joint publication rate");
    auto period = std::chrono::milliseconds(static_cast<int>(1000.0 / joint_timer_rate));
    joint_state_timer_ = node_->create_wall_timer(period, std::bind(&DynamixelController::publishJointStates, this));

    node_->get_parameter("auto_torque_off", auto_torque_off_);
    node_->get_parameter("auto_torque_off_timeout", timeout_sec_);
    if (!std::isfinite(timeout_sec_) || timeout_sec_ <= 0) throw std::runtime_error("Invalid inactivity timeout");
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

        if (!servo->initialize()) {
            RCLCPP_ERROR(node_->get_logger(), "[%s] Startup rejected: %s", joint_name.c_str(), servo->command_error_.c_str());
        }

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
            if (servo->ax_joint_mode_) { servo->cw_limit_ = cw; servo->ccw_limit_ = ccw; }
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
            stat.add("Torque Enabled (software)", servo->torqueKnown() ? (servo->isTorqueEnabled() ? "True" : "False") : "Unavailable");
            field("CW Angle Limit", cw_ok, cw);
            field("CCW Angle Limit", ccw_ok, ccw);
            stat.add("Operating Mode", servo->ax_joint_mode_ ? "AX joint" :
                (cw_ok && ccw_ok && cw == 0 && ccw == 0 ? "Wheel" : "Unknown or unsupported"));
            stat.add("Register Read Errors", read_ok ? "None" : failed);
            stat.add("Last Command Error", servo->command_error_.empty() ? "None" : servo->command_error_);
            stat.add("Command Fault Latched", servo->commandFault() ? "True" : "False");
            stat.add("Manual Torque Disable", servo->manuallyDisabled() ? "True" : "False");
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
            if (!servo->command_error_.empty()) stat.mergeSummary(D::ERROR, servo->command_error_);
        });

        servos_.push_back(std::move(servo));
    }
}

void DynamixelController::jointCmdCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::set<std::string> known;
    for (const auto &servo : servos_) known.insert(servo->joint_name_);
    if (!qboDxl::validMessage(msg->name,msg->position,msg->velocity,known)) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "Rejected malformed joint command (names, dimensions or values)");
        return;
    }
    bool accepted=false;
    for (size_t i=0;i<msg->name.size();++i) {
        const double velocity=msg->velocity.empty()?1.0:msg->velocity[i];
        // Zero applies no NEW command to this axis, not an emergency stop.
        if (velocity==0.0) continue;
        for (auto &servo:servos_) if (servo->joint_name_==msg->name[i]) {
            accepted |= servo->setAngle(msg->position[i],velocity,auto_torque_off_);
            break;
        }
    }
    // Maintain the existing head-wide inactivity policy while tracking.
    // A valid command on one axis keeps both awake if already enabled.
    if (accepted) for (auto &servo : servos_) servo->markActivity();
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

    if (parameters.size()>1) {
        for (const auto &param:parameters) if (param.get_name().rfind("dynamixel.motors.",0)==0) {
            result.successful=false; result.reason="Change one motor parameter at a time"; return result;
        }
    }
    for (const auto &param:parameters) {
        if (param.get_name()=="auto_torque_off_timeout" &&
            (param.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE || !std::isfinite(param.as_double()) || param.as_double()<=0)) {
            result.successful=false; result.reason="Inactivity timeout must be a positive finite double"; return result;
        }
        if (param.get_name()=="auto_torque_off" && param.get_type()!=rclcpp::ParameterType::PARAMETER_BOOL) {
            result.successful=false; result.reason="auto_torque_off must be boolean"; return result;
        }
    }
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

    for (auto &servo : servos_) {
        if (!qboDxl::axModel(servo->model_number_)) continue;
        const bool idle=auto_torque_off_ && servo->idleExpired(timeout_sec_);
        if (!idle && !servo->manuallyDisabled() && !servo->commandFault()) continue;
        // If a torque read previously failed, attempt a confirmed disable too.
        if (servo->readTorque() && !servo->isTorqueEnabled()) continue;
        if (servo->writeTorque(false)) {
            RCLCPP_INFO(node_->get_logger(), "[%s] Torque disabled (%s).", servo->getName().c_str(),
                idle ? "inactivity" : "manual stop or command fault");
        } else {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                "[%s] Inactivity torque disable failed", servo->getName().c_str());
        }
    }
}



DynamixelController::~DynamixelController() = default;

