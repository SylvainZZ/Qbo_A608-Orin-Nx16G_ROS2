#include "face_follower.hpp"

#include <algorithm>
#include <csignal>
#include <functional>
#include <stdexcept>
#include <thread>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace
{
int64_t steadyNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
template<class Stamp>
int64_t sourceNs(const Stamp& stamp)
{
    return qbo_vision::valid_stamp(stamp.sec,stamp.nanosec) ?
        int64_t(stamp.sec)*1000000000LL+stamp.nanosec : 0;
}
rcl_interfaces::msg::ParameterDescriptor startupOnly()
{
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only=true;
    d.description="Startup configuration; runtime capabilities via set_follower_status";
    return d;
}
double finiteParam(rclcpp::Node& node, const char* name, double value,
                   double low, double high)
{
    const double result=node.declare_parameter<double>(name,value,startupOnly());
    if(!std::isfinite(result) || result<low || result>high)
        throw std::invalid_argument(std::string("Invalid follower parameter: ")+name);
    return result;
}
volatile std::sig_atomic_t stop_requested=0;
void requestStop(int) { stop_requested=1; }
}

FaceFollower::FaceFollower(const rclcpp::NodeOptions & options)
: Node("qbo_face_following",options)
{
    declareParameters();
    joint_pub_=create_publisher<sensor_msgs::msg::JointState>("/cmd_joints",1);
    base_control_pub_=create_publisher<geometry_msgs::msg::Twist>(base_topic_,1);
    status_pub_=create_publisher<qbo_msgs::msg::FollowerStatus>("/qbo_face_following/status",10);
    diag_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",10);
    auto qos=rclcpp::SensorDataQoS().keep_last(1);
    camera_info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_topic_,qos,std::bind(&FaceFollower::cameraInfoCallback,this,std::placeholders::_1));
    joint_states_sub_=create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states",qos,std::bind(&FaceFollower::jointStateCallback,this,std::placeholders::_1));
    // Tracker observations are reliable, keep-last 1, including invalidation events.
    face_pos_sub_=create_subscription<qbo_msgs::msg::FaceObservation>(
        "/qbo_face_tracking/face_observation",rclcpp::QoS(1).reliable(),
        std::bind(&FaceFollower::facePositionCallback,this,std::placeholders::_1));
    control_service_=create_service<qbo_msgs::srv::SetFollowerStatus>(
        "/qbo_face_following/set_follower_status",
        std::bind(&FaceFollower::setFollowerStatusCallback,this,std::placeholders::_1,std::placeholders::_2));
    watchdog_timer_=create_wall_timer(std::chrono::milliseconds(50),std::bind(&FaceFollower::watchdog,this));
    diagnostic_timer_=create_wall_timer(std::chrono::seconds(1),std::bind(&FaceFollower::publishDiagnostics,this));
    last_scan_ns_=steadyNs();
    RCLCPP_INFO(get_logger(),"Follower ready; waiting for calibrated observations and complete head feedback");
}

void FaceFollower::declareParameters()
{
    head_enabled_=declare_parameter<bool>("head_movement_enabled",true,startupOnly());
    base_enabled_=declare_parameter<bool>("base_rotation_enabled",false,startupOnly());
    scan_enabled_=declare_parameter<bool>("search_enabled",false,startupOnly());
    // Deprecated compatibility parameters: may not override a loss stop.
    declare_parameter<bool>("send_stop",true,startupOnly());
    declare_parameter<double>("auto_disable_timeout",10.0,startupOnly());
    declare_parameter<bool>("invert_linear_vel",false,startupOnly());
    declare_parameter<double>("search_pan_step",0.2,startupOnly());
    declare_parameter<std::vector<double>>("search_tilt_levels",{-0.5,0.0,0.3},startupOnly());
    declare_parameter<double>("search_pause_duration",1.0,startupOnly());
    search_min_pan_=finiteParam(*this,"search_min_pan",-0.3,-1.4,1.4);
    search_max_pan_=finiteParam(*this,"search_max_pan",0.3,-1.4,1.4);
    search_min_tilt_=finiteParam(*this,"search_min_tilt",-0.5,-0.5,0.3);
    search_max_tilt_=finiteParam(*this,"search_max_tilt",0.3,-0.5,0.3);
    search_pan_vel_=finiteParam(*this,"search_pan_vel",0.3,0.001,2.0);
    search_tilt_vel_=finiteParam(*this,"search_tilt_vel",0.3,0.001,2.0);
    scan_interval_=finiteParam(*this,"scan_interval",1.0,0.1,60);
    if(search_min_pan_>search_max_pan_ || search_min_tilt_>search_max_tilt_)
        throw std::invalid_argument("Invalid follower scan bounds");
    kp_u_=finiteParam(*this,"head_pan_kp",1.8,0,10);
    ki_u_=finiteParam(*this,"head_pan_ki",0.0,0,10);
    kd_u_=finiteParam(*this,"head_pan_kd",0.08,0,10);
    kp_v_=finiteParam(*this,"head_tilt_kp",1.8,0,10);
    ki_v_=finiteParam(*this,"head_tilt_ki",0.0,0,10);
    kd_v_=finiteParam(*this,"head_tilt_kd",0.08,0,10);
    kp_yaw_=finiteParam(*this,"base_yaw_kp",0.35,0,10);
    ki_yaw_=finiteParam(*this,"base_yaw_ki",0.01,0,10);
    kd_yaw_=finiteParam(*this,"base_yaw_kd",0.05,0,10);
    hold_speed_=finiteParam(*this,"head_hold_speed",0.2,0.02,2.0);
    max_head_speed_=finiteParam(*this,"head_max_speed",0.8,0.02,2.0);
    qbo_vision::AxisMotionConfig pan,tilt;
    pan.kp=kp_u_; pan.ki=ki_u_; pan.kd=kd_u_;
    pan.enter=finiteParam(*this,"head_deadband_enter_rad",0.045,0.005,0.3);
    pan.exit=finiteParam(*this,"head_deadband_exit_rad",0.025,0.001,0.3);
    pan.min_speed=finiteParam(*this,"head_min_speed",0.04,0.02,0.5);
    pan.max_speed=max_head_speed_;
    pan.acceleration=finiteParam(*this,"head_acceleration",1.2,0.1,10);
    pan.deceleration=finiteParam(*this,"head_deceleration",1.8,0.1,10);
    pan.derivative_tau=finiteParam(*this,"head_derivative_tau_s",0.12,0.01,1);
    pan.integral_limit=finiteParam(*this,"head_integral_limit",0.2,0,1);
    tilt=pan; tilt.kp=kp_v_; tilt.ki=ki_v_; tilt.kd=kd_v_;
    pan.min_position=finiteParam(*this,"head_pan_min_rad",-1.22,-1.22,1.22);
    pan.max_position=finiteParam(*this,"head_pan_max_rad",1.22,-1.22,1.22);
    tilt.min_position=finiteParam(*this,"head_tilt_min_rad",-0.5,-0.5,0.3);
    tilt.max_position=finiteParam(*this,"head_tilt_max_rad",0.3,-0.5,0.3);
    command_rate_=finiteParam(*this,"head_command_rate_hz",15.0,5,30);
    const auto motion_gap=finiteParam(*this,"head_motion_max_gap_s",0.2,0.05,0.25);
    fluidity_=declare_parameter<bool>("head_fluidity_enabled",false,startupOnly());
    pan.fluidity=tilt.fluidity=fluidity_;
    head_motion_=std::make_unique<qbo_vision::HeadMotion>(pan,tilt,command_rate_,motion_gap,fluidity_);
    const auto future=finiteParam(*this,"future_tolerance_s",0.05,0,0.5);
    const auto face_age=finiteParam(*this,"observation_max_age_s",0.35,0.01,2);
    const auto face_timeout=finiteParam(*this,"observation_timeout_s",0.5,0.05,2);
    const auto joint_age=finiteParam(*this,"joint_max_age_s",0.25,0.01,2);
    const auto joint_timeout=finiteParam(*this,"joint_timeout_s",0.25,0.05,2);
    face_lease_=std::make_unique<qbo_vision::FollowerLease>(face_age,future,face_timeout);
    joint_lease_=std::make_unique<qbo_vision::FollowerLease>(joint_age,future,joint_timeout);
    base_topic_=declare_parameter<std::string>("base_cmd_vel_topic","/qbo_arduqbo/base_ctrl/cmd_vel",startupOnly());
    camera_topic_=declare_parameter<std::string>("camera_info_topic","camera_left/camera_info",startupOnly());
}

bool FaceFollower::jointsReady()
{
    return joint_lease_->ready(get_clock()->now().nanoseconds(),steadyNs());
}
bool FaceFollower::faceReady()
{
    return face_lease_->ready(get_clock()->now().nanoseconds(),steadyNs());
}

void FaceFollower::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    qbo_vision::FollowerCalibration c{msg->header.frame_id,msg->width,msg->height,
        msg->p[0],msg->p[5],msg->p[2],msg->p[6]};
    if(!c.valid()) {
        calibration_={};
        invalidate("invalid_calibration");
        return;
    }
    if(!calibration_.same(c)) {
        calibration_=c;
        invalidate("calibration_changed");
    }
}

void FaceFollower::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    qbo_vision::HeadFeedback sample;
    const auto stamp=sourceNs(msg->header.stamp);
    const auto ros=now().nanoseconds(), steady=steadyNs();
    if(!qbo_vision::headFeedback(msg->name,msg->position,sample) ||
       !joint_lease_->acceptable(stamp,ros,steady))
    {
        ++joint_rejected_;
        joint_lease_->invalidate();
        invalidate("invalid_joint_feedback");
        return;
    }
    // A late new feedback sample cannot hide a prior outage before the timer runs.
    if((state_!=0 || target_.active() || pan_owned_ || tilt_owned_ || base_owned_) && !jointsReady()) {
        ++joint_timeouts_;
        joint_lease_->invalidate();
        invalidate("joint_feedback_timeout");
    }
    head_=sample;
    joint_lease_->commit(stamp,steady);
}

void FaceFollower::facePositionCallback(const qbo_msgs::msg::FaceObservation::SharedPtr msg)
{
    const qbo_vision::FollowerObservation o{msg->tracking_state,msg->face_id,msg->track_id,
        msg->image_width,msg->image_height,msg->header.frame_id,msg->x,msg->y,msg->width,
        msg->height,msg->center_x,msg->center_y,msg->distance};
    if(o.state==0) {
        ++control_events_;
        invalidate("tracker_invalidated");
        return;
    }
    const auto stamp=sourceNs(msg->header.stamp);
    const auto ros=now().nanoseconds(), steady=steadyNs();
    if(!qbo_vision::validObservation(o,calibration_) ||
       !face_lease_->acceptable(stamp,ros,steady))
    {
        ++rejected_;
        invalidate("invalid_observation");
        return;
    }
    if((state_!=0 || target_.active() || pan_owned_ || tilt_owned_ || base_owned_) && !faceReady()) {
        ++face_timeouts_;
        invalidate("observation_timeout");
    }
    if(!jointsReady()) {
        ++rejected_;
        invalidate("joint_feedback_unavailable");
        return;
    }
    face_lease_->commit(stamp,steady);
    ++accepted_;
    if(o.state!=3) {
        if(target_.active() || o.state==2) stopHead();
        if(target_.active()) last_scan_ns_=steady;
        stopBase();
        target_.clear();
        resetPid();
        clearFace();
        state_=1;
        reason_=o.state==1 ? "search" : "candidate";
        if(qbo_vision::mayScan(o.state,scan_enabled_) && head_enabled_) scan();
        publishStatus();
        return;
    }
    if(!target_.accept(o.face,o.track)) {
        ++target_changes_;
        stopHead();
        stopBase();
        resetPid();
        clearFace();
        state_=0;
        reason_="target_changed_wait_next_sample";
        publishStatus();
        return;
    }
    if(state_!=2) {
        // A SEARCH scan command must not remain active behind a centered face.
        stopHead();
        resetPid();
    }
    state_=2;
    reason_="tracking";
    faces_=msg->faces_detected;
    follow(o,stamp,steady);
    publishStatus();
}

void FaceFollower::resetPid()
{
    yaw_prev_=integral_yaw_=0;
    have_yaw_=false;
    head_motion_->reset();
    last_motion_={};
}
void FaceFollower::clearFace()
{
    face_distance_=face_x_=face_y_=face_z_=face_u_=face_v_=0;
    faces_=0;
}
void FaceFollower::invalidate(const char* reason)
{
    face_lease_->invalidate();
    stopHead();
    stopBase();
    target_.clear();
    resetPid();
    clearFace();
    state_=0;
    reason_=reason;
    last_scan_ns_=steadyNs();
    publishStatus();
}

void FaceFollower::watchdog()
{
    if(state_!=0 || target_.active() || pan_owned_ || tilt_owned_ || base_owned_) {
        if(!jointsReady()) {
            ++joint_timeouts_;
            joint_lease_->invalidate();
            invalidate("joint_feedback_timeout");
        } else if(!faceReady()) {
            ++face_timeouts_;
            invalidate("observation_timeout");
        }
    }
    publishStatus();
}

double FaceFollower::holdPosition(bool pan,double measured)
{
    const double goal=pan?head_motion_->panPosition(measured):head_motion_->tiltPosition(measured);
    const double adjustment=std::abs(goal-measured);
    if(adjustment>0) {
        ++clamped_holds_;
        max_hold_adjustment_=std::max(max_hold_adjustment_,adjustment);
        // Nearest permitted goal, never a neutral/home command. When outside
        // the window it is a bounded recovery request, not a physical stop.
        if(adjustment>qbo_vision::head_feedback_limit_tolerance_rad)
            RCLCPP_WARN(get_logger(),"Owned %s outside head window; hold limited to nearest boundary (%.3f rad)",
                pan?"pan":"tilt",goal);
    }
    return goal;
}
void FaceFollower::stopHead()
{
    if(!pan_owned_ && !tilt_owned_) return;
    if(jointsReady()) {
        sensor_msgs::msg::JointState hold;
        hold.header.stamp=now();
        // Speed zero means NO NEW COMMAND in the Dynamixel driver.
        // Hold the most recent measured position, with a positive bounded speed.
        const auto speed=std::min(hold_speed_,max_head_speed_);
        if(pan_owned_) {
            hold.name.push_back("head_pan_joint");
            hold.position.push_back(holdPosition(true,head_.pan));
            hold.velocity.push_back(speed);
        }
        if(tilt_owned_) {
            hold.name.push_back("head_tilt_joint");
            hold.position.push_back(holdPosition(false,head_.tilt));
            hold.velocity.push_back(speed);
        }
        joint_pub_->publish(hold);
        ++head_holds_;
    } else {
        ++holds_unavailable_;
    }
    pan_owned_=tilt_owned_=false;
}
void FaceFollower::stopBase()
{
    if(!base_owned_) return;
    base_control_pub_->publish(geometry_msgs::msg::Twist{});
    base_owned_=false;
    ++base_stops_;
}

void FaceFollower::sendHead(double pan,double tilt,double pan_speed,double tilt_speed)
{
    if(!head_enabled_ || !faceReady() || !jointsReady()) return;
    if(!std::isfinite(pan) || !std::isfinite(tilt) ||
       !std::isfinite(pan_speed) || !std::isfinite(tilt_speed)) return;
    sensor_msgs::msg::JointState cmd;
    cmd.header.stamp=now();
    if(pan_speed>0 && !head_motion_->panOutsideTolerance(head_.pan)) {
        cmd.name.push_back("head_pan_joint");
        cmd.position.push_back(head_motion_->panPosition(pan));
        cmd.velocity.push_back(std::min(pan_speed,max_head_speed_));
        pan_owned_=true;
    }
    if(tilt_speed>0 && !head_motion_->tiltOutsideTolerance(head_.tilt)) {
        cmd.name.push_back("head_tilt_joint");
        cmd.position.push_back(head_motion_->tiltPosition(tilt));
        cmd.velocity.push_back(std::min(tilt_speed,max_head_speed_));
        tilt_owned_=true;
    }
    if(!cmd.name.empty()) {
        joint_pub_->publish(cmd);
        ++head_commands_;
    }
}

void FaceFollower::sendBase(double angular)
{
    if(!base_enabled_ || !faceReady() || !jointsReady() || !std::isfinite(angular)) return;
    if(angular==0) { stopBase(); return; }
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z=angular;
    base_control_pub_->publish(cmd);
    base_owned_=true;
    ++base_commands_;
}

double FaceFollower::pid(double x,double ix,double dx,double kp,double ki,double kd,double dead_zone)
{
    if(std::abs(x)<dead_zone) return 0;
    return kp*x+ki*ix+kd*dx;
}

void FaceFollower::applyHeadMotion(const qbo_vision::HeadMotionStep& step)
{
    if(!head_enabled_ || !faceReady() || !jointsReady()) {
        invalidate("motion_input_expired");
        return;
    }
    sensor_msgs::msg::JointState cmd;
    cmd.header.stamp=now();
    bool moved=false,held=false;
    const auto axis=[&](const char* name,const qbo_vision::AxisMotionStep& a,double measured,bool& owned,bool pan) {
        if(a.action==qbo_vision::MotionAction::Move) {
            cmd.name.push_back(name);
            cmd.position.push_back(a.position);
            cmd.velocity.push_back(a.speed);
            owned=true; moved=true;
        } else if(a.action==qbo_vision::MotionAction::Hold && owned) {
            // A speed of zero would not release a prior Dynamixel goal.
            cmd.name.push_back(name);
            cmd.position.push_back(holdPosition(pan,measured));
            cmd.velocity.push_back(std::min(hold_speed_,max_head_speed_));
            owned=false; held=true;
            ++motion_axis_holds_;
        }
    };
    axis("head_pan_joint",step.pan,head_.pan,pan_owned_,true);
    axis("head_tilt_joint",step.tilt,head_.tilt,tilt_owned_,false);
    // One JointState for simultaneous move/hold: depth-1 publisher cannot
    // overwrite a separate hold message for the other axis in this tick.
    if(!cmd.name.empty()) {
        joint_pub_->publish(cmd);
        if(moved) ++head_commands_;
        if(held) ++head_holds_;
    }
}

void FaceFollower::follow(const qbo_vision::FollowerObservation& o,int64_t stamp,int64_t steady)
{
    // Preserve the legacy status fields and approximate 3D position for SBE.
    // The head control itself now uses calibrated angular errors.
    face_distance_=o.distance;
    face_u_=o.cx-o.width/2.0;
    face_v_=o.cy-o.height/2.0;
    face_x_=o.distance*std::cos(head_.tilt)*std::cos(head_.pan);
    face_y_=o.distance*std::cos(head_.tilt)*std::sin(head_.pan);
    face_z_=-o.distance*std::sin(head_.tilt);
    if(head_enabled_) {
        const double pan=qbo_vision::opticalError(o.cx,calibration_.cx,calibration_.fx,true);
        const double tilt=qbo_vision::opticalError(o.cy,calibration_.cy,calibration_.fy,false);
        const auto step=head_motion_->update(stamp,steady,pan,tilt,head_.pan,head_.tilt);
        if(step.due) {
            ++motion_ticks_;
            if(step.gap) ++motion_gaps_;
            if(step.timing_rebased) ++motion_rebases_;
            for(const auto* axis: {&step.pan,&step.tilt}) {
                if(axis->goal_stabilized) ++motion_stabilized_;
                if(axis->derivative_limited) ++motion_derivative_limited_;
            }
            last_motion_=step;
            applyHeadMotion(step);
            if(state_!=2) return;
        } else ++motion_throttled_;
    }
    if(base_enabled_) {
        const double dy=have_yaw_?head_.pan-yaw_prev_:0;
        integral_yaw_=std::clamp(integral_yaw_+head_.pan,-10.0,10.0);
        const double speed=pid(head_.pan,integral_yaw_,dy,kp_yaw_,ki_yaw_,kd_yaw_,0.05);
        yaw_prev_=head_.pan; have_yaw_=true;
        sendBase(std::clamp(speed,-0.8,0.8));
    }
}

void FaceFollower::scan()
{
    const auto steady=steadyNs();
    if((steady-last_scan_ns_)/1e9<scan_interval_) return;
    last_scan_ns_=steady;
    std::uniform_real_distribution<double> pan(search_min_pan_,search_max_pan_);
    std::uniform_real_distribution<double> tilt(search_min_tilt_,search_max_tilt_);
    for(int i=0;i<5;++i) {
        const auto p=pan(rng_), t=tilt(rng_);
        if(std::abs(p-last_pan_)>=0.1 && std::abs(t-last_tilt_)>=0.1) {
            last_pan_=p; last_tilt_=t;
            break;
        }
        if(i==4) { last_pan_=p; last_tilt_=t; }
    }
    sendHead(last_pan_,last_tilt_,search_pan_vel_,search_tilt_vel_);
}

void FaceFollower::setFollowerStatusCallback(
    const std::shared_ptr<qbo_msgs::srv::SetFollowerStatus::Request> request,
    std::shared_ptr<qbo_msgs::srv::SetFollowerStatus::Response> response)
{
    if(head_enabled_!=request->enable_head_movement || base_enabled_!=request->enable_base_rotation) {
        // Release only our outstanding commands, never issue zero periodically
        // over another base owner. A new accepted observation is required.
        invalidate("capability_changed_wait_observation");
        head_enabled_=request->enable_head_movement;
        base_enabled_=request->enable_base_rotation;
    }
    response->success=true;
    response->message="Follower capabilities updated; movement requires valid inputs";
    publishStatus();
}

void FaceFollower::publishStatus()
{
    qbo_msgs::msg::FollowerStatus msg;
    msg.header.stamp=now();
    msg.header.frame_id="base_link";
    const bool valid=calibration_.valid() && jointsReady() && faceReady();
    msg.tracking_state=valid?state_:0;
    msg.head_movement_enabled=head_enabled_;
    msg.base_rotation_enabled=base_enabled_;
    // Invalid observations never advertise the old pose.
    if(valid && state_==2) {
        msg.face_distance=face_distance_;
        msg.face_x=face_x_; msg.face_y=face_y_; msg.face_z=face_z_;
        msg.face_u=face_u_; msg.face_v=face_v_;
        msg.faces_detected=static_cast<uint8_t>(std::min(faces_,uint32_t(255)));
    }
    if(jointsReady()) { msg.head_pan=head_.pan; msg.head_tilt=head_.tilt; }
    status_pub_->publish(msg);
}

void FaceFollower::publishDiagnostics()
{
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp=now();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name="face_follower"; s.hardware_id="qbo_vision";
    const bool ready=calibration_.valid() && jointsReady() && faceReady();
    s.level=ready ? diagnostic_msgs::msg::DiagnosticStatus::OK :
        ((head_enabled_ || base_enabled_) ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
         diagnostic_msgs::msg::DiagnosticStatus::OK);
    s.message=ready ? "Inputs valid" : "Movement inhibited or waiting for inputs";
    const bool outside=jointsReady() && (head_motion_->panOutsideTolerance(head_.pan) ||
        head_motion_->tiltOutsideTolerance(head_.tilt));
    if(outside && head_enabled_) {
        s.level=diagnostic_msgs::msg::DiagnosticStatus::WARN;
        s.message="Head feedback outside motion window";
    }
    const auto add=[&](const std::string& key,const std::string& value) {
        diagnostic_msgs::msg::KeyValue kv; kv.key=key; kv.value=value; s.values.push_back(kv);
    };
    add("State",std::to_string(state_));
    add("Reason",reason_);
    add("Calibration valid",calibration_.valid()?"true":"false");
    add("Joint feedback fresh",jointsReady()?"true":"false");
    add("Observation fresh",faceReady()?"true":"false");
    add("Head enabled",head_enabled_?"true":"false");
    add("Base enabled",base_enabled_?"true":"false");
    add("Search enabled",scan_enabled_?"true":"false");
    add("Head owned",pan_owned_||tilt_owned_?"true":"false");
    add("Base owned",base_owned_?"true":"false");
    add("Accepted observations",std::to_string(accepted_));
    add("Rejected observations",std::to_string(rejected_));
    add("Invalidation events",std::to_string(control_events_));
    add("Rejected joint feedback",std::to_string(joint_rejected_));
    add("Observation timeouts",std::to_string(face_timeouts_));
    add("Joint timeouts",std::to_string(joint_timeouts_));
    add("Direct target changes",std::to_string(target_changes_));
    add("Head commands",std::to_string(head_commands_));
    add("Base commands",std::to_string(base_commands_));
    add("Head holds",std::to_string(head_holds_));
    add("Head holds unavailable",std::to_string(holds_unavailable_));
    add("Head holds clamped",std::to_string(clamped_holds_));
    add("Head hold max adjustment rad",std::to_string(max_hold_adjustment_));
    add("Head feedback outside tolerance",jointsReady()?(outside?"true":"false"):"n/a");
    add("Base stops",std::to_string(base_stops_));
    add("Pan Kp",std::to_string(kp_u_));
    add("Tilt Kp",std::to_string(kp_v_));
    add("Base yaw Kp",std::to_string(kp_yaw_));
    // Explicit read-only envelope for the passive physical bench observer.
    for(const char* key: {"head_pan_min_rad","head_pan_max_rad",
                         "head_tilt_min_rad","head_tilt_max_rad","head_max_speed"})
        add(key,std::to_string(get_parameter(key).as_double()));
    add("Head command rate Hz",std::to_string(command_rate_));
    add("Head control ticks",std::to_string(motion_ticks_));
    add("Head rate limited observations",std::to_string(motion_throttled_));
    add("Head control gaps",std::to_string(motion_gaps_));
    add("head_fluidity_enabled",fluidity_?"true":"false");
    add("Head timing rebases",std::to_string(motion_rebases_));
    add("Head stabilized goals",std::to_string(motion_stabilized_));
    add("Head derivative limited",std::to_string(motion_derivative_limited_));
    add("Head ramp dt s",std::to_string(last_motion_.ramp_dt));
    add("Head control axis holds",std::to_string(motion_axis_holds_));
    add("Head source dt s",std::to_string(last_motion_.source_dt));
    add("Head command dt s",std::to_string(last_motion_.command_dt));
    add("Pan error rad",std::to_string(last_motion_.pan.error));
    add("Tilt error rad",std::to_string(last_motion_.tilt.error));
    add("Pan requested speed",std::to_string(last_motion_.pan.speed));
    add("Tilt requested speed",std::to_string(last_motion_.tilt.speed));
    add("Pan control",qbo_vision::motionReason(last_motion_.pan.reason));
    add("Tilt control",qbo_vision::motionReason(last_motion_.tilt.reason));
    array.status.push_back(s);
    diag_pub_->publish(array);
}

void FaceFollower::stopForShutdown()
{
    invalidate("shutdown");
}

int main(int argc,char** argv)
{
    // Signal handler only sets a flag. Never spin, sleep or move hardware
    // inside a signal handler. Stop while ROS publishers are still usable.
    rclcpp::init(argc,argv,rclcpp::InitOptions{},rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT,requestStop);
    std::signal(SIGTERM,requestStop);
    auto node=std::make_shared<FaceFollower>(rclcpp::NodeOptions{});
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while(rclcpp::ok() && !stop_requested)
        executor.spin_once(std::chrono::milliseconds(50));
    if(rclcpp::ok()) {
        node->stopForShutdown();
        // Best effort delivery only; no physical acknowledgement.
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        rclcpp::shutdown();
    }
    return 0;
}
