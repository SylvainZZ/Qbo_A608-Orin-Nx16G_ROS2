#ifndef QBO_VISION_FACE_FOLLOWER_HPP_
#define QBO_VISION_FACE_FOLLOWER_HPP_

#include <chrono>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <qbo_msgs/msg/face_observation.hpp>
#include <qbo_msgs/msg/follower_status.hpp>
#include <qbo_msgs/srv/set_follower_status.hpp>
#include "face_follower_contract.hpp"
#include "face_head_motion.hpp"

class FaceFollower : public rclcpp::Node
{
public:
    explicit FaceFollower(const rclcpp::NodeOptions & options);
    void stopForShutdown();

private:
    void declareParameters();
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
    void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void facePositionCallback(const qbo_msgs::msg::FaceObservation::SharedPtr msg);
    void setFollowerStatusCallback(
        const std::shared_ptr<qbo_msgs::srv::SetFollowerStatus::Request> request,
        std::shared_ptr<qbo_msgs::srv::SetFollowerStatus::Response> response);
    void watchdog();
    void resetPid();
    void clearFace();
    void invalidate(const char* reason);
    void stopHead();
    double holdPosition(bool pan,double measured);
    void stopBase();
    void sendHead(double pan, double tilt, double pan_speed, double tilt_speed);
    void sendBase(double angular);
    void follow(const qbo_vision::FollowerObservation& observation,int64_t stamp,int64_t steady);
    void applyHeadMotion(const qbo_vision::HeadMotionStep& step);
    void scan();
    void publishStatus();
    void publishDiagnostics();
    bool jointsReady();
    bool faceReady();
    static double pid(double x,double ix,double dx,double kp,double ki,double kd,double dead_zone);

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
    rclcpp::Subscription<qbo_msgs::msg::FaceObservation>::SharedPtr face_pos_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr base_control_pub_;
    rclcpp::Publisher<qbo_msgs::msg::FollowerStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
    rclcpp::Service<qbo_msgs::srv::SetFollowerStatus>::SharedPtr control_service_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_, diagnostic_timer_;

    std::unique_ptr<qbo_vision::FollowerLease> face_lease_, joint_lease_;
    qbo_vision::FollowerCalibration calibration_;
    qbo_vision::HeadFeedback head_;
    qbo_vision::FollowerTarget target_;
    bool head_enabled_=true, base_enabled_=false, scan_enabled_=false;
    bool pan_owned_=false, tilt_owned_=false, base_owned_=false;
    bool have_yaw_=false;
    double yaw_prev_=0,integral_yaw_=0;
    std::unique_ptr<qbo_vision::HeadMotion> head_motion_;
    qbo_vision::HeadMotionStep last_motion_;
    double command_rate_=15.0;
    bool fluidity_=false;
    uint64_t motion_rebases_=0,motion_stabilized_=0,motion_derivative_limited_=0;
    uint64_t motion_ticks_=0,motion_throttled_=0,motion_gaps_=0,motion_axis_holds_=0;
    double kp_u_,ki_u_,kd_u_,kp_v_,ki_v_,kd_v_,kp_yaw_,ki_yaw_,kd_yaw_;
    double search_min_pan_,search_max_pan_,search_pan_vel_;
    double search_min_tilt_,search_max_tilt_,search_tilt_vel_,scan_interval_;
    double hold_speed_, max_head_speed_;
    uint64_t clamped_holds_=0;
    double max_hold_adjustment_=0;
    int64_t last_scan_ns_=0;
    double last_pan_=0,last_tilt_=0;
    std::mt19937 rng_{std::random_device{}()};
    std::string base_topic_,camera_topic_,reason_="waiting_for_inputs";
    uint8_t state_=0;
    double face_distance_=0,face_x_=0,face_y_=0,face_z_=0,face_u_=0,face_v_=0;
    uint32_t faces_=0;

    uint64_t accepted_=0,rejected_=0,control_events_=0,joint_rejected_=0,
        face_timeouts_=0,joint_timeouts_=0,target_changes_=0,head_commands_=0,
        base_commands_=0,head_holds_=0,holds_unavailable_=0,base_stops_=0;
};

#endif
