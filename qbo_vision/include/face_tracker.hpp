#ifndef QBO_FACE_TRACKER_HPP
#define QBO_FACE_TRACKER_HPP

#include <rclcpp/rclcpp.hpp>
#include <map>
#include "face_frame_contract.hpp"
#include "face_track_motion.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <qbo_msgs/msg/face_pos_and_dist.hpp>
#include <qbo_msgs/msg/face_observation.hpp>
#include <qbo_msgs/msg/nose.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>

#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>
#include <opencv2/tracking.hpp>
#include <opencv2/objdetect.hpp>
#include <opencv2/objdetect/face.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/dnn.hpp>

class FaceTracker : public rclcpp::Node
{
public:
    FaceTracker();

private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
    void enableCallback(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response);

    void subscribeToCamera();
    void unsubscribeFromCamera();
    void publishDiagnostics();
    void checkFrameTimeout();
    void invalidateStream(const std::string &reason);
    void publishEmptyObservation(uint8_t state);
    void clearTrackingSession(const char *reason);
    void processFrame(const sensor_msgs::msg::Image::ConstSharedPtr &msg,
                      cv::Mat frame);

    // Detection
    bool detectFaceHaar(const cv::Mat &gray, cv::Rect &face);
    bool detectFaceYuNet(const cv::Mat &frame_bgr, cv::Rect &face, float *detector_score = nullptr, std::vector<float> *landmarks = nullptr);
    bool detectFaceYuNetInRoi(const cv::Mat &frame_bgr, const cv::Rect &roi, cv::Rect &face, float *detector_score = nullptr, std::vector<float> *landmarks = nullptr);

    // Validation / scoring
    bool validateFaceRect(const cv::Rect &face, const cv::Size &image_size, float *score = nullptr, const char **reason = nullptr) const;
    cv::Rect buildLocalRoiFromPrediction(const cv::Size &frame_size, int64_t stamp, int scale = 3) const;

    bool detectMeasurement(const cv::Mat &frame, int64_t stamp, cv::Rect &face,
                           float &score, std::vector<float> &landmarks);
    void recordDetectorMetadata(const cv::Mat &frame, float score,
                                const std::vector<float> &landmarks);

    // Tracking helpers
    void resetTrackingState(const char *reason);
    bool recoverTracking(const cv::Mat &frame, int64_t stamp, cv::Rect &measured);
    float computeDistance(const cv::Rect &face) const;

    // ROS
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Publisher<qbo_msgs::msg::FaceObservation>::SharedPtr face_observation_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr viewer_image_pub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
    rclcpp::TimerBase::SharedPtr diagnostic_timer_;
    rclcpp::TimerBase::SharedPtr frame_timer_;

    bool publish_debug_image_;
    std::string debug_image_topic_;

    // OpenCV detectors / tracker
    cv::CascadeClassifier face_cascade_;
    cv::Ptr<cv::FaceDetectorYN> yunet_;
    cv::Ptr<cv::TrackerKCF> tracker_;

    bool use_yunet_;
    bool use_haar_fallback_;

    std::string yunet_model_path_;
    std::string haar_cascade_path_;
    float yunet_score_threshold_;
    float yunet_nms_threshold_;
    int yunet_top_k_;

    bool tracker_initialized_;

    cv::Rect tracked_face_;
    qbo_vision::TrackMotion motion_;
    qbo_vision::TrackCadence cadence_;
    uint64_t rechecks_ = 0;
    uint64_t recheck_misses_ = 0;
    uint64_t kcf_refreshes_ = 0;
    uint64_t tracking_losses_ = 0;
    qbo_vision::RecoveryBudget recovery_budget_;
    uint64_t kcf_update_failures_ = 0, kcf_geometry_rejections_ = 0;
    uint64_t recovery_attempts_ = 0, recovery_successes_ = 0;
    uint64_t recovery_failures_ = 0, recovery_skipped_ = 0;
    std::string last_kcf_failure_ = "None", last_recovery_result_ = "None";
    std::string last_track_loss_reason_ = "None";
    std::map<std::string, uint64_t> loss_reasons_;
    double refresh_iou_ = 0.85;

    // Camera
    float fx_;
    int image_width_;
    int image_height_;

    // Diagnostic monitoring
    qbo_vision::FrameContract frame_contract_{0.35, 0.05, 0.5};
    bool video_stream_ok_;
    bool invalidation_sent_ = false;
    std::string stream_error_;
    std::string camera_frame_;
    uint64_t frames_received_;
    uint64_t frames_rejected_ = 0;
    uint64_t stream_timeouts_ = 0;
    uint64_t frames_accepted_ = 0;
    std::string calibration_frame_;
    uint32_t calibration_width_ = 0;
    uint32_t calibration_height_ = 0;
    float calibration_fx_ = 0.0f;

    // Periodic re-check
    int missed_rechecks_;
    int max_missed_rechecks_;

    // Tracking state machine
    enum class TrackingState
    {
        DISABLED,
        SEARCH,
        CANDIDATE,
        TRACKING
    };

    TrackingState tracking_state_;
    bool enabled_;

    // Candidate validation
    cv::Rect candidate_face_;
    bool candidate_valid_;
    int candidate_hits_;
    int candidate_required_hits_;

    // Detection tuning
    float max_face_distance_m_;
    float min_face_distance_m_;
    float max_scale_jump_;

    float face_ratio_min_;
    float face_ratio_max_;
    int edge_margin_px_;
    int max_tracking_jump_px_;

    double haar_scale_factor_;
    int haar_min_neighbors_;
    int haar_min_face_size_px_;

    // Tracker confidence
    float tracker_confidence_;
    float confidence_rise_;
    float confidence_decay_;
    float candidate_confidence_max_;

    // Face detection metadata
    uint32_t current_face_id_;
    uint32_t current_track_id_;
    float last_detector_score_;
    std::vector<float> last_landmarks_;
    int total_faces_detected_;
};

#endif
