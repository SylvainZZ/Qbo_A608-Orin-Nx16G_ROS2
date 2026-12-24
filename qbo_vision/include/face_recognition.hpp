#ifndef QBO_FACE_RECOGNITION_HPP
#define QBO_FACE_RECOGNITION_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <qbo_msgs/msg/face_observation.hpp>
#include <qbo_msgs/msg/face_recognition_result.hpp>
#include <qbo_msgs/msg/enrollment_progress.hpp>
#include <qbo_msgs/srv/start_enroll_person.hpp>
#include <qbo_msgs/srv/list_persons.hpp>
#include <qbo_msgs/srv/remove_person.hpp>
#include "face_recognition_input.hpp"
#include "face_embedding_contract.hpp"
#include <chrono>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_updater/publisher.hpp>

#include <opencv2/opencv.hpp>
#include <opencv2/objdetect/face.hpp>
#include <cv_bridge/cv_bridge.h>
#include <unordered_map>
#include <deque>

#include "face_database.hpp"

class FaceRecognitionNode : public rclcpp::Node
{
public:
    FaceRecognitionNode();

private:
    void synchronizedCallback(
        const sensor_msgs::msg::Image::ConstSharedPtr & image,
        const qbo_msgs::msg::FaceObservation::ConstSharedPtr & face);

    void startEnrollCallback(
        const std::shared_ptr<qbo_msgs::srv::StartEnrollPerson::Request> req,
        std::shared_ptr<qbo_msgs::srv::StartEnrollPerson::Response> res);

    void listPersonsCallback(
        const std::shared_ptr<qbo_msgs::srv::ListPersons::Request> req,
        std::shared_ptr<qbo_msgs::srv::ListPersons::Response> res);

    void removePersonCallback(
        const std::shared_ptr<qbo_msgs::srv::RemovePerson::Request> req,
        std::shared_ptr<qbo_msgs::srv::RemovePerson::Response> res);

    void diagnosticCallback(diagnostic_updater::DiagnosticStatusWrapper & stat);

    float calculateAverageSimilarity(const std::vector<cv::Mat> & embeddings);
    float calculateMinSimilarity(const cv::Mat & new_embedding, const std::vector<cv::Mat> & existing);

    using ImagePtr = sensor_msgs::msg::Image::ConstSharedPtr;
    using FacePtr = qbo_msgs::msg::FaceObservation::ConstSharedPtr;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<qbo_msgs::msg::FaceObservation>::SharedPtr face_sub_;
    rclcpp::TimerBase::SharedPtr input_timer_;
    qbo_vision::RecognitionPairBuffer<ImagePtr, FacePtr> input_buffer_;
    void receiveImage(ImagePtr image);
    void receiveFace(FacePtr face);
    void resetInput(bool clear_images);
    void checkInputTimeout();
    bool input_audit_only_{false};
    bool embedding_audit_only_{false};
    bool auditOnly() const { return input_audit_only_ || embedding_audit_only_; }
    qbo_vision::SFaceTiming sface_timing_;
    double model_load_ms_{0};
    std::chrono::steady_clock::time_point last_audit_attempt_{};
    uint64_t audit_rate_skips_{0}, extraction_eligible_{0}, invalid_crops_{0},
        invalid_embeddings_{0}, stale_extractions_{0}, usable_embeddings_{0};
    uint64_t small_face_rejections_{0}, low_quality_rejections_{0};
    uint32_t active_face_{0}, active_track_{0};
    std::string active_frame_;
    uint32_t active_width_{0}, active_height_{0};
    int64_t last_image_stamp_{0}, last_face_stamp_{0}, invalid_before_{0};
    std::chrono::steady_clock::time_point last_track_arrival_{};
    uint64_t images_received_{0}, image_rejections_{0}, observations_received_{0},
        observation_rejections_{0}, kcf_only_{0}, idle_observations_{0},
        pair_rejections_{0}, pairs_accepted_{0}, pending_replaced_{0},
        input_resets_{0}, input_timeouts_{0}, inference_attempts_{0}, inference_errors_{0};

    qbo_vision::IdentityConfirmation identity_;
    std::chrono::steady_clock::time_point last_recognition_attempt_{};
    double min_identity_margin_{0.10}, identity_max_gap_s_{1.2};
    uint64_t identity_revocations_{}, identity_expirations_{}, identity_ambiguous_{},
        identity_below_{}, identity_no_candidate_{}, recognition_rate_skips_{};
    void invalidateIdentity(bool no_face = false);
    void publishIdentityRevocation();


    rclcpp::Publisher<qbo_msgs::msg::FaceRecognitionResult>::SharedPtr result_pub_;
    rclcpp::Publisher<qbo_msgs::msg::EnrollmentProgress>::SharedPtr enrollment_progress_pub_;

    cv::Ptr<cv::FaceRecognizerSF> recognizer_;

    int min_face_size_px_{80};
    double min_quality_threshold_;
    double min_similarity_threshold_;
    int min_samples_for_publication_;

    FaceDatabase database_;

    bool enroll_mode_;
    std::string enroll_name_;
    int enroll_samples_;
    std::vector<float> enroll_qualities_;  // Track quality of each sample
    rclcpp::Time last_enrollment_sample_time_;  // Track time of last sample capture

    std::vector<cv::Mat> enroll_embeddings_;

    int enroll_target_samples_;
    double enrollment_sample_interval_;  // Minimum time between samples (seconds)
    int last_countdown_value_;  // Track last published countdown value

    rclcpp::Service<qbo_msgs::srv::StartEnrollPerson>::SharedPtr enroll_service_;
    rclcpp::Service<qbo_msgs::srv::ListPersons>::SharedPtr list_persons_service_;
    rclcpp::Service<qbo_msgs::srv::RemovePerson>::SharedPtr remove_person_service_;

    std::string db_path_;
    bool storage_ready_{false};
    bool privateStorageReady();


    // Diagnostics
    diagnostic_updater::Updater diagnostic_updater_;
    rclcpp::Time last_face_seen_;
    bool current_face_present_;
    bool model_loaded_;

    // Statistics
    int total_recognitions_;
    int successful_recognitions_;
};

#endif
