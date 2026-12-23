#include "face_tracker.hpp"

#include <iomanip>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <utility>
#include <std_srvs/srv/set_bool.hpp>

#define REAL_FACE_HEIGHT 0.21

namespace
{
int64_t steadyNowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

FaceTracker::FaceTracker()
: Node("qbo_face_tracker")
{
    enabled_ = false;
    tracker_initialized_ = false;
    fx_ = 0;

    video_stream_ok_ = false;
    frames_received_ = 0;
    image_width_ = image_height_ = 0;

    tracking_state_ = TrackingState::DISABLED;

    candidate_valid_ = false;
    candidate_hits_ = 0;
    tracker_confidence_ = 0.0f;

    current_face_id_ = 0;
    current_track_id_ = 0;
    last_detector_score_ = 0.0f;
    total_faces_detected_ = 0;
    last_landmarks_.resize(10, 0.0f);

    this->declare_parameter("start_enabled", false);
    frame_contract_ = qbo_vision::FrameContract(
        this->declare_parameter<double>("max_frame_age_s", 0.35),
        this->declare_parameter<double>("future_frame_tolerance_s", 0.05),
        this->declare_parameter<double>("frame_timeout_s", 0.5));
    this->declare_parameter("publish_debug_image", true);
    this->declare_parameter("debug_image_topic", std::string("/qbo_face_tracking/debug_image"));
    this->declare_parameter("face_ratio_min", 0.65);
    this->declare_parameter("face_ratio_max", 2.0);
    this->declare_parameter("edge_margin_px", 4);
    this->declare_parameter("max_tracking_jump_px", 220);
    this->declare_parameter("haar_scale_factor", 1.1);
    this->declare_parameter("haar_min_neighbors", 5);
    this->declare_parameter("haar_min_face_size_px", 60);
    this->declare_parameter("candidate_required_hits",3);
    this->declare_parameter("max_face_distance_m",2.0);
    this->declare_parameter("min_face_distance_m",0.35);
    this->declare_parameter("max_scale_jump",1.6);
    motion_ = qbo_vision::TrackMotion(
        this->declare_parameter<double>("size_smoothing_alpha", 0.35),
        this->declare_parameter<double>("kalman_measurement_sigma_px", 4.0),
        this->declare_parameter<double>("kalman_acceleration_sigma_px_s2", 300.0),
        this->declare_parameter<double>("motion_max_gap_s", 0.5));
    cadence_ = qbo_vision::TrackCadence(
        this->declare_parameter<double>("recheck_period_s", 0.4));
    reservation_ = qbo_vision::TargetReservation(
        this->declare_parameter<double>("target_hold_s", 0.6));
    refresh_iou_ = this->declare_parameter<double>("kcf_refresh_iou", 0.85);
    if(!std::isfinite(refresh_iou_) || refresh_iou_ < 0.30 || refresh_iou_ > 1)
        throw std::invalid_argument("Invalid kcf_refresh_iou");
    this->declare_parameter("confidence_rise",0.08);
    this->declare_parameter("confidence_decay",0.20);
    this->declare_parameter("candidate_confidence_max",0.55);
    this->declare_parameter("use_yunet", true);
    this->declare_parameter("use_haar_fallback", false);
    this->declare_parameter(
        "haar_cascade_path",
        std::string("/home/qbo-v2/qbo_ws/src/qbo_vision/config/classifier/haarcascade_frontalface_default.xml"));
    this->declare_parameter(
        "yunet_model_path",
        std::string("/home/qbo-v2/qbo_ws/src/qbo_vision/config/models/face_detection_yunet_2022mar.onnx"));
    this->declare_parameter("yunet_score_threshold", 0.85);
    this->declare_parameter("yunet_nms_threshold", 0.30);
    this->declare_parameter("yunet_top_k", 10);

    bool start_enabled = false;
    this->get_parameter("start_enabled", start_enabled);
    this->get_parameter("publish_debug_image", publish_debug_image_);
    this->get_parameter("debug_image_topic", debug_image_topic_);
    this->get_parameter("face_ratio_min", face_ratio_min_);
    this->get_parameter("face_ratio_max", face_ratio_max_);
    this->get_parameter("edge_margin_px", edge_margin_px_);
    this->get_parameter("max_tracking_jump_px", max_tracking_jump_px_);
    this->get_parameter("haar_scale_factor", haar_scale_factor_);
    this->get_parameter("haar_min_neighbors", haar_min_neighbors_);
    this->get_parameter("haar_min_face_size_px", haar_min_face_size_px_);
    this->get_parameter("candidate_required_hits",candidate_required_hits_);
    this->get_parameter("max_face_distance_m",max_face_distance_m_);
    this->get_parameter("min_face_distance_m",min_face_distance_m_);
    this->get_parameter("max_scale_jump",max_scale_jump_);
    this->get_parameter("confidence_rise",confidence_rise_);
    this->get_parameter("confidence_decay",confidence_decay_);
    this->get_parameter("candidate_confidence_max",candidate_confidence_max_);
    this->get_parameter("use_yunet", use_yunet_);
    this->get_parameter("use_haar_fallback", use_haar_fallback_);
    this->get_parameter("haar_cascade_path", haar_cascade_path_);
    this->get_parameter("yunet_model_path", yunet_model_path_);
    this->get_parameter("yunet_score_threshold", yunet_score_threshold_);
    this->get_parameter("yunet_nms_threshold", yunet_nms_threshold_);
    this->get_parameter("yunet_top_k", yunet_top_k_);

    confidence_rise_ = std::clamp(confidence_rise_, 0.0f, 1.0f);
    confidence_decay_ = std::clamp(confidence_decay_, 0.0f, 1.0f);
    candidate_confidence_max_ = std::clamp(candidate_confidence_max_, 0.0f, 1.0f);

    // Camera info subscription (always active for fx_ parameter)
    info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "camera_left/camera_info",
        1,
        std::bind(&FaceTracker::cameraInfoCallback,this,std::placeholders::_1));

    face_observation_pub_ = this->create_publisher<qbo_msgs::msg::FaceObservation>(
        "/qbo_face_tracking/face_observation", rclcpp::QoS(1).reliable());

    // Diagnostic publisher
    diagnostic_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10);

    // Enable/disable service
    enable_service_ = this->create_service<std_srvs::srv::SetBool>(
        "~/enable",
        std::bind(&FaceTracker::enableCallback, this,
                  std::placeholders::_1, std::placeholders::_2));

    // Timer to publish diagnostics (1 Hz)
    diagnostic_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&FaceTracker::publishDiagnostics, this));

    frame_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50), std::bind(&FaceTracker::checkFrameTimeout, this));
    frame_contract_.start(steadyNowNs());

    if(publish_debug_image_)
    {
        viewer_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(debug_image_topic_, 10);
        RCLCPP_INFO(this->get_logger(), "Debug image publisher enabled on: %s", debug_image_topic_.c_str());
    }

    if(use_haar_fallback_ && !face_cascade_.load(haar_cascade_path_))
    {
        RCLCPP_ERROR(this->get_logger(),
            "Impossible de charger le cascade : %s",
            haar_cascade_path_.c_str());
    }

    if(use_yunet_)
    {
        try
        {
            yunet_ = cv::FaceDetectorYN::create(
                yunet_model_path_,
                "",
                cv::Size(640, 480),
                yunet_score_threshold_,
                yunet_nms_threshold_,
                yunet_top_k_);

            RCLCPP_INFO(this->get_logger(), "YuNet loaded: %s", yunet_model_path_.c_str());
        }
        catch(const cv::Exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "YuNet load failed: %s", e.what());
            use_yunet_ = false;
        }
    }

    // Enable tracking if start_enabled is true
    if(start_enabled)
    {
        enabled_ = true;
        tracking_state_ = TrackingState::SEARCH;
        frame_contract_.start(steadyNowNs());
        subscribeToCamera();
        RCLCPP_INFO(this->get_logger(), "Face tracker ready (ENABLED)");
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "Face tracker ready (DISABLED - call ~/enable service to activate)");
    }
}

void FaceTracker::cameraInfoCallback(
        const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
    calibration_frame_ = msg->header.frame_id;
    calibration_width_ = msg->width;
    calibration_height_ = msg->height;
    calibration_fx_ = std::isfinite(msg->k[0]) && msg->k[0] > 0.0 &&
        msg->k[0] <= std::numeric_limits<float>::max() ? static_cast<float>(msg->k[0]) : 0.0f;
}


float FaceTracker::computeDistance(const cv::Rect &face) const
{
    if(fx_<=0 || face.height <= 0)
        return -1;

    return (fx_ * REAL_FACE_HEIGHT) / face.height;
}

bool FaceTracker::validateFaceRect(const cv::Rect &face, const cv::Size &image_size, float *score, const char **reason, bool check_tracking) const
{
    const auto reject = [reason](const char *why) { if(reason) *reason = why; return false; };
    if(!qbo_vision::valid_box(face.x, face.y, face.width, face.height,
                              image_size.width, image_size.height))
        return reject("bounds");

    float ratio = static_cast<float>(face.height) / static_cast<float>(face.width);
    if(ratio < face_ratio_min_ || ratio > face_ratio_max_)
        return reject("aspect_ratio");

    int margin = edge_margin_px_;
    if(face.x < margin ||
    face.y < margin ||
    face.x + face.width > image_size.width - margin ||
    face.y + face.height > image_size.height - margin)
        return reject("edge_margin");

    if(fx_ > 0.0f)
    {
        float dist = computeDistance(face);
        if(!std::isfinite(dist) || dist < min_face_distance_m_ || dist > max_face_distance_m_)
            return reject("distance");
    }

    if(check_tracking && tracker_initialized_)
    {
        float dx = std::abs(face.x - tracked_face_.x);
        float dy = std::abs(face.y - tracked_face_.y);

        if(dx > max_tracking_jump_px_ || dy > max_tracking_jump_px_)
            return reject("position_jump");

        if(tracked_face_.height > 0)
        {
            float scale_ratio =
                static_cast<float>(face.height) /
                static_cast<float>(tracked_face_.height);

            if(scale_ratio > max_scale_jump_ ||
            scale_ratio < (1.0f / max_scale_jump_))
                return reject("scale_jump");
        }
    }

    if(score)
    {
        float cx = face.x + face.width * 0.5f;
        float cy = face.y + face.height * 0.5f;
        float icx = image_size.width * 0.5f;
        float icy = image_size.height * 0.5f;
        float dist_center = std::hypot(cx - icx, cy - icy);

        // Grande bbox + proche du centre = mieux
        *score = static_cast<float>(face.area()) - 0.3f * dist_center;
    }

    return true;
}

bool FaceTracker::detectFaceHaar(const cv::Mat &gray, cv::Rect &face)
{
    if(face_cascade_.empty())
        return false;
    std::vector<cv::Rect> faces;

    face_cascade_.detectMultiScale(
        gray,
        faces,
        haar_scale_factor_,
        haar_min_neighbors_,
        cv::CASCADE_FIND_BIGGEST_OBJECT,
        cv::Size(haar_min_face_size_px_, haar_min_face_size_px_));

    if(faces.empty())
        return false;

    float best_score = -1.0f;
    cv::Rect best_face;

    for(const auto &f : faces)
    {
        float score = 0.0f;
        if(!validateFaceRect(f, gray.size(), &score))
            continue;

        if(score > best_score)
        {
            best_score = score;
            best_face = f;
        }
    }

    if(best_score < 0.0f)
        return false;

    face = best_face;
    return true;
}

std::vector<FaceTracker::Detection> FaceTracker::detectYuNetCandidates(
    const cv::Mat &frame, const cv::Rect &roi, bool local, bool recheck)
{
    std::vector<Detection> result;
    total_faces_detected_=0;
    const auto bounded = roi & cv::Rect(0,0,frame.cols,frame.rows);
    if(!use_yunet_ || !yunet_ || bounded.empty())
        return result;
    qbo_vision::ScopedTiming timer(local ? local_detector_time_ : global_detector_time_);
    const cv::Mat input = frame(bounded).clone();
    yunet_->setInputSize(input.size());
    cv::Mat detections;
    yunet_->detect(input, detections);
    auto &stats=local ? yunet_local_stats_ : (recheck ? yunet_recheck_stats_ : yunet_search_stats_);
    stats.begin(detections.empty() ? 0 : std::max(0,detections.rows));
    if(detections.empty())
        return result;
    total_faces_detected_ = std::max(1, detections.rows);
    using Reject=qbo_vision::DetectionReject;
    if(detections.cols < 15 || detections.type() != CV_32FC1) {
        stats.reject(Reject::Layout,std::max(0,detections.rows));
        return result;
    }
    for(int i=0; i<detections.rows; ++i)
    {
        const float x=detections.at<float>(i,0), y=detections.at<float>(i,1);
        const float w=detections.at<float>(i,2), h=detections.at<float>(i,3);
        const float score=detections.at<float>(i,14);
        if(!qbo_vision::valid_box(x,y,w,h,input.cols,input.rows)) {
            stats.reject(!std::isfinite(w) || !std::isfinite(h) || w<=0 || h<=0 ?
                Reject::Dimensions : Reject::Bounds);
            continue;
        }
        if(!std::isfinite(score) || score<yunet_score_threshold_ || score>1) {
            stats.reject(Reject::Confidence);
            continue;
        }
        cv::Rect box(bounded.x+int(std::round(x)), bounded.y+int(std::round(y)),
                     int(std::round(w)),int(std::round(h)));
        if(box.width<40 || box.height<40) {
            stats.reject(Reject::Dimensions);
            continue;
        }
        const char *why=nullptr;
        if(!validateFaceRect(box,frame.size(),nullptr,&why,false)) {
            stats.reject(qbo_vision::rectReject(why ? why : ""));
            continue;
        }
        std::vector<float> landmarks;
        for(int j=0; j<10; j+=2) {
            landmarks.push_back(detections.at<float>(i,4+j)+bounded.x);
            landmarks.push_back(detections.at<float>(i,5+j)+bounded.y);
        }
        bool valid=true;
        for(size_t j=0; valid && j<10; j+=2)
            valid=std::isfinite(landmarks[j]) && std::isfinite(landmarks[j+1]) &&
                landmarks[j]>0 && landmarks[j]<frame.cols &&
                landmarks[j+1]>0 && landmarks[j+1]<frame.rows;
        if(valid) {
            result.push_back({box,score,landmarks});
            ++stats.accepted;
        } else stats.reject(Reject::Landmarks);
    }
    return result;
}

std::vector<FaceTracker::Detection> FaceTracker::detectCandidates(
    const cv::Mat &frame, bool allow_haar, bool recheck)
{
    auto result=detectYuNetCandidates(frame,cv::Rect(0,0,frame.cols,frame.rows),false,recheck);
    last_global_candidates_=result.size();
    if(result.size()>1) ++multi_face_frames_;
    if(result.empty() && allow_haar && use_haar_fallback_) {
        cv::Mat gray;
        cv::cvtColor(frame,gray,cv::COLOR_BGR2GRAY);
        cv::equalizeHist(gray,gray);
        cv::Rect face;
        if(detectFaceHaar(gray,face) && face.width>=40 && face.height>=40)
            result.push_back({face,0,{}});
    }
    return result;
}

namespace
{
qbo_vision::TrackBox asBox(const cv::Rect &r)
{
    return {double(r.x), double(r.y), double(r.width), double(r.height)};
}
}

cv::Rect FaceTracker::buildLocalRoiFromPrediction(
    const cv::Size &frame_size, int64_t stamp, int scale) const
{
    const auto prediction = motion_.predict(stamp);
    if(prediction.w <= 0 || prediction.h <= 0 ||
       !std::isfinite(prediction.cx()) || !std::isfinite(prediction.cy()))
        return {};
    const double w = prediction.w * scale, h = prediction.h * scale;
    const auto bound = [](double value, int extent) {
        return static_cast<int>(std::round(std::clamp(value, 0.0, double(extent))));
    };
    const int x = bound(prediction.cx()-w/2, frame_size.width);
    const int y = bound(prediction.cy()-h/2, frame_size.height);
    const int right = bound(prediction.cx()+w/2, frame_size.width);
    const int bottom = bound(prediction.cy()+h/2, frame_size.height);
    return cv::Rect(x, y, std::max(0,right-x), std::max(0,bottom-y));
}

std::vector<qbo_vision::FaceCandidate> FaceTracker::associationCandidates(
    const std::vector<Detection> &detections)
{
    std::vector<qbo_vision::FaceCandidate> result;
    for(const auto &d:detections) result.push_back({asBox(d.box),d.score});
    return result;
}

void FaceTracker::recordDetectorMetadata(
    const cv::Mat &frame, float score, const std::vector<float> &landmarks)
{
    bool valid = landmarks.size() == 10;
    for(size_t i=0; valid && i<10; i+=2)
        valid = std::isfinite(landmarks[i]) && std::isfinite(landmarks[i+1]) &&
            landmarks[i]>0 && landmarks[i]<frame.cols &&
            landmarks[i+1]>0 && landmarks[i+1]<frame.rows;
    if(valid)
    {
        last_detector_score_ = score;
        last_landmarks_ = landmarks;
    }
}

bool FaceTracker::recoverTracking(const cv::Mat &frame, int64_t stamp, cv::Rect &measured)
{
    if(!use_yunet_ || !yunet_ || !recovery_budget_.available(motion_.elapsed(stamp)))
    {
        ++recovery_skipped_;
        last_recovery_result_ = "unavailable_or_budget";
        return false;
    }
    ++recovery_attempts_;
    try {
        const auto roi = buildLocalRoiFromPrediction(frame.size(), stamp);
        const auto detections = detectYuNetCandidates(frame,roi,true);
        const bool found = detections.size()==1;
        if(found && qbo_vision::compatible_recovery(
            asBox(tracked_face_), motion_.predict(stamp), asBox(detections[0].box),
            total_faces_detected_, true, detections[0].score, yunet_score_threshold_))
        {
            const auto &face=detections[0].box;
            auto replacement = cv::TrackerKCF::create();
            { qbo_vision::ScopedTiming timer(kcf_init_time_); replacement->init(frame, face); }
            tracker_ = replacement;
            tracked_face_ = measured = face;
            recordDetectorMetadata(frame, detections[0].score, detections[0].landmarks);
            recovery_budget_.recovered();
            ++recovery_successes_;
            last_recovery_result_ = "recovered";
            return true;
        }
        last_recovery_result_ = total_faces_detected_>1 || found ? "incompatible_or_ambiguous" : "no_local_detection";
    } catch(const cv::Exception &) {
        last_recovery_result_ = "opencv_exception";
    }
    ++recovery_failures_;
    return false;
}

void FaceTracker::resetTrackingState(const char *reason)
{
    if(tracker_initialized_)
    {
        ++tracking_losses_;
        ++loss_reasons_[reason];
        last_track_loss_reason_ = reason;
    }
    reservation_.clear();
    candidate_stamp_=0;
    recovery_budget_.reset();
    tracker_initialized_ = false;
    tracker_.release();
    tracked_face_ = candidate_face_ = cv::Rect();
    motion_.reset();
    cadence_.reset();
    candidate_valid_ = false;
    candidate_hits_ = 0;
    tracker_confidence_ = 0.0f;
    tracking_state_ = enabled_ ? TrackingState::SEARCH : TrackingState::DISABLED;
}

void FaceTracker::loseTarget(const char *reason, int64_t stamp)
{
    const auto anchor=asBox(tracked_face_);
    const bool had_track=tracker_initialized_;
    resetTrackingState(reason);
    if(had_track) {
        reservation_.reserve(anchor,stamp);
        if(reservation_.pending()) ++reservation_starts_;
    }
}

void FaceTracker::confirmTarget(const cv::Mat &frame, int64_t stamp, cv::Rect &measured)
{
    cadence_.mark(stamp);
    ++rechecks_;
    ++association_checks_;
    auto detections=detectCandidates(frame,!use_yunet_,true);
    const auto candidates=associationCandidates(detections);
    const int global_raw=total_faces_detected_;
    const auto prediction=motion_.predict(stamp);
    auto choice=qbo_vision::associate_target(candidates,asBox(measured),&prediction);
    if(choice.index>=0) ++global_recheck_matches_;
    else if(choice.ambiguous) ++global_recheck_ambiguous_;
    else if(global_raw==0 && candidates.empty()) ++global_recheck_empty_;
    else if(candidates.empty()) ++global_recheck_filtered_;
    else ++global_recheck_incompatible_;

    if(choice.index<0 && !choice.ambiguous)
    {
        const auto gate=qbo_vision::local_confirm_gate(choice,candidates,global_raw,
            asBox(measured),prediction,motion_.elapsed(stamp));
        if(use_yunet_ && yunet_ && gate==qbo_vision::LocalConfirmGate::Allowed &&
           frame_contract_.fresh(stamp,this->now().nanoseconds()))
        {
            ++local_confirm_attempts_;
            try {
                const auto roi=buildLocalRoiFromPrediction(frame.size(),stamp);
                auto local=detectYuNetCandidates(frame,roi,true);
                const int local_raw=total_faces_detected_;
                // Preserve global multi-face evidence, without adding detections twice.
                total_faces_detected_=std::max(global_raw,local_raw);
                if(local.size()==1 && qbo_vision::compatible_recovery(
                    asBox(measured),prediction,asBox(local[0].box),local_raw,true,
                    local[0].score,yunet_score_threshold_) &&
                    frame_contract_.fresh(stamp,this->now().nanoseconds()))
                {
                    detections=std::move(local);
                    choice={0,false};
                    ++local_confirm_successes_;
                    last_local_confirm_="confirmed";
                }
                else last_local_confirm_=local_raw>1 ? "local_ambiguous" :
                    (local.empty() ? "no_local_candidate" : "incompatible_or_expired");
            } catch(const cv::Exception &) {
                total_faces_detected_=global_raw;
                last_local_confirm_="opencv_exception";
            }
            if(choice.index<0) ++local_confirm_failures_;
        }
        else
        {
            ++local_confirm_blocked_;
            switch(gate) {
                case qbo_vision::LocalConfirmGate::Conflict: last_local_confirm_="global_conflict"; break;
                case qbo_vision::LocalConfirmGate::Uncertain: last_local_confirm_="unvalidated_global_rows"; break;
                case qbo_vision::LocalConfirmGate::Gap: last_local_confirm_="source_gap"; break;
                default: last_local_confirm_="unavailable_or_expired"; break;
            }
        }
    }
    else if(choice.ambiguous)
    {
        ++local_confirm_blocked_;
        last_local_confirm_="global_ambiguous";
    }
    if(choice.index<0)
    {
        ++recheck_misses_;
        if(choice.ambiguous) ++association_ambiguities_;
        loseTarget(choice.ambiguous ? "association_ambiguous" : "recheck",stamp);
        return;
    }
    const auto &d=detections[choice.index];
    const auto raw=measured;
    measured=d.box;
    recordDetectorMetadata(frame,d.score,d.landmarks);
    if(qbo_vision::overlap(asBox(raw),asBox(d.box))<refresh_iou_)
    {
        auto replacement=cv::TrackerKCF::create();
        { qbo_vision::ScopedTiming timer(kcf_init_time_); replacement->init(frame,d.box); }
        tracker_=replacement;
        tracked_face_=d.box;
        ++kcf_refreshes_;
    }
    else tracked_face_=raw;
}

void FaceTracker::subscribeToCamera()
{
    if(image_sub_)
        return; // Already subscribed

    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "camera_left/image_raw",
        qos,
        std::bind(&FaceTracker::imageCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Subscribed to camera - tracking active");
}

void FaceTracker::unsubscribeFromCamera()
{
    if(image_sub_)
    {
        image_sub_.reset();
        RCLCPP_INFO(this->get_logger(), "Unsubscribed from camera - tracking paused");
    }
}

void FaceTracker::enableCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    if(request->data && !enabled_)
    {
        // Enable tracking
        enabled_ = true;
        clearTrackingSession("enable");
        arrival_gap_.reset_reference();
        source_gap_.reset_reference();
        frame_contract_.start(steadyNowNs());
        invalidation_sent_ = false;
        stream_error_.clear();
        video_stream_ok_ = false;
        subscribeToCamera();

        response->success = true;
        response->message = "Face tracking enabled";
        RCLCPP_INFO(this->get_logger(), "Face tracking ENABLED via service");
    }
    else if(!request->data && enabled_)
    {
        // Disable tracking
        enabled_ = false;
        unsubscribeFromCamera();
        clearTrackingSession("disable");
        arrival_gap_.reset_reference();
        source_gap_.reset_reference();
        frame_contract_.start(steadyNowNs());
        video_stream_ok_ = false;
        stream_error_.clear();
        publishEmptyObservation(0);
        invalidation_sent_ = true;

        response->success = true;
        response->message = "Face tracking disabled";
        RCLCPP_INFO(this->get_logger(), "Face tracking DISABLED via service");
    }
    else
    {
        response->success = true;
        response->message = enabled_ ? "Already enabled" : "Already disabled";
        if(!enabled_)
            publishEmptyObservation(0);
    }
}

void FaceTracker::publishDiagnostics()
{
    diagnostic_msgs::msg::DiagnosticArray diag_array;
    diag_array.header.stamp = this->now();

    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "face_tracker";
    status.hardware_id = "qbo_vision";

    auto steady_now = steadyNowNs();
    auto time_since_last_frame = frame_contract_.elapsed(steady_now);
    bool stream_timeout = enabled_ && frame_contract_.timed_out(steady_now);

    // Determine overall status
    if(!enabled_)
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "Tracking disabled (standby mode)";
    }
    else if(!use_yunet_ && (!use_haar_fallback_ || face_cascade_.empty()))
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "No usable face detector";
    }
    else if(stream_timeout || !stream_error_.empty())
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        status.message = "Video stream timeout or unavailable";
    }
    else if(!video_stream_ok_)
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Waiting for valid video frame";
    }
    else
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "Operating normally";
    }

    // Add detailed key-value pairs
    diagnostic_msgs::msg::KeyValue kv;

    // Tracking state (OFF when disabled, otherwise actual state)
    kv.key = "tracking_state";
    if(!enabled_)
    {
        kv.value = "OFF";
    }
    else
    {
        switch(tracking_state_)
        {
            case TrackingState::DISABLED:
                kv.value = "OFF";
                break;
            case TrackingState::SEARCH:
                kv.value = "SEARCH";
                break;
            case TrackingState::CANDIDATE:
                kv.value = "CANDIDATE";
                break;
            case TrackingState::TRACKING:
                kv.value = "TRACKING";
                break;
        }
    }
    status.values.push_back(kv);

    // Tracker active state (more explicit than "enabled")
    kv.key = "tracker_active";
    kv.value = enabled_ ? "true" : "false";
    status.values.push_back(kv);

    // Video stream status
    kv.key = "video_stream";
    kv.value = !enabled_ ? "Disabled" : (video_stream_ok_ && !stream_timeout ? "OK" : "ERROR");
    status.values.push_back(kv);

    // Time since last frame
    kv.key = "time_since_last_frame_s";
    kv.value = std::to_string(time_since_last_frame);
    status.values.push_back(kv);

    auto add = [&](const std::string &key, const std::string &value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
    };
    add("frames_received", std::to_string(frames_received_));
    add("frames_accepted", std::to_string(frames_accepted_));
    add("frames_rejected", std::to_string(frames_rejected_));
    add("stream_timeouts", std::to_string(stream_timeouts_));
    add("last_frame_error", stream_error_.empty() ? "None" : stream_error_);
    add("track_sessions", std::to_string(current_track_id_));
    add("tracking_losses", std::to_string(tracking_losses_));
    add("recheck_attempts", std::to_string(rechecks_));
    add("recheck_misses", std::to_string(recheck_misses_));
    add("kcf_refreshes", std::to_string(kcf_refreshes_));
    add("last_track_loss_reason", last_track_loss_reason_);
    for(const char *reason : {"enable", "disable", "stream", "calibration", "motion_gap",
                             "kcf_update", "kcf_geometry", "recheck", "filtered_geometry",
                             "association_ambiguous"})
        add(std::string("loss_")+reason, std::to_string(loss_reasons_[reason]));
    add("kcf_update_failures", std::to_string(kcf_update_failures_));
    add("kcf_geometry_rejections", std::to_string(kcf_geometry_rejections_));
    add("last_kcf_failure", last_kcf_failure_);
    add("recovery_attempts", std::to_string(recovery_attempts_));
    add("recovery_successes", std::to_string(recovery_successes_));
    add("recovery_failures", std::to_string(recovery_failures_));
    add("recovery_skipped", std::to_string(recovery_skipped_));
    add("last_recovery_result", last_recovery_result_);
    add("association_checks",std::to_string(association_checks_));
    add("association_ambiguities",std::to_string(association_ambiguities_));
    add("multi_face_detector_frames",std::to_string(multi_face_frames_));
    add("last_global_candidates",std::to_string(last_global_candidates_));
    add("target_hold_pending",reservation_.pending() ? "true" : "false");
    add("target_hold_starts",std::to_string(reservation_starts_));
    add("target_hold_waits",std::to_string(reservation_waits_));
    add("target_hold_expirations",std::to_string(reservation_expirations_));
    add("target_hold_reacquisitions",std::to_string(reservation_reacquisitions_));
    add("global_recheck_matches",std::to_string(global_recheck_matches_));
    add("global_recheck_empty",std::to_string(global_recheck_empty_));
    add("global_recheck_filtered",std::to_string(global_recheck_filtered_));
    add("global_recheck_incompatible",std::to_string(global_recheck_incompatible_));
    add("global_recheck_ambiguous",std::to_string(global_recheck_ambiguous_));
    add("local_confirm_attempts",std::to_string(local_confirm_attempts_));
    add("local_confirm_successes",std::to_string(local_confirm_successes_));
    add("local_confirm_failures",std::to_string(local_confirm_failures_));
    add("local_confirm_blocked",std::to_string(local_confirm_blocked_));
    add("last_local_confirm",last_local_confirm_);
    const auto detector_stats=[&](const std::string &prefix,const qbo_vision::DetectionStats &stats) {
        add(prefix+"_calls",std::to_string(stats.calls));
        add(prefix+"_rows",std::to_string(stats.rows));
        add(prefix+"_accepted",std::to_string(stats.accepted));
        add(prefix+"_rejected",std::to_string(stats.rejectedRows()));
        for(size_t i=0;i<stats.rejected.size();++i)
            add(prefix+"_reject_"+std::string(qbo_vision::detection_reject_names[i]),
                std::to_string(stats.rejected[i]));
    };
    detector_stats("yunet_search",yunet_search_stats_);
    detector_stats("yunet_recheck",yunet_recheck_stats_);
    detector_stats("yunet_local",yunet_local_stats_);
    const auto timing = [&](const std::string &key,const qbo_vision::TimingStats &s) {
        add(key+"_count",std::to_string(s.count));
        add(key+"_sum_ms",std::to_string(s.sum_ms));
        add(key+"_last_ms",std::to_string(s.last_ms));
        add(key+"_mean_ms",std::to_string(s.mean_ms()));
        add(key+"_max_ms",std::to_string(s.max_ms));
    };
    timing("callback",callback_time_);
    timing("kcf_update",kcf_time_);
    timing("kcf_init",kcf_init_time_);
    timing("yunet_global",global_detector_time_);
    timing("yunet_local",local_detector_time_);
    timing("debug_draw",debug_draw_time_);
    timing("debug_publish",debug_publish_time_);
    timing("observation_publish",observation_publish_time_);
    timing("arrival_gap",arrival_gap_.stats);
    timing("source_gap",source_gap_.stats);
    add("last_timeout_since_commit_ms",std::to_string(last_timeout_since_commit_ms_));
    add("last_timeout_previous_callback_ms",std::to_string(last_timeout_callback_ms_));
    add("motion_dt_s", motion_.valid() ? std::to_string(motion_.dt()) : "n/a");

    // YuNet detector status
    kv.key = "yunet_enabled";
    kv.value = use_yunet_ ? "true" : "false";
    status.values.push_back(kv);

    // Haar cascade fallback status
    kv.key = "use_haar_fallback";
    kv.value = use_haar_fallback_ ? "true" : "false";
    status.values.push_back(kv);

    // Debug image publishing
    kv.key = "publish_debug_image";
    kv.value = publish_debug_image_ ? "true" : "false";
    status.values.push_back(kv);

    // Debug image topic (only if enabled)
    if(publish_debug_image_)
    {
        kv.key = "debug_image_topic";
        kv.value = debug_image_topic_;
        status.values.push_back(kv);
    }

    diag_array.status.push_back(status);
    diagnostic_pub_->publish(diag_array);
}


void FaceTracker::publishEmptyObservation(uint8_t state)
{
    // Control event, not an image observation: zero stamp, empty frame and
    // zero geometry / IDs. A receiver must not use it as a pose.
    qbo_msgs::msg::FaceObservation obs;
    obs.tracking_state = state;
    face_observation_pub_->publish(obs);
}

void FaceTracker::clearTrackingSession(const char *reason)
{
    resetTrackingState(reason);
    last_detector_score_ = 0.0f;
    last_landmarks_.assign(10, 0.0f);
    total_faces_detected_ = 0;
}

void FaceTracker::invalidateStream(const std::string &reason)
{
    frame_contract_.invalidate();
    video_stream_ok_ = false;
    stream_error_ = reason;
    clearTrackingSession("stream");
    if(!invalidation_sent_)
    {
        publishEmptyObservation(0);
        invalidation_sent_ = true;
        RCLCPP_WARN(this->get_logger(), "Video unavailable: %s", reason.c_str());
    }
}

void FaceTracker::checkFrameTimeout()
{
    if(enabled_ && frame_contract_.expire(steadyNowNs()))
    {
        ++stream_timeouts_;
        last_timeout_since_commit_ms_=frame_contract_.elapsed(steadyNowNs())*1000;
        last_timeout_callback_ms_=callback_time_.last_ms;
        invalidateStream("Frame timeout");
    }
}

void FaceTracker::imageCallback(
        const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    if(!enabled_)
        return;
    qbo_vision::ScopedTiming callback_timer(callback_time_);
    arrival_gap_.observe(steadyNowNs());
    checkFrameTimeout();
    ++frames_received_;
    const auto reject = [this](const std::string &reason) {
        ++frames_rejected_;
        invalidateStream(reason);
    };
    if(!qbo_vision::valid_stamp(msg->header.stamp.sec, msg->header.stamp.nanosec) ||
       msg->header.frame_id.empty())
    {
        reject("Invalid image header");
        return;
    }
    const int64_t stamp = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
        msg->header.stamp.nanosec;
    if(!frame_contract_.accepts(stamp, this->now().nanoseconds()))
    {
        reject("Stale, future or non-monotonic frame");
        return;
    }
    source_gap_.observe(stamp);
    if(!qbo_vision::valid_image_layout(msg->width, msg->height, msg->step, msg->data.size()))
    {
        reject("Invalid image layout");
        return;
    }
    if(calibration_fx_ <= 0 || calibration_width_ != msg->width ||
       calibration_height_ != msg->height || calibration_frame_ != msg->header.frame_id)
    {
        reject("Camera calibration unavailable or mismatched");
        return;
    }
    try
    {
        auto cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        cv::Mat frame = cv_ptr->image;
        if(frame.empty() || frame.type() != CV_8UC3 ||
           frame.cols != static_cast<int>(msg->width) || frame.rows != static_cast<int>(msg->height))
        {
            reject("Invalid converted image");
            return;
        }
        if(camera_frame_ != msg->header.frame_id || frame.cols != image_width_ ||
           frame.rows != image_height_ || fx_ != calibration_fx_)
            clearTrackingSession("calibration");
        camera_frame_ = msg->header.frame_id;
        image_width_ = frame.cols;
        image_height_ = frame.rows;
        fx_ = calibration_fx_;
        processFrame(msg, frame);
    }
    catch(const std::exception &e)
    {
        reject(std::string("Image processing failed: ") + e.what());
    }
}

void FaceTracker::processFrame(const sensor_msgs::msg::Image::ConstSharedPtr &msg, cv::Mat frame)
{
    const int64_t stamp = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
        msg->header.stamp.nanosec;
    // Metadata belongs only to a successful detector pass on THIS image.
    last_detector_score_ = 0.0f;
    last_landmarks_.assign(10, 0.0f);
    total_faces_detected_ = 0;
    if(tracker_initialized_ && motion_.gap(stamp))
        resetTrackingState("motion_gap");
    cv::Rect measured;
    if(!tracker_initialized_)
    {
        if(reservation_.expire(stamp)) {
            ++reservation_expirations_;
            candidate_valid_=false;
            candidate_hits_=0;
        }
        const bool held=reservation_.active(stamp);
        const auto detections=detectCandidates(frame,!held);
        const auto candidates=associationCandidates(detections);
        qbo_vision::TargetChoice choice;
        bool continuing=candidate_valid_ && qbo_vision::consecutive_candidate(candidate_stamp_,stamp);
        const auto previous=asBox(candidate_face_);
        if(continuing || held) {
            ++association_checks_;
            choice=held ? qbo_vision::associate_target(candidates,reservation_.box(),
                             continuing ? &previous : nullptr)
                        : qbo_vision::associate_target(candidates,previous);
            if(choice.ambiguous) ++association_ambiguities_;
        } else {
            choice=qbo_vision::acquire_target(candidates,frame.cols,frame.rows);
        }
        if(choice.index>=0)
        {
            const auto &d=detections[choice.index];
            const auto &face=d.box;
            candidate_hits_=continuing ? candidate_hits_+1 : 1;
            candidate_face_=face;
            candidate_stamp_=stamp;
            candidate_valid_=true;
            tracking_state_=TrackingState::CANDIDATE;
            tracker_confidence_ = std::clamp(
                float(candidate_hits_)/std::max(1,candidate_required_hits_) *
                candidate_confidence_max_, 0.0f, candidate_confidence_max_);
            if(candidate_hits_ >= candidate_required_hits_)
            {
                tracker_ = cv::TrackerKCF::create();
                { qbo_vision::ScopedTiming timer(kcf_init_time_); tracker_->init(frame, face); }
                tracked_face_ = measured = face;
                tracker_initialized_ = true;
                tracking_state_ = TrackingState::TRACKING;
                tracker_confidence_ = std::max(tracker_confidence_, 0.70f);
                candidate_valid_ = false;
                candidate_hits_ = 0;
                ++current_face_id_;
                ++current_track_id_;
                cadence_.mark(stamp);
                recordDetectorMetadata(frame,d.score,d.landmarks);
                if(held) ++reservation_reacquisitions_;
                reservation_.clear();
            }
        }
        else
        {
            if(held) ++reservation_waits_;
            candidate_stamp_=0;
            candidate_valid_ = false;
            candidate_hits_ = 0;
            tracking_state_ = TrackingState::SEARCH;
            tracker_confidence_ = std::max(0.0f, tracker_confidence_-confidence_decay_);
        }
    }
    else
    {
        cv::Rect updated = tracked_face_;
        bool updated_ok = false;
        const char *failure = "update_false";
        try {
            qbo_vision::ScopedTiming timer(kcf_time_);
            updated_ok = tracker_->update(frame, updated);
        } catch(const cv::Exception &) {
            failure = "update_exception";
        }
        bool geometry_ok = false;
        const char *loss = "kcf_update";
        if(!updated_ok)
            ++kcf_update_failures_;
        else {
            loss = "kcf_geometry";
            failure = "minimum_size";
            geometry_ok = updated.width >= 40 && updated.height >= 40 &&
                validateFaceRect(updated, frame.size(), nullptr, &failure);
            if(!geometry_ok)
                ++kcf_geometry_rejections_;
        }
        if(!updated_ok || !geometry_ok)
        {
            last_kcf_failure_ = failure;
            if(!recoverTracking(frame, stamp, measured))
                loseTarget(loss,stamp);
        }
        else
        {
            recovery_budget_.reset();
            measured=updated; // keep last valid raw anchor until association succeeds
            tracker_confidence_=std::min(1.0f,tracker_confidence_+confidence_rise_);
            if(!cadence_.due(stamp)) tracked_face_=updated;
        }
        // Local recovery cannot postpone the global verification indefinitely.
        if(tracker_initialized_ && cadence_.due(stamp))
            confirmTarget(frame,stamp,measured);
    }

    bool face_detected = tracker_initialized_;
    float distance = 0;
    qbo_vision::TrackBox output;
    if(face_detected)
    {
        output = motion_.update(stamp, asBox(measured), frame.cols, frame.rows);
        distance = static_cast<float>(fx_ * REAL_FACE_HEIGHT / output.h);
        if(!std::isfinite(distance) || distance <= 0 ||
           !qbo_vision::valid_box(output.x, output.y, output.w, output.h, frame.cols, frame.rows))
        {
            resetTrackingState("filtered_geometry");
            face_detected = false;
        }
        else if(publish_debug_image_)
        {
            qbo_vision::ScopedTiming timer(debug_draw_time_);
            cv::rectangle(frame, measured, cv::Scalar(128,128,128), 1);
            cv::rectangle(frame, cv::Rect(
                static_cast<int>(output.x),static_cast<int>(output.y),
                std::max(1,static_cast<int>(output.w)),
                std::max(1,static_cast<int>(output.h))),cv::Scalar(0,255,0),2);
            cv::circle(frame, cv::Point(static_cast<int>(output.cx()),
                static_cast<int>(output.cy())), 4, cv::Scalar(0,0,255), 2);
        }
    }

    // Publish FaceObservation message
    qbo_msgs::msg::FaceObservation face_obs;
    face_obs.header = msg->header;

    face_obs.face_id = tracker_initialized_ ? current_face_id_ : 0;
    face_obs.track_id = tracker_initialized_ ? current_track_id_ : 0;

    // tracking_state: 0=DISABLED, 1=SEARCH, 2=CANDIDATE, 3=TRACKING
    switch(tracking_state_)
    {
    case TrackingState::DISABLED:
        face_obs.tracking_state = 0;
        break;
    case TrackingState::SEARCH:
        face_obs.tracking_state = 1;
        break;
    case TrackingState::CANDIDATE:
        face_obs.tracking_state = 2;
        break;
    case TrackingState::TRACKING:
        face_obs.tracking_state = 3;
        break;
    }

    if(tracker_initialized_)
    {
        face_obs.x = output.x;
        face_obs.y = output.y;
        face_obs.width = output.w;
        face_obs.height = output.h;
        face_obs.center_x = output.cx();
        face_obs.center_y = output.cy();
        face_obs.face_size = std::max(output.w, output.h);
        face_obs.distance = distance;

        // Copy landmarks
        if(last_landmarks_.size() == 10)
        {
            std::copy(last_landmarks_.begin(), last_landmarks_.end(), face_obs.landmarks.begin());
        }
    }
    else
    {
        face_obs.x = 0;
        face_obs.y = 0;
        face_obs.width = 0;
        face_obs.height = 0;
        face_obs.center_x = 0;
        face_obs.center_y = 0;
        face_obs.face_size = 0;
        face_obs.distance = 0;
        std::fill(face_obs.landmarks.begin(), face_obs.landmarks.end(), 0.0f);
    }

    face_obs.detector_score = tracker_initialized_ ? last_detector_score_ : 0.0f;
    face_obs.quality = face_obs.detector_score;
    face_obs.faces_detected = tracker_initialized_ ? std::max(1, total_faces_detected_) :
        (candidate_valid_ ? std::max(1, total_faces_detected_) : 0);
    face_obs.image_width = image_width_;
    face_obs.image_height = image_height_;

    if(!frame_contract_.fresh(stamp, this->now().nanoseconds()))
    {
        ++frames_rejected_;
        invalidateStream("Frame expired during processing");
        return;
    }
    frame_contract_.commit(stamp, steadyNowNs());
    ++frames_accepted_;
    video_stream_ok_ = true;
    invalidation_sent_ = false;
    stream_error_.clear();
    { qbo_vision::ScopedTiming timer(observation_publish_time_); face_observation_pub_->publish(face_obs); }

    if(publish_debug_image_ && viewer_image_pub_)
    try
    {
        // Overlay text and rectangle draw measured separately from serialization/publish.
        {
        qbo_vision::ScopedTiming timer(debug_draw_time_);
        // Convert tracking state to string for debug display
        const char* state_names[] = {"DISABLED", "SEARCH", "CANDIDATE", "TRACKING"};
        std::string tracking_state_str = (face_obs.tracking_state < 4) ? 
            state_names[face_obs.tracking_state] : "UNKNOWN";

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        if(face_detected && std::isfinite(distance) && distance > 0.0f)
            oss << "dist: " << distance << " m";
        else
            oss << "dist: n/a";

        cv::putText(frame, oss.str(), cv::Point(20, 35),
                    cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 255, 255), 2);
        cv::putText(frame, "tracking: " + tracking_state_str, cv::Point(20, 70),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 0), 2);

        std::ostringstream conf_stream;
        conf_stream << std::fixed << std::setprecision(2)
                << "confidence: " << tracker_confidence_;
        cv::putText(frame, conf_stream.str(), cv::Point(20, 105),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 200, 255), 2);

        }
        qbo_vision::ScopedTiming timer(debug_publish_time_);
        auto debug_msg = cv_bridge::CvImage(face_obs.header, "bgr8", frame);
        viewer_image_pub_->publish(*debug_msg.toImageMsg());
    }
    catch(const std::exception &e)
    {
        RCLCPP_WARN(this->get_logger(), "Debug image unavailable: %s", e.what());
    }
}

int main(int argc,char** argv)
{
    rclcpp::init(argc,argv);

    auto node = std::make_shared<FaceTracker>();

    rclcpp::spin(node);

    rclcpp::shutdown();
}
