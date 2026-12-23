#include "face_recognition.hpp"
#include "face_private_storage.hpp"
#include "face_sface_contract.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

std::string majorityVote(const std::deque<std::string> & history);

FaceRecognitionNode::FaceRecognitionNode()
: Node("qbo_face_recognition"),
  last_recognition_time_(this->now()),
  diagnostic_updater_(this),
  last_face_seen_(this->now()),
  current_face_name_("unknown"),
  current_face_similarity_(0.0f),
  current_face_present_(false),
  model_loaded_(false),
  total_recognitions_(0),
  successful_recognitions_(0)
{
    input_audit_only_ = declare_parameter<bool>("input_audit_only", false);
    embedding_audit_only_ = declare_parameter<bool>("embedding_audit_only", false);
    if (input_audit_only_ && embedding_audit_only_)
        throw std::invalid_argument("Select only one recognition audit mode");

    result_pub_ = this->create_publisher<qbo_msgs::msg::FaceRecognitionResult>(
        "/qbo_face_recognition/result",
        10);

    enrollment_progress_pub_ = this->create_publisher<qbo_msgs::msg::EnrollmentProgress>(
        "/qbo_face_recognition/enrollment_progress",
        10);

    std::string model_path =
    this->declare_parameter<std::string>(
        "sface_model",
        "");

    const auto model_start = std::chrono::steady_clock::now();
    try
    {
        if (!input_audit_only_) {
            if (model_path.empty())
                model_path = ament_index_cpp::get_package_share_directory("qbo_vision") +
                    "/config/models/face_recognition_sface_2021dec.onnx";
            recognizer_ = cv::FaceRecognizerSF::create(
                model_path,
                "",
                cv::dnn::DNN_BACKEND_DEFAULT,
                cv::dnn::DNN_TARGET_CPU);
            model_loaded_ = !recognizer_.empty();
        }
    }
    catch(const std::exception &)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load SFace model");
        model_loaded_ = false;
    }

    if (!input_audit_only_) model_load_ms_ = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - model_start).count();

    recognition_cache_time_ =
        this->declare_parameter<double>("recognition_cache_time", 3.0);

    min_quality_threshold_ =
        this->declare_parameter<double>("min_quality_threshold", 0.5);

    min_similarity_threshold_ =
        this->declare_parameter<double>("min_similarity_threshold", 0.6);

    min_samples_for_publication_ =
        this->declare_parameter<int>("min_samples_for_publication", 3);

    const auto configured_path = declare_parameter<std::string>("faces_path", "");
    if (!auditOnly()) db_path_ = qbo_private::database_path(configured_path).string();
    storage_ready_ = !auditOnly() && !db_path_.empty() && database_.load(db_path_, get_logger());
    if (!storage_ready_ && !auditOnly())
        RCLCPP_WARN(get_logger(), "Private face storage unavailable; recognition and enrollment inhibited");

    enroll_mode_ = false;
    enroll_samples_ = 0;
    last_countdown_value_ = -1;

    enroll_target_samples_ =
        this->declare_parameter<int>("enroll_samples", 5);

    enrollment_sample_interval_ =
        this->declare_parameter<double>("enrollment_sample_interval", 5.0);

    enroll_service_ =
        this->create_service<qbo_msgs::srv::StartEnrollPerson>(
            "/face_recognition/start_enroll",
            std::bind(
                &FaceRecognitionNode::startEnrollCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

    list_persons_service_ =
        this->create_service<qbo_msgs::srv::ListPersons>(
            "/face_recognition/list_persons",
            std::bind(
                &FaceRecognitionNode::listPersonsCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

    remove_person_service_ =
        this->create_service<qbo_msgs::srv::RemovePerson>(
            "/face_recognition/remove_person",
            std::bind(
                &FaceRecognitionNode::removePersonCallback,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

    identity_window_ =
    this->declare_parameter<int>("identity_window", 5);

    // Setup diagnostics
    diagnostic_updater_.setHardwareID("face_recognition");
    diagnostic_updater_.add("Face Recognition Status", this, &FaceRecognitionNode::diagnosticCallback);
    last_face_seen_ = this->now();

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "camera_left/image_raw", rclcpp::SensorDataQoS().keep_last(8),
        [this](ImagePtr image) { receiveImage(image); });
    face_sub_ = create_subscription<qbo_msgs::msg::FaceObservation>(
        "/qbo_face_tracking/face_observation", rclcpp::QoS(10),
        [this](FacePtr face) { receiveFace(face); });
    input_timer_ = create_wall_timer(std::chrono::milliseconds(100),
        [this]() { checkInputTimeout(); });
    RCLCPP_INFO(get_logger(), "Exact frame recognition input ready");

}

bool FaceRecognitionNode::privateStorageReady()
{
    if (auditOnly()) return false;
    const auto path = qbo_private::database_path(db_path_);
    if (storage_ready_ &&
        (!qbo_private::database_layout(path) ||
         (database_.embeddingCount() != 0 &&
          (!qbo_private::private_file(path / "persons.yaml") ||
           !qbo_private::private_dir(path / "embeddings")))))
    {
        storage_ready_ = false;
        enroll_mode_ = false;
        enroll_embeddings_.clear();
        enroll_qualities_.clear();
        identity_history_.clear();
        recognition_cache_.clear();
        RCLCPP_WARN(get_logger(), "Private storage lost; restart required");
    }
    return storage_ready_;
}

namespace {
int64_t sourceStamp(const std_msgs::msg::Header &h)
{
    return qbo_vision::valid_stamp(h.stamp.sec, h.stamp.nanosec) ?
        static_cast<int64_t>(h.stamp.sec)*1000000000LL + h.stamp.nanosec : 0;
}
qbo_vision::RecognitionImage imageInput(const sensor_msgs::msg::Image &i)
{
    return {sourceStamp(i.header), i.header.frame_id, i.encoding,
            i.width, i.height, i.step, i.data.size()};
}
qbo_vision::RecognitionFace faceInput(const qbo_msgs::msg::FaceObservation &f)
{
    return {sourceStamp(f.header), f.header.frame_id, f.image_width, f.image_height,
        f.face_id, f.track_id, f.faces_detected, f.tracking_state, f.x, f.y, f.width,
        f.height, f.center_x, f.center_y, f.face_size, f.distance, f.detector_score,
        f.quality, f.landmarks};
}
}

void FaceRecognitionNode::resetInput(bool clear_images)
{
    if (clear_images) input_buffer_.clear();
    else input_buffer_.clear_pending();
    if (active_track_ != 0) {
        ++input_resets_;
        // Never combine enrollment samples across observed target sessions.
        if (enroll_mode_) {
            enroll_mode_ = false;
            enroll_embeddings_.clear();
            enroll_qualities_.clear();
            enroll_name_.clear();
            RCLCPP_WARN(get_logger(), "Enrollment cancelled: input target lost or changed");
        }
    }
    active_track_ = active_face_ = 0;
    active_frame_.clear();
    recognition_cache_.clear();
    identity_history_.clear();
    current_face_present_ = false;
    current_face_name_ = "unknown";
    current_face_similarity_ = 0.0f;
}

void FaceRecognitionNode::checkInputTimeout()
{
    if (active_track_ != 0 && std::chrono::steady_clock::now() - last_track_arrival_ >=
            std::chrono::milliseconds(500)) {
        ++input_timeouts_;
        resetInput(true);
        invalid_before_ = now().nanoseconds();
    }
}

void FaceRecognitionNode::receiveImage(ImagePtr image)
{
    ++images_received_;
    checkInputTimeout();
    auto input = imageInput(*image);
    if (!qbo_vision::recognition_image_valid(input, now().nanoseconds()) ||
            input.stamp <= last_image_stamp_ || input.stamp <= invalid_before_) {
        ++image_rejections_;
        return;
    }
    last_image_stamp_ = input.stamp;
    auto pair = input_buffer_.image(input.stamp, std::move(image));
    if (pair) synchronizedCallback(pair->first, pair->second);
}

void FaceRecognitionNode::receiveFace(FacePtr face)
{
    using qbo_vision::RecognitionFaceKind;
    ++observations_received_;
    checkInputTimeout();
    auto input = faceInput(*face);
    const auto clock = now().nanoseconds();
    // Zero-stamp invalidation is an independent control event; it needs no image.
    if (face->tracking_state == 0 && face->header.stamp.sec == 0 &&
            face->header.stamp.nanosec == 0 && face->header.frame_id.empty()) {
        ++idle_observations_;
        resetInput(true);
        invalid_before_ = clock;
        return;
    }
    const auto kind = qbo_vision::recognition_face_kind(input, clock);
    if (!qbo_vision::recognition_fresh(input.stamp, clock) ||
            input.stamp <= last_face_stamp_ || input.stamp <= invalid_before_) {
        ++observation_rejections_;
        return;
    }
    last_face_stamp_ = input.stamp;
    if (kind == RecognitionFaceKind::Invalid || kind == RecognitionFaceKind::Idle) {
        if (kind == RecognitionFaceKind::Invalid) ++observation_rejections_;
        else ++idle_observations_;
        resetInput(true);
        input_buffer_.skip(input.stamp);
        return;
    }
    if (active_track_ != 0 && (active_track_ != input.track_id || active_face_ != input.face_id ||
            active_frame_ != input.frame || active_width_ != input.width ||
            active_height_ != input.height))
        resetInput(false); // keep exact image of the new observation if already received
    active_track_ = input.track_id;
    active_face_ = input.face_id;
    active_frame_ = input.frame;
    active_width_ = input.width;
    active_height_ = input.height;
    last_track_arrival_ = std::chrono::steady_clock::now();
    last_face_seen_ = now();
    current_face_present_ = true;
    if (input_buffer_.pending()) ++pending_replaced_;
    if (kind == RecognitionFaceKind::KcfOnly) {
        ++kcf_only_;
        input_buffer_.skip(input.stamp);
        return;
    }
    auto pair = input_buffer_.face(input.stamp, std::move(face));
    if (pair) synchronizedCallback(pair->first, pair->second);
}

void FaceRecognitionNode::synchronizedCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr & image,
    const qbo_msgs::msg::FaceObservation::ConstSharedPtr & face)
{
    using namespace qbo_vision;
    auto now = this->now();
    const auto f = faceInput(*face);
    if (f.track_id != active_track_ || f.face_id != active_face_ ||
            f.stamp != last_face_stamp_ || !recognition_pair_valid(imageInput(*image), f, now.nanoseconds())) {
        ++pair_rejections_;
        return;
    }
    ++pairs_accepted_;
    if (input_audit_only_) return;
    if (embedding_audit_only_ && !model_loaded_) return;
    if (!embedding_audit_only_ && (!privateStorageReady() || !model_loaded_)) {
        qbo_msgs::msg::FaceRecognitionResult result;
        result.header = face->header;
        result.face_id = face->face_id;
        result.known = false;
        result.name = "unknown";
        result.similarity = 0.0;
        result.distance = face->distance;
        result.quality = face->quality;
        result_pub_->publish(result);
        return;
    }
    if (face->face_size < 80 || face->quality < min_quality_threshold_) return;
    ++extraction_eligible_;
    const auto attempt_start = std::chrono::steady_clock::now();
    if (embedding_audit_only_) {
        // Benchmark cap only; do not change production recognition cadence.
        if (last_audit_attempt_ != std::chrono::steady_clock::time_point{} &&
                attempt_start-last_audit_attempt_ < std::chrono::milliseconds(200)) {
            ++audit_rate_skips_;
            return;
        }
        last_audit_attempt_ = attempt_start;
    } else {
        for (auto it = recognition_cache_.begin(); it != recognition_cache_.end(); ) {
            if ((now - it->second).seconds() > 10.0) it = recognition_cache_.erase(it);
            else ++it;
        }

        // Check if this face was recently processed
        auto it = recognition_cache_.find(face->face_id);
        if(it != recognition_cache_.end())
        {
            double elapsed = (now - it->second).seconds();
            if(elapsed < recognition_cache_time_)
            {
                RCLCPP_DEBUG(this->get_logger(),
                    "Skipping face_id=%u (cached %.1fs ago, threshold=%.1fs)",
                    face->face_id, elapsed, recognition_cache_time_);
                return;
            }
            else
            {
                RCLCPP_DEBUG(this->get_logger(),
                    "Reprocessing face_id=%u (cached %.1fs ago > %.1fs threshold)",
                    face->face_id, elapsed, recognition_cache_time_);
            }
        }

        // Global rate limiting (only applied after all other checks pass)
        if((now - last_recognition_time_).seconds() < 0.2)
        {
            RCLCPP_DEBUG(this->get_logger(),
                "Global rate limit: %.3fs since last recognition",
                (now - last_recognition_time_).seconds());
            return;
        }

    }
    cv::Mat embedding;
    SFaceSample timing;
    using Clock = std::chrono::steady_clock;
    const auto ms = [](Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b-a).count();
    };
    const auto extraction_start = Clock::now();
    ++inference_attempts_;
    try {
        auto cv_ptr = cv_bridge::toCvCopy(image, "bgr8");
        const auto &frame = cv_ptr->image;
        if (frame.empty() || frame.type() != CV_8UC3 ||
                frame.cols != static_cast<int>(image->width) ||
                frame.rows != static_cast<int>(image->height)) {
            ++inference_errors_;
            return;
        }
        cv::Mat face_box(1, 15, CV_32F);
        face_box.at<float>(0) = face->x;
        face_box.at<float>(1) = face->y;
        face_box.at<float>(2) = face->width;
        face_box.at<float>(3) = face->height;
        for (int i = 0; i < 10; ++i) face_box.at<float>(4+i) = face->landmarks[i];
        face_box.at<float>(14) = face->detector_score;
        cv::Mat aligned_face;
        const auto align_start = Clock::now();
        timing.convert_ms = ms(extraction_start, align_start);
        recognizer_->alignCrop(frame, face_box, aligned_face);
        const auto feature_start = Clock::now();
        timing.align_ms = ms(align_start, feature_start);
        if (!valid_sface_crop(aligned_face)) {
            ++invalid_crops_;
            ++inference_errors_;
            return;
        }
        recognizer_->feature(aligned_face, embedding);
        // SFace may return storage owned by the DNN; own the accepted vector
        // before any subsequent inference (including enrollment samples).
        const auto feature_end = Clock::now();
        timing.feature_ms = ms(feature_start, feature_end);
        if (!valid_sface_embedding(embedding)) {
            ++invalid_embeddings_;
            ++inference_errors_;
            return;
        }
        embedding = embedding.clone();
    } catch (const std::exception &) {
        ++inference_errors_;
        RCLCPP_WARN(get_logger(), "Recognition input conversion or inference failed");
        return;
    }
    timing.total_ms = ms(extraction_start, Clock::now());
    const auto finished = this->now().nanoseconds();
    timing.age_ms = (finished - f.stamp) / 1e6;
    if (!sface_timing_.add(timing)) {
        ++inference_errors_;
        return;
    }
    if (!recognition_fresh(f.stamp, finished)) {
        ++stale_extractions_;
        ++pair_rejections_;
        return;
    }
    ++usable_embeddings_;
    if (embedding_audit_only_) return; // discard; no match, enrollment or identity publication

    if(enroll_mode_)
    {
        // Check if enough time has passed since last sample
        if(enroll_samples_ > 0)
        {
            double elapsed_since_last_sample = (now - last_enrollment_sample_time_).seconds();
            if(elapsed_since_last_sample < enrollment_sample_interval_)
            {
                // Too soon, wait before capturing next sample
                double remaining = enrollment_sample_interval_ - elapsed_since_last_sample;
                int countdown = static_cast<int>(std::ceil(remaining));
                
                // Only publish when countdown value changes (once per second)
                if(countdown != last_countdown_value_)
                {
                    last_countdown_value_ = countdown;
                    
                    qbo_msgs::msg::EnrollmentProgress wait_msg;
                    wait_msg.person_name = enroll_name_;
                    wait_msg.current_sample = enroll_samples_;
                    wait_msg.target_samples = enroll_target_samples_;
                    wait_msg.current_quality = 0.0f;
                    
                    float avg_quality = 0.0f;
                    for(float q : enroll_qualities_)
                        avg_quality += q;
                    if(!enroll_qualities_.empty())
                        avg_quality /= enroll_qualities_.size();
                    
                    wait_msg.average_quality = avg_quality;
                    wait_msg.diversity_score = 0.0f;
                    wait_msg.status = "countdown";
                    
                    // Countdown message with number emoji
                    char wait_buffer[256];
                    std::string emoji;
                    if(countdown == 5) emoji = "5️⃣";
                    else if(countdown == 4) emoji = "4️⃣";
                    else if(countdown == 3) emoji = "3️⃣";
                    else if(countdown == 2) emoji = "2️⃣";
                    else if(countdown == 1) emoji = "1️⃣";
                    else emoji = "⏳";
                    
                    snprintf(wait_buffer, sizeof(wait_buffer),
                        "Ready in %d...",
                        countdown);
                    wait_msg.feedback_message = wait_buffer;
                    
                    // Keep the guidance from last sample
                    int progress_pct = (enroll_samples_ * 100) / enroll_target_samples_;
                    if(progress_pct < 30)
                        wait_msg.guidance = "💡 Turn your head slightly LEFT";
                    else if(progress_pct < 50)
                        wait_msg.guidance = "💡 Turn your head slightly RIGHT";
                    else if(progress_pct < 70)
                        wait_msg.guidance = "💡 Tilt your head slightly UP";
                    else if(progress_pct < 90)
                        wait_msg.guidance = "💡 Tilt your head slightly DOWN";
                    else
                        wait_msg.guidance = "💡 Almost done! One more varied angle";
                    
                    wait_msg.quality_level = "GOOD";
                    wait_msg.emoji = emoji;
                    enrollment_progress_pub_->publish(wait_msg);
                    
                    RCLCPP_INFO(this->get_logger(),
                        "%s seconds remaining before next capture",
                        emoji.c_str());
                }
                
                return;  // Skip processing until interval has passed
            }
            else
            {
                // Reset countdown for next cycle
                last_countdown_value_ = -1;
            }
        }
        
        // Check quality before accepting sample
        float quality = face->quality;
        std::string quality_str;
        std::string quality_emoji;

        if(quality > 0.95)
        {
            quality_str = "EXCELLENT";
            quality_emoji = "✅";
        }
        else if(quality > 0.85)
        {
            quality_str = "GOOD";
            quality_emoji = "👍";
        }
        else if(quality > 0.7)
        {
            quality_str = "ACCEPTABLE";
            quality_emoji = "⚠️";
        }
        else
        {
            // Quality too low, reject sample
            RCLCPP_WARN(
                this->get_logger(),
                "❌ Sample rejected: quality too low (%.3f) - Please face the camera directly",
                quality);

            qbo_msgs::msg::EnrollmentProgress progress_msg;
            progress_msg.person_name = enroll_name_;
            progress_msg.current_sample = enroll_samples_;
            progress_msg.target_samples = enroll_target_samples_;
            progress_msg.current_quality = quality;
            progress_msg.average_quality = 0.0f;
            progress_msg.diversity_score = 0.0f;
            progress_msg.status = "rejected";
            progress_msg.feedback_message = "Sample rejected: quality too low";
            progress_msg.guidance = "Face the camera directly and ensure good lighting";
            progress_msg.quality_level = "LOW";
            progress_msg.emoji = "❌";
            enrollment_progress_pub_->publish(progress_msg);
            return;
        }

        // Calculate diversity with existing samples
        float min_similarity = 1.0f;
        std::string diversity_feedback;

        if(!enroll_embeddings_.empty())
        {
            min_similarity = calculateMinSimilarity(embedding, enroll_embeddings_);

            if(min_similarity > 0.95)
            {
                // Too similar to existing samples
                RCLCPP_WARN(
                    this->get_logger(),
                    "⚠️  Sample too similar to previous ones (%.3f) - Try a different angle!",
                    min_similarity);

                float avg_quality = 0.0f;
                for(float q : enroll_qualities_)
                    avg_quality += q;
                if(!enroll_qualities_.empty())
                    avg_quality /= enroll_qualities_.size();

                qbo_msgs::msg::EnrollmentProgress progress_msg;
                progress_msg.person_name = enroll_name_;
                progress_msg.current_sample = enroll_samples_;
                progress_msg.target_samples = enroll_target_samples_;
                progress_msg.current_quality = quality;
                progress_msg.average_quality = avg_quality;
                progress_msg.diversity_score = 1.0f - min_similarity;
                progress_msg.status = "rejected";
                progress_msg.feedback_message = "Sample too similar to previous ones";
                progress_msg.guidance = "Move your head to a different position";
                progress_msg.quality_level = quality_str;
                progress_msg.emoji = "⚠️";
                enrollment_progress_pub_->publish(progress_msg);
                return;
            }
            else if(min_similarity > 0.85)
            {
                diversity_feedback = "Similar angle - vary more";
            }
            else
            {
                diversity_feedback = "Good diversity! ✓";
            }
        }
        else
        {
            diversity_feedback = "First sample captured";
        }

        // Accept the sample
        enroll_embeddings_.push_back(embedding.clone());
        enroll_qualities_.push_back(quality);
        enroll_samples_++;
        last_enrollment_sample_time_ = now;  // Record time of this sample

        // Calculate average quality
        float avg_quality = 0.0f;
        for(float q : enroll_qualities_)
            avg_quality += q;
        avg_quality /= enroll_qualities_.size();

        // Provide feedback
        RCLCPP_INFO(
            this->get_logger(),
            "%s Sample %d/%d captured | Quality: %s %.3f | Diversity: %s | Avg: %.3f",
            quality_emoji.c_str(),
            enroll_samples_,
            enroll_target_samples_,
            quality_str.c_str(),
            quality,
            diversity_feedback.c_str(),
            avg_quality);

        // Publish detailed progress with structured message
        qbo_msgs::msg::EnrollmentProgress progress_msg;
        progress_msg.person_name = enroll_name_;
        progress_msg.current_sample = enroll_samples_;
        progress_msg.target_samples = enroll_target_samples_;
        progress_msg.current_quality = quality;
        progress_msg.average_quality = avg_quality;
        progress_msg.diversity_score = enroll_embeddings_.size() > 1 ? (1.0f - min_similarity) : 0.0f;
        progress_msg.status = "capturing";

        char buffer[256];
        snprintf(buffer, sizeof(buffer),
            "Sample %d/%d captured | Quality: %s (%.2f) | %s",
            enroll_samples_,
            enroll_target_samples_,
            quality_str.c_str(),
            quality,
            diversity_feedback.c_str());
        progress_msg.feedback_message = buffer;
        progress_msg.quality_level = quality_str;
        progress_msg.emoji = quality_emoji;

        enrollment_progress_pub_->publish(progress_msg);

        // Provide guidance for next sample
        if(enroll_samples_ < enroll_target_samples_)
        {
            int remaining = enroll_target_samples_ - enroll_samples_;
            std::string guidance;

            // Suggest specific movements based on progress
            int progress_pct = (enroll_samples_ * 100) / enroll_target_samples_;

            if(progress_pct < 30)
                guidance = "💡 Turn your head slightly LEFT";
            else if(progress_pct < 50)
                guidance = "💡 Turn your head slightly RIGHT";
            else if(progress_pct < 70)
                guidance = "💡 Tilt your head slightly UP";
            else if(progress_pct < 90)
                guidance = "💡 Tilt your head slightly DOWN";
            else
                guidance = "💡 Almost done! One more varied angle";

            RCLCPP_INFO(this->get_logger(),
                "%s (%d more needed)",
                guidance.c_str(), remaining);

            // Publish guidance as separate message
            qbo_msgs::msg::EnrollmentProgress guidance_msg;
            guidance_msg.person_name = enroll_name_;
            guidance_msg.current_sample = enroll_samples_;
            guidance_msg.target_samples = enroll_target_samples_;
            guidance_msg.current_quality = quality;
            guidance_msg.average_quality = avg_quality;
            guidance_msg.diversity_score = enroll_embeddings_.size() > 1 ? (1.0f - min_similarity) : 0.0f;
            guidance_msg.status = "capturing";
            guidance_msg.feedback_message = "Continue capturing...";
            guidance_msg.guidance = guidance;
            guidance_msg.quality_level = quality_str;
            guidance_msg.emoji = "💡";
            enrollment_progress_pub_->publish(guidance_msg);
        }

        // Check if enrollment is complete
        if(enroll_samples_ >= enroll_target_samples_)
        {
            // Calculate final statistics
            float final_avg_quality = 0.0f;
            for(float q : enroll_qualities_)
                final_avg_quality += q;
            final_avg_quality /= enroll_qualities_.size();

            float avg_similarity = calculateAverageSimilarity(enroll_embeddings_);

            RCLCPP_INFO(this->get_logger(),
                "📊 Enrollment statistics: Avg Quality=%.3f, Avg Diversity=%.3f",
                final_avg_quality, 1.0f - avg_similarity);

            // Save embeddings to disk
            if(database_.savePerson(enroll_name_, enroll_embeddings_, db_path_, this->get_logger()))
            {
                qbo_msgs::msg::EnrollmentProgress success_msg;
                success_msg.person_name = enroll_name_;
                success_msg.current_sample = enroll_samples_;
                success_msg.target_samples = enroll_target_samples_;
                success_msg.current_quality = final_avg_quality;
                success_msg.average_quality = final_avg_quality;
                success_msg.diversity_score = 1.0f - avg_similarity;
                success_msg.status = "completed";

                char success_buffer[256];
                snprintf(success_buffer, sizeof(success_buffer),
                    "Enrollment completed! %d samples captured with %.0f%% average quality",
                    enroll_samples_,
                    final_avg_quality * 100.0f);
                success_msg.feedback_message = success_buffer;
                success_msg.guidance = "Enrollment successful. Ready for recognition!";
                success_msg.quality_level = "EXCELLENT";
                success_msg.emoji = "✅";
                enrollment_progress_pub_->publish(success_msg);

                RCLCPP_INFO(
                    this->get_logger(),
                    "Enrollment completed (%d samples, avg quality: %.3f)",
                    enroll_samples_,
                    final_avg_quality);
            }
            else
            {
                qbo_msgs::msg::EnrollmentProgress error_msg;
                error_msg.person_name = enroll_name_;
                error_msg.current_sample = enroll_samples_;
                error_msg.target_samples = enroll_target_samples_;
                error_msg.current_quality = final_avg_quality;
                error_msg.average_quality = final_avg_quality;
                error_msg.diversity_score = 1.0f - avg_similarity;
                error_msg.status = "error";
                error_msg.feedback_message = "Failed to save enrollment data";
                error_msg.guidance = "Please try again";
                error_msg.quality_level = "LOW";
                error_msg.emoji = "❌";
                enrollment_progress_pub_->publish(error_msg);

                RCLCPP_ERROR(
                    this->get_logger(),
                    "Failed to save private enrollment");
                storage_ready_ = database_.load(db_path_, get_logger());
                identity_history_.clear();
                recognition_cache_.clear();
            }

            enroll_mode_ = false;
            enroll_embeddings_.clear();
            enroll_qualities_.clear();
        }

        return;
    }

    // Update timers now that we're actually doing recognition
    last_recognition_time_ = now;
    recognition_cache_[face->face_id] = now;

    RCLCPP_DEBUG(this->get_logger(),
        "Processing recognition for face_id=%u",
        face->face_id);

    // Match against database
    auto match = database_.match(embedding);
    std::string name = match.first;
    float similarity = match.second;

    // Log detailed matching info to help diagnose multi-person recognition
    RCLCPP_INFO(this->get_logger(),
        "Match result: similarity=%.4f, quality=%.4f, threshold=%.2f", similarity, face->quality, min_similarity_threshold_);

    // Update statistics
    total_recognitions_++;
    current_face_name_ = name;
    current_face_similarity_ = similarity;

    auto & history = identity_history_[face->face_id];

    history.push_back(name);

    if(history.size() > static_cast<size_t>(identity_window_))
        history.pop_front();

    RCLCPP_DEBUG(this->get_logger(),
        "Matching result: similarity=%.3f, history_size=%zu", similarity, history.size());

    // Publish result
    qbo_msgs::msg::FaceRecognitionResult result;

    result.header = face->header;
    result.face_id = face->face_id;

    // Require both good similarity AND good quality to accept recognition
    // Also require minimum samples in history for stable identification
    if(name != "unknown" && similarity > min_similarity_threshold_ &&
       face->quality >= min_quality_threshold_ &&
       history.size() >= static_cast<size_t>(min_samples_for_publication_))
    {
        result.name = majorityVote(history);
        result.known = result.name != "unknown";
        result.similarity = similarity;

        // Track last positive recognition
        if (result.known) {
            successful_recognitions_++;
            last_positive_recognition_[result.name] = now;
        }

        RCLCPP_INFO(this->get_logger(),
            "Identity vote: similarity=%.4f, quality=%.4f, samples=%zu/%d", similarity, face->quality,
            history.size(), identity_window_);
    }
    else
    {
        result.known = false;
        result.name = "unknown";
        result.similarity = similarity;

        // Detailed rejection reason
        std::string reason;
        if(similarity <= min_similarity_threshold_)
            reason = "similarity too low (" + std::to_string(similarity) + " <= " + std::to_string(min_similarity_threshold_) + ")";
        else if(face->quality < min_quality_threshold_)
            reason = "quality too low (" + std::to_string(face->quality) + " < " + std::to_string(min_quality_threshold_) + ")";
        else if(history.size() < static_cast<size_t>(min_samples_for_publication_))
            reason = "not enough samples (" + std::to_string(history.size()) + " < " + std::to_string(min_samples_for_publication_) + ")";

        RCLCPP_INFO(this->get_logger(),
            "Unknown: reason=%s", reason.c_str());
    }

    result.distance = face->distance;
    result.quality = face->quality;

    result_pub_->publish(result);

    // Update diagnostics
    diagnostic_updater_.force_update();
}

void FaceRecognitionNode::startEnrollCallback(
    const std::shared_ptr<qbo_msgs::srv::StartEnrollPerson::Request> req,
    std::shared_ptr<qbo_msgs::srv::StartEnrollPerson::Response> res)
{
    if(auditOnly() || !privateStorageReady() || !qbo_private::identity(req->name))
    {
        res->success = false;
        RCLCPP_ERROR(this->get_logger(), "Private storage unavailable or identity invalid");
        return;
    }

    if (!model_loaded_) { res->success = false; return; }
    enroll_mode_ = true;
    enroll_name_ = req->name;
    enroll_samples_ = 0;
    enroll_embeddings_.clear();
    enroll_qualities_.clear();
    last_enrollment_sample_time_ = this->now();  // Initialize enrollment timer
    last_countdown_value_ = -1;  // Reset countdown

    res->success = true;

    // Publish enrollment start message
    qbo_msgs::msg::EnrollmentProgress progress_msg;
    progress_msg.person_name = enroll_name_;
    progress_msg.current_sample = 0;
    progress_msg.target_samples = enroll_target_samples_;
    progress_msg.current_quality = 0.0f;
    progress_msg.average_quality = 0.0f;
    progress_msg.diversity_score = 0.0f;
    progress_msg.status = "started";
    progress_msg.feedback_message = "Enrollment started. Please look at the camera.";
    progress_msg.guidance = "Move your head slowly (left/right/up/down) to capture different angles";
    progress_msg.quality_level = "GOOD";
    progress_msg.emoji = "🎬";
    enrollment_progress_pub_->publish(progress_msg);

    RCLCPP_INFO(
        this->get_logger(),
        "Starting explicit enrollment (target: %d samples)",
        enroll_target_samples_);

    RCLCPP_INFO(
        this->get_logger(),
        "💡 TIPS: Move your head slowly (left/right/up/down) to capture different angles");
}

void FaceRecognitionNode::listPersonsCallback(
    const std::shared_ptr<qbo_msgs::srv::ListPersons::Request> /*req*/,
    std::shared_ptr<qbo_msgs::srv::ListPersons::Response> res)
{
    if (!auditOnly() && privateStorageReady()) res->names = database_.getPersonNames();
    else res->names.clear();

    RCLCPP_INFO(this->get_logger(), "Listed %zu persons in database", res->names.size());
}

void FaceRecognitionNode::removePersonCallback(
    const std::shared_ptr<qbo_msgs::srv::RemovePerson::Request> req,
    std::shared_ptr<qbo_msgs::srv::RemovePerson::Response> res)
{
    if(auditOnly() || !privateStorageReady() || !qbo_private::identity(req->name))
    {
        res->success = false;
        RCLCPP_ERROR(this->get_logger(), "Private storage unavailable or identity invalid");
        return;
    }

    // Check if currently in enrollment mode for this person
    if(enroll_mode_ && enroll_name_ == req->name)
    {
        RCLCPP_WARN(this->get_logger(), 
            "Cannot remove identity during enrollment");
        res->success = false;
        return;
    }

    // Remove person from database
    if(database_.removePerson(req->name, db_path_, this->get_logger()))
    {
        res->success = true;

        // Clear identity history for all faces that were recognized as this person
        for(auto & entry : identity_history_)
        {
            auto & history = entry.second;
            // Remove all occurrences of this person from history
            history.erase(
                std::remove(history.begin(), history.end(), req->name),
                history.end());
        }

        // Remove from last positive recognition map
        last_positive_recognition_.erase(req->name);

        RCLCPP_INFO(this->get_logger(), 
            "Private identity removed");
    }
    else
    {
        res->success = false;
        RCLCPP_ERROR(this->get_logger(), 
            "Private identity removal failed or cleanup incomplete");
        storage_ready_ = database_.load(db_path_, get_logger());
        identity_history_.clear();
        recognition_cache_.clear();
    }
}

void FaceRecognitionNode::diagnosticCallback(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
    stat.add("Input audit only", input_audit_only_ ? "Yes" : "No");
    stat.add("Embedding audit only", embedding_audit_only_ ? "Yes" : "No");
    stat.add("SFace model loaded", model_loaded_ ? "Yes" : "No");
    stat.add("Model load ms", model_load_ms_);
    stat.add("Extraction eligible", std::to_string(extraction_eligible_));
    stat.add("Audit rate skips", std::to_string(audit_rate_skips_));
    stat.add("Invalid crops", std::to_string(invalid_crops_));
    stat.add("Invalid embeddings", std::to_string(invalid_embeddings_));
    stat.add("Stale extractions", std::to_string(stale_extractions_));
    stat.add("Usable embeddings", std::to_string(usable_embeddings_));
    stat.add("Timing valid extractions", std::to_string(sface_timing_.count()));
    stat.add("Timing warmup", std::to_string(qbo_vision::SFaceTiming::warmup));
    stat.add("Timing window samples", std::to_string(sface_timing_.size()));
    stat.add("First valid extraction ms", sface_timing_.first_ms());
    const std::array<std::string, 5> names{"Convert", "Align", "Feature", "Total", "Source age"};
    for (std::size_t i = 0; i < names.size(); ++i) {
        const auto summary = sface_timing_.summary(i);
        stat.add(names[i] + " mean ms", summary.mean);
        stat.add(names[i] + " median ms", summary.median);
        stat.add(names[i] + " p95 ms", summary.p95);
        stat.add(names[i] + " max ms", summary.maximum);
    }
    stat.add("Images received", std::to_string(images_received_));
    stat.add("Images rejected", std::to_string(image_rejections_));
    stat.add("Observations received", std::to_string(observations_received_));
    stat.add("Observations rejected", std::to_string(observation_rejections_));
    stat.add("KCF only", std::to_string(kcf_only_));
    stat.add("Idle observations", std::to_string(idle_observations_));
    stat.add("Pairs rejected", std::to_string(pair_rejections_));
    stat.add("Pairs accepted", std::to_string(pairs_accepted_));
    stat.add("Pending replaced", std::to_string(pending_replaced_));
    stat.add("Input resets", std::to_string(input_resets_));
    stat.add("Input timeouts", std::to_string(input_timeouts_));
    stat.add("Inference attempts", std::to_string(inference_attempts_));
    stat.add("Inference errors", std::to_string(inference_errors_));
    stat.add("Buffered images", std::to_string(input_buffer_.images()));
    stat.add("Pending observation", input_buffer_.pending() ? "Yes" : "No");
    if (input_audit_only_) {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Input audit only; inference disabled");
        return;
    }

    // Check model status
    if(!model_loaded_)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "SFace model not loaded");
        return;
    }

    if (embedding_audit_only_) {
        stat.summary(inference_errors_ ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
            diagnostic_msgs::msg::DiagnosticStatus::OK,
            "Embedding audit only; identity and storage disabled");
        return;
    }
    const bool ready = privateStorageReady();
    stat.add("Private storage ready", ready ? "Yes" : "No");
    if (!ready)
    {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Private face storage unavailable");
        return;
    }
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Face recognition operational");
    const auto count = database_.getPersonNames().size();
    stat.add("Database present", count ? "Yes" : "No");
    stat.add("Registered persons", static_cast<int>(count));
    stat.add("Total embeddings", static_cast<int>(database_.embeddingCount()));

    // Current face detection status
    auto time_since_last_face = (this->now() - last_face_seen_).seconds();
    if(current_face_present_ && time_since_last_face < 0.5)
    {
        stat.add("Face present", "Yes");
        stat.add("Recognition score", current_face_similarity_);
        stat.add("Match above threshold", current_face_similarity_ > min_similarity_threshold_ ? "Yes" : "No");
    }
    else
    {
        stat.add("Face present", "No");
        stat.add("Time since last face", std::to_string(static_cast<int>(time_since_last_face)) + "s");
    }

    // Enrollment status
    if(enroll_mode_)
    {
        stat.add("Enrollment active", "Yes");
        stat.add("Samples collected", std::to_string(enroll_samples_) + "/" + std::to_string(enroll_target_samples_));
    }
    else
    {
        stat.add("Enrollment active", "No");
    }

    // Recognition statistics
    stat.add("Total recognitions", total_recognitions_);
    stat.add("Successful recognitions", successful_recognitions_);
    if(total_recognitions_ > 0)
    {
        float success_rate = 100.0f * static_cast<float>(successful_recognitions_) / static_cast<float>(total_recognitions_);
        stat.add("Success rate", std::to_string(static_cast<int>(success_rate)) + "%");
    }
    else
    {
        stat.add("Success rate", "N/A");
    }

    // Configuration
    stat.add("Recognition cache time", std::to_string(recognition_cache_time_) + "s");
    stat.add("Identity smoothing window", identity_window_);
    stat.add("Min quality threshold", min_quality_threshold_);
    stat.add("Min similarity threshold", min_similarity_threshold_);
    stat.add("Min samples for publication", min_samples_for_publication_);
}

std::string majorityVote(const std::deque<std::string> & history)
{
    std::unordered_map<std::string,int> count;

    for(auto & name : history)
        count[name]++;

    int best = 0;
    std::string best_name = "unknown";

    for(auto & p : count)
    {
        if(p.second > best)
        {
            best = p.second;
            best_name = p.first;
        }
    }

    return best_name;
}

float FaceRecognitionNode::calculateMinSimilarity(
    const cv::Mat & new_embedding, 
    const std::vector<cv::Mat> & existing)
{
    float min_sim = 1.0f;

    for(const auto & emb : existing)
    {
        float sim = new_embedding.dot(emb) / (cv::norm(new_embedding) * cv::norm(emb));
        if(sim < min_sim)
            min_sim = sim;
    }

    return min_sim;
}

float FaceRecognitionNode::calculateAverageSimilarity(const std::vector<cv::Mat> & embeddings)
{
    if(embeddings.size() < 2)
        return 0.0f;

    float total_sim = 0.0f;
    int count = 0;

    for(size_t i = 0; i < embeddings.size(); ++i)
    {
        for(size_t j = i + 1; j < embeddings.size(); ++j)
        {
            float sim = embeddings[i].dot(embeddings[j]) / 
                       (cv::norm(embeddings[i]) * cv::norm(embeddings[j]));
            total_sim += sim;
            count++;
        }
    }

    return (count > 0) ? (total_sim / count) : 0.0f;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<FaceRecognitionNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
