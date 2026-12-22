#include "qbo_arduqbo/controllers/mouth_controller.hpp"
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <stdexcept>

MouthController::MouthController(std::shared_ptr<QboDuinoDriver> driver, const rclcpp::NodeOptions & options, std::shared_ptr<HeadCoordinator> head)
: Node("mouth_ctrl", "qbo_arduqbo", options), driver_(driver), head_(head), updater_(
        this->get_node_base_interface(),
        this->get_node_clock_interface(),
        this->get_node_logging_interface(),
        this->get_node_parameters_interface(),
        this->get_node_timers_interface(),
        this->get_node_topics_interface(),
        1.0)
{
    // Lecture des paramètres
    this->get_parameter("topic", topic_);
    this->get_parameter("rate", rate_);
    if (!std::isfinite(rate_) || rate_<=0) throw std::invalid_argument("Invalid head controller rate");
    if (qboHead::digital(driver_->headVersion()) && !head_) throw std::invalid_argument("V3 requires shared coordinator");

    mouth_sub_ = this->create_subscription<qbo_msgs::msg::Mouth>(
        topic_, 10,
        std::bind(&MouthController::setMouth, this, std::placeholders::_1));

    test_leds_srv_ = this->create_service<qbo_msgs::srv::TestLeds>(
        this->get_name() + std::string("/test_leds"),
        std::bind(&MouthController::testMouthLedsCallback, this, std::placeholders::_1, std::placeholders::_2)
    );
    if (head_) {
        using std::placeholders::_1;
        using std::placeholders::_2;
        arm_srv_=create_service<qbo_msgs::srv::SetMouthAnimation>(
            "mouth_ctrl/set_mouth_animation", std::bind(&MouthController::armCallback,this,_1,_2));
        alias_srv_=create_service<qbo_msgs::srv::SetMouthAnimation>(
            "audio_ctrl/set_mouth_animation", std::bind(&MouthController::armCallback,this,_1,_2));
        session_srv_=create_service<qbo_msgs::srv::MouthAnimationFrame>(
            "mouth_ctrl/animation_frame",
            [this](const std::shared_ptr<qbo_msgs::srv::MouthAnimationFrame::Request> req,
                   std::shared_ptr<qbo_msgs::srv::MouthAnimationFrame::Response> res) {
                res->code=head_->session(req->operation,req->session_id,req->stamp_ns,req->level);
                res->success=res->code==1;
            });
        level_sub_=create_subscription<std_msgs::msg::UInt8>(
            "mouth_ctrl/animation_level", rclcpp::QoS(1).best_effort(),
            [this](std_msgs::msg::UInt8::ConstSharedPtr msg) { head_->level(msg->data); });
    }
    // 🔍 Diagnostic setup
    updater_.setHardwareID("Qboard_5");
    updater_.add("Mouth Status", this, &MouthController::produceDiagnostics);

    RCLCPP_INFO(this->get_logger(), "✅ MouthController initialized with:\n"
                                "       - Rate: %.2f Hz\n"
                                "       - Command topic: %s",
            rate_, topic_.c_str());
}

void MouthController::setMouth(const qbo_msgs::msg::Mouth::SharedPtr msg)
{
    if (msg->mouth_image.size()!=20) {
        if (head_) head_->invalidMouth();
        else { legacy_.command="mask"; legacy_.code=qboHead::INVALID_ARGUMENT; ++legacy_.failures; }
        RCLCPP_WARN(get_logger(),"Mouth message must contain 20 elements");
        return;
    }
    uint32_t mask=0;
    for (unsigned i=0;i<20;++i) if (msg->mouth_image[i]) mask|=1UL<<(23-i);
    int code;
    if (head_) code=head_->mouth(mask);
    else {
        legacy_.command="mask"; legacy_.requested=mask;
        code=driver_->setMouth(mask>>16,mask>>8,mask);
        legacy_.code=code; if (code!=1) ++legacy_.failures;
        if (code==1) legacy_.acknowledged=mask;
    }
    if (code!=1) RCLCPP_WARN(get_logger(),"Mouth command rejected/failed: %d",code);
}

void MouthController::testMouthLedsCallback(
    const std::shared_ptr<qbo_msgs::srv::TestLeds::Request>,
    std::shared_ptr<qbo_msgs::srv::TestLeds::Response> res)
{
    uint64_t sequence=0;
    int code=head_?head_->test(false, &sequence):driver_->testMouth();
    if (!head_) { legacy_.command="test"; legacy_.code=code; if (code!=1) ++legacy_.failures; }
    res->success=code==1;
    res->message=code==1?(head_?"Mouth test accepted (asynchronous)":"Mouth test acknowledged (V2)"):
        "Mouth test rejected/failed: "+std::to_string(code);
    if (head_ && res->success) res->message+="; sequence="+std::to_string(sequence);
}

void MouthController::armCallback(
    const std::shared_ptr<qbo_msgs::srv::SetMouthAnimation::Request> req,
    std::shared_ptr<qbo_msgs::srv::SetMouthAnimation::Response> res)
{
    int code=head_->arm(req->enable);
    res->success=code==1;
    res->message=code==1?"Animation command acknowledged":"Animation rejected/failed: "+std::to_string(code);
}

void MouthController::produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
    using D=diagnostic_msgs::msg::DiagnosticStatus;
    auto v=head_?head_->view():qboHead::View{};
    const auto& a=head_?v.mouth:legacy_;
    bool fault=a.code<0 || a.test==qboHead::TestState::Unconfirmed;
    bool expired=v.fresh && v.sample.status.has(qboHead::EXPIRED);
    stat.summary(fault || expired || (head_ && !v.fresh)?D::WARN:D::OK,
        fault?(std::string(a.command)=="test"?"Mouth controller test failed":"Mouth controller command failed"):
        expired?"Mouth animation watchdog expired":
        head_ && !v.fresh?"Mouth feedback unavailable":"Mouth controller operational");
    stat.add("Mode",v.mode());
    stat.add("Feedback",head_?(v.fresh?"Firmware sample":"Unavailable"):"ACK only (V2)");
    stat.add("Requested mask",a.requested);
    stat.add("Acknowledged mask",a.acknowledged);
    stat.add("Manual mask",v.fresh?std::to_string(v.sample.status.manual_mask):"N/A");
    stat.add("Active mask",v.fresh?std::to_string(v.sample.status.active_mask):"N/A");
    stat.add("Requested mask confirmed",v.fresh && a.requested>=0 && a.requested==a.acknowledged &&
        v.sample.received>=a.value_ack_at && !v.sample.status.has(qboHead::MOUTH_TEST) &&
        !v.sample.status.has(qboHead::ARMED) &&
        v.sample.status.active_mask==static_cast<uint32_t>(a.requested)?"True":"False");
    stat.add("Test state",head_?qboHead::testName(a.test):"Not observable (V2)");
    stat.add("Test sequence",head_?std::to_string(a.test_sequence):"N/A");
    stat.add("Test active",v.fresh?(v.sample.status.has(qboHead::MOUTH_TEST)?"True":"False"):"N/A");
    stat.add("Accepted command sequence",head_?std::to_string(a.accepted_sequence):"N/A");
    stat.add("Command observed",head_?(v.commandObserved(a)?"True":"False"):"N/A");
    stat.add("Last command",a.command);
    stat.add("Last command result",a.code);
    stat.add("Host command failures",a.failures);
    stat.add("Animation session",v.session_id);
    stat.add("Animation session rejections",v.session_rejections);
    stat.add("Animation lease",v.lease?"True":"False");
    stat.add("Animation armed",v.fresh?(v.sample.status.has(qboHead::ARMED)?"True":"False"):"N/A");
    stat.add("Animation fresh",v.fresh?(v.sample.status.has(qboHead::FRESH)?"True":"False"):"N/A");
    stat.add("Animation level",v.fresh?std::to_string(v.sample.status.level):"N/A");
    stat.add("Level age ms",v.fresh?std::to_string(v.sample.status.age_ms):"N/A");
    stat.add("Watchdog expired",v.fresh?(expired?"True":"False"):"N/A");
}
