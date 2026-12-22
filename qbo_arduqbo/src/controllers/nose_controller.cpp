#include "qbo_arduqbo/controllers/nose_controller.hpp"
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <stdexcept>

NoseController::NoseController(
    std::shared_ptr<QboDuinoDriver> driver,
    const rclcpp::NodeOptions & options, std::shared_ptr<HeadCoordinator> head)
    : Node("nose_ctrl", "qbo_arduqbo", options),
    driver_(driver), head_(head),
    updater_(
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

    nose_sub_ = this->create_subscription<qbo_msgs::msg::Nose>(
        topic_, 10,
        std::bind(&NoseController::setNose, this, std::placeholders::_1)
    );

    test_leds_srv_ = this->create_service<qbo_msgs::srv::TestLeds>(
        this->get_name() + std::string("/test_leds"),
        std::bind(&NoseController::testNoseLedsCallback, this, std::placeholders::_1, std::placeholders::_2)
    );

    // 🔍 Diagnostic setup
    updater_.setHardwareID("Qboard_5");
    updater_.add("Nose Status", this, &NoseController::produceDiagnostics);

    RCLCPP_INFO(this->get_logger(), "✅ NoseController initialized with:\n"
                                "       - Rate: %.2f Hz\n"
                                "       - Command topic: %s",
            rate_, topic_.c_str());
}

void NoseController::setNose(const qbo_msgs::msg::Nose::SharedPtr msg)
{
    int code;
    if (head_) code=head_->nose(msg->color);
    else {
        legacy_.command="color";
        legacy_.requested=msg->color;
        code=msg->color>7?qboHead::INVALID_ARGUMENT:driver_->setNose(msg->color);
        legacy_.code=code; if (code!=1) ++legacy_.failures;
        if (code==1) legacy_.acknowledged=msg->color;
    }
    if (code!=1) RCLCPP_WARN(get_logger(),"Nose command rejected/failed: %d",code);
}

void NoseController::testNoseLedsCallback(
    const std::shared_ptr<qbo_msgs::srv::TestLeds::Request>,
    std::shared_ptr<qbo_msgs::srv::TestLeds::Response> res)
{
    uint64_t sequence=0;
    int code=head_?head_->test(true, &sequence):driver_->testNose();
    if (!head_) { legacy_.command="test"; legacy_.code=code; if (code!=1) ++legacy_.failures; }
    res->success=code==1;
    res->message=code==1?(head_?"Nose test accepted (asynchronous)":"Nose test acknowledged (V2)"):
        "Nose test rejected/failed: "+std::to_string(code);
    if (head_ && res->success) res->message+="; sequence="+std::to_string(sequence);
}

void NoseController::produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
    using D=diagnostic_msgs::msg::DiagnosticStatus;
    static const std::array<std::string,8> names={"Off","Red","Blue","Purple","Green","Yellow","Magenta","White"};
    auto v=head_?head_->view():qboHead::View{};
    const auto& a=head_?v.nose:legacy_;
    bool fault=a.code<0 || a.test==qboHead::TestState::Unconfirmed;
    stat.summary(fault || (head_ && !v.fresh)?D::WARN:D::OK,
        fault?"Nose controller command/test failed":
        head_ && !v.fresh?"Nose feedback unavailable":"Nose controller operational");
    stat.add("color_code", v.fresh?std::to_string(v.sample.status.nose):"N/A");
    stat.add("color_name", v.fresh?names[v.sample.status.nose]:"N/A");
    stat.add("requested_color_code",a.requested);
    stat.add("acknowledged_color_code",a.acknowledged);
    stat.add("Feedback",head_?(v.fresh?"Firmware sample":"Unavailable"):"ACK only (V2)");
    stat.add("Last command",a.command);
    stat.add("Last command result",a.code);
    stat.add("Host command failures",a.failures);
    stat.add("Test state",head_?qboHead::testName(a.test):"Not observable (V2)");
    stat.add("Test sequence",head_?std::to_string(a.test_sequence):"N/A");
    stat.add("Test active",v.fresh?(v.sample.status.has(qboHead::NOSE_TEST)?"True":"False"):"N/A");
    stat.add("Accepted command sequence",head_?std::to_string(a.accepted_sequence):"N/A");
    stat.add("Command observed",head_?(v.commandObserved(a)?"True":"False"):"N/A");
    stat.add("Requested color confirmed",v.fresh && a.requested>=0 && a.requested==a.acknowledged &&
        v.sample.received>=a.value_ack_at && !v.sample.status.has(qboHead::NOSE_TEST) &&
        v.sample.status.nose==a.requested?"True":"False");
}
