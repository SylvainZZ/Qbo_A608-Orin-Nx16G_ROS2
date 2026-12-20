// sensor_controller.cpp (ROS2 / Humble)
#include "qbo_arduqbo/controllers/sensor_controller.hpp"

#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>
#include <chrono>

// NOTE: pas de namespace (aligné avec ImuController)

static inline double gp2d12_to_m(unsigned int raw)
{
  if (raw < 3) return -1.0;
  return (6787.0 / (static_cast<double>(raw) - 3.0)) - 4.0;
}

static inline double gp2d120_to_m(unsigned int raw)
{
  return (2914.0 / (static_cast<double>(raw) + 5.0)) - 1.0;
}

static inline double gp2y0a21yk_to_m(unsigned int raw)
{
  return (12343.85 * std::pow(static_cast<double>(raw), -1.15)) / 100.0;
}

SensorController::SensorController(std::shared_ptr<QboDuinoDriver> driver,
                                   const rclcpp::NodeOptions & options)
: rclcpp::Node("sens_ctrl", "qbo_arduqbo", options),
  driver_(std::move(driver)),
  updater_(this->get_node_base_interface(),
           this->get_node_clock_interface(),
           this->get_node_logging_interface(),
           this->get_node_parameters_interface(),
           this->get_node_timers_interface(),
           this->get_node_topics_interface(),
           1.0)
{
  // Declare top-level params with defaults (ROS2 style)
//   this->declare_parameter<double>("rate", rate_);
//   this->declare_parameter<std::string>("topic", base_topic_);

  // Load + setup
  loadParameters();
  setupPublishers();
  if (!snapshot_mode_) configureBoard();

  // Timer
  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / rate_)),
      std::bind(&SensorController::timerCallback, this));

  // 🔍 Diagnostic setup
  updater_.setHardwareID("Qboard_1");
  updater_.add("Sensors Status", this, &SensorController::diagnosticCallback);

  RCLCPP_INFO(this->get_logger(),
              "✅ SensorController initialized: rate=%.2f Hz, base_topic=%s, SRF10=%zu, ADC=%zu",
              rate_, base_topic_.c_str(), srf10_sensors_.size(), adc_sensors_.size());
}

void SensorController::loadParameters()
{
  // Fallbacks par défaut (comme IMU)
  if (!this->get_parameter("rate", rate_)) {
    rate_ = 15.0;
  }
  if (!this->get_parameter("topic", base_topic_)) {
    base_topic_ = "srf10_state";
  }

  if (!this->has_parameter("sensor_snapshot_v1")) this->declare_parameter<bool>("sensor_snapshot_v1", false);
  if (!this->has_parameter("sensor_snapshot_v2")) this->declare_parameter<bool>("sensor_snapshot_v2", false);
  snapshot_v2_ = this->get_parameter("sensor_snapshot_v2").as_bool();
  const bool v1 = this->get_parameter("sensor_snapshot_v1").as_bool();
  if (v1 && snapshot_v2_) throw std::invalid_argument("Choose one snapshot version");
  snapshot_mode_ = v1 || snapshot_v2_;
  if (!std::isfinite(rate_) || rate_ < 0.1 || rate_ > 50.0)
    throw std::invalid_argument("SensorController rate must be in [0.1,50] Hz");
  if (snapshot_mode_) rate_ = std::min(rate_, 5.0);

  // Découverte des capteurs
  auto listed = this->list_parameters({"sensors"}, 10);

  std::set<std::pair<std::string, std::string>> sensor_entries;
  for (const auto & full : listed.names) {
    const std::string prefix = "sensors.";
    if (full.rfind(prefix, 0) != 0) continue;
    auto rest = full.substr(prefix.size());
    auto first_dot = rest.find('.');
    if (first_dot == std::string::npos) continue;
    std::string group = rest.substr(0, first_dot);
    auto next = rest.substr(first_dot + 1);
    auto second_dot = next.find('.');
    if (second_dot == std::string::npos) continue;
    std::string name = next.substr(0, second_dot);
    sensor_entries.insert({group, name});
  }

  for (const auto & pair : sensor_entries) {
    const auto & group = pair.first;
    const auto & name  = pair.second;
    uint8_t group_id = (group == "front") ? 1 : 0;
    const std::string base = "sensors." + group + "." + name;

    createDistanceSensor(base, name, group_id);
  }
}


void SensorController::createDistanceSensor(const std::string & prefix,
                                            const std::string & name,
                                            uint8_t group)
{
  std::string type;      if (!this->get_parameter(prefix + ".type", type)) type = "srf10";
  int address_i = 0;     (void)this->get_parameter(prefix + ".address", address_i);
  std::string frame;     (void)this->get_parameter(prefix + ".frame_id", frame);
  std::string topic;     (void)this->get_parameter(prefix + ".topic", topic);
  bool pub_if_obs = false; (void)this->get_parameter(prefix + ".publish_if_obstacle", pub_if_obs);

  if (address_i <= 0) {
    RCLCPP_WARN(this->get_logger(), "You need to set a valid address for sensor '%s' (prefix=%s)",
                name.c_str(), prefix.c_str());
    return;
  }
  if (topic.empty()) topic = base_topic_ + "/" + name;

  DistanceSensor s;
  s.name = name;
  s.type = type;
  s.frame_id = frame;
  s.topic = topic;
  s.address = static_cast<uint8_t>(address_i);
  s.group = group;
  s.publish_if_obstacle = pub_if_obs;
  s.cloud.points.resize(1);
  s.cloud.header.frame_id = frame;

  if (type == "srf10" || type == "VL53L1X") {
    srf10_sensors_.emplace(s.address, s);
    autoupdate_groups_[s.address] = group;
  } else if (type == "gp2d12" || type == "gp2d120" || type == "GP2Y0A21YK") {
    adc_sensors_.emplace(s.address, s);
    adc_addresses_.push_back(s.address);
  } else {
    RCLCPP_WARN(this->get_logger(), "Unknown sensor type '%s' for '%s' — ignored", type.c_str(), name.c_str());
  }
}


void SensorController::setupPublishers()
{
  if (snapshot_mode_) {
    const char *names[] = {"front_left","front_right","rear_left","rear_right","floor"};
    for (size_t i=0;i<5;++i) {
      const std::string prefix=std::string("snapshot.")+names[i];
      auto param=[this,&prefix](const char *name,double value) {
        const auto key=prefix+"."+name;
        if (!this->has_parameter(key)) this->declare_parameter<double>(key,value);
        return this->get_parameter(key).as_double();
      };
      range_min_[i]=param("min_range",range_min_[i]);
      range_max_[i]=param("max_range",range_max_[i]);
      range_fov_[i]=param("field_of_view",range_fov_[i]);
      if (!std::isfinite(range_min_[i]) || !std::isfinite(range_max_[i]) ||
          !std::isfinite(range_fov_[i]) || range_min_[i]<=0 ||
          range_max_[i]<=range_min_[i] || range_fov_[i]<=0 || range_fov_[i]>3.141593)
        throw std::invalid_argument("Invalid snapshot range metadata: "+prefix);
      range_pubs_[i]=this->create_publisher<sensor_msgs::msg::Range>(
          std::string("sens_ctrl/")+names[i]+"/range",rclcpp::SensorDataQoS());
    }
  }
  for (auto & kv : srf10_sensors_) {
    auto & s = kv.second;
    s.pub = this->create_publisher<sensor_msgs::msg::PointCloud>(s.topic, 10);
  }
  for (auto & kv : adc_sensors_) {
    auto & s = kv.second;
    s.pub = this->create_publisher<sensor_msgs::msg::PointCloud>(s.topic, 10);
  }
}

void SensorController::configureBoard()
{
  // configure autoupdate for SRF10 / VL53L1X
  int code = driver_->setAutoupdateSensors(autoupdate_groups_);
  if (code < 0) {
    RCLCPP_WARN(this->get_logger(),
                "Unable to activate all SRF10 sensors on the base control board");
    board_configured_ = false;
  } else {
    RCLCPP_INFO(this->get_logger(),
                "All SRF10 sensors correctly activated on base control board");
    board_configured_ = true;
  }
}

void SensorController::publishDistance(DistanceSensor & s,
                                       unsigned int raw,
                                       const rclcpp::Time & stamp)
{
  double distance_m = 0.0;
  if (s.type == "srf10" || s.type == "VL53L1X") {
    distance_m = static_cast<double>(raw) / 100.0; // cm → m
  } else if (s.type == "gp2d120") {
    distance_m = gp2d120_to_m(raw);
  } else if (s.type == "gp2d12") {
    distance_m = gp2d12_to_m(raw);
  } else if (s.type == "GP2Y0A21YK") {
    distance_m = gp2y0a21yk_to_m(raw);
  }

  if (raw == 0 || !std::isfinite(distance_m) || distance_m <= 0.0) {
    s.alive = false;
    return;
  }
  s.cloud.points[0].x = static_cast<float>(distance_m);
  s.cloud.points[0].y = 0.0f;
  s.cloud.points[0].z = 0.0f;
  s.cloud.header.stamp = stamp;

  if (!s.publish_if_obstacle || raw > 0) {
    s.pub->publish(s.cloud);
  }
  s.last_seen = stamp;
  s.alive = true;
}

void SensorController::timerCallback()
{
  if (snapshot_mode_) { snapshotCallback(); return; }
  const auto now = this->now();

  // 1) SRF10 / VL53L1X
  std::map<uint8_t, unsigned short> updated;
  int code = driver_->getDistanceSensors(updated);
  if (code < 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "Unable to get SRF10 distances from the base control board");
  } else {
    for (auto & kv : srf10_sensors_) {
      const auto addr = kv.first;
      auto & s = kv.second;
      if (updated.count(addr) > 0) {
        publishDistance(s, static_cast<unsigned int>(updated[addr]), now);
      } else {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "No distance for SRF10 sensor 0x%02X (%s)",
                             addr, s.name.c_str());
      }
    }
  }

  // 2) ADC (Sharp IR)
  if (!adc_addresses_.empty()) {
    std::vector<unsigned int> reads;
    code = driver_->getAdcReads(adc_addresses_, reads);
    if (code < 0) {
      RCLCPP_ERROR(this->get_logger(),
                   "Unable to get ADC sensor reads from the base control board");
    } else if (reads.size() != adc_addresses_.size()) {
      RCLCPP_ERROR(this->get_logger(),
                   "ADC addresses and returned reads do not match");
    } else {
      for (size_t i = 0; i < adc_addresses_.size(); ++i) {
        auto addr = adc_addresses_[i];
        auto it = adc_sensors_.find(addr);
        if (it == adc_sensors_.end()) continue;
        publishDistance(it->second, reads[i], now);
      }
    }
  }

  // updater_.force_update();
}

void SensorController::diagnosticCallback(diagnostic_updater::DiagnosticStatusWrapper & status)
{
  if (snapshot_mode_) { snapshotDiagnostics(status); return; }
  if (srf10_sensors_.empty() && adc_sensors_.empty()) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "No sensors configured");
    return;
  }

  const auto now = this->now();
  const double timeout = 2.0;  // secondes sans données → WARN

  int missing = 0;

  for (const auto & kv : srf10_sensors_) {
    const auto & s = kv.second;
    if (!s.alive || (now - s.last_seen).seconds() > timeout) {
      missing++;
      status.add("Missing SRF10", s.name);
    }
  }

  for (const auto & kv : adc_sensors_) {
    const auto & s = kv.second;
    if (!s.alive || (now - s.last_seen).seconds() > timeout) {
      missing++;
      status.add("Missing ADC", s.name);
    }
  }

  if (missing > 0) {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                   "One or more sensors not responding");
  } else {
    status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK,
                   "Sensors operational");
  }

  if (!board_configured_) status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Board configuration failed");
  status.add("SRF10 count", static_cast<int>(srf10_sensors_.size()));
  status.add("ADC count", static_cast<int>(adc_sensors_.size()));
  status.add("Board configured", board_configured_ ? "yes" : "no");
}


namespace {
const char *snapshotNames[] = {"front_left", "front_right", "rear_left", "rear_right", "floor"};
const char *snapshotFrames[] = {"front_left_addon","front_right_addon","back_left_addon","back_right_addon","front_addon"};
const char *snapshotStates[] = {"WAITING","VALID","INVALID","I2C_ERROR","STALE","NO_ECHO","SHORT_READ","DISABLED"};
const char *snapshotReasons[] = {"CLEAR","IMU","FLOOR","FRONT_UNKNOWN","FRONT_LEFT","FRONT_RIGHT","REAR_UNAVAILABLE","COMMAND_TIMEOUT","INVALID_COMMAND","PIVOT_SPEED_LIMIT"};
}

void SensorController::snapshotCallback()
{
  // Explicit snapshot mode; do not mix with legacy polling.
  const auto started = std::chrono::steady_clock::now();
  const auto stamp = this->now();
  std::array<uint8_t,qboSnapshot::SIZE> next{};
  const int code=driver_->getSensorSnapshot(next);
  if (code==-3) return; // busy port: existing sample ages out normally
  snapshot_ok_ = false;
  if (code<0 || next[0]!=(snapshot_v2_?2:1)) return;
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now()-started).count();
  if (elapsed > 200) return;
  snapshot_ = next;
  snapshot_received_ = std::chrono::steady_clock::now();
  snapshot_ok_ = true;
  for (size_t i=0;i<5;++i) {
    const auto *v=next.data()+5+7*i;
    const auto age=qboSnapshot::get16(v+5);
    const auto mm=qboSnapshot::get16(v+3);
    const double m=mm/1000.0;
    const auto max_age=(i==2 || i==3) ? 1000 : 350;
    if (v[0]!=qboSnapshot::VALID || age+elapsed>=max_age ||
        m<range_min_[i] || m>range_max_[i]) continue;
    const auto offset=rclcpp::Duration::from_seconds(age/1000.0);
    if (stamp.nanoseconds() < offset.nanoseconds()) continue;
    sensor_msgs::msg::Range msg;
    msg.header.stamp=stamp-offset;
    msg.header.frame_id=snapshotFrames[i];
    msg.radiation_type=(i==2 || i==3) ? sensor_msgs::msg::Range::ULTRASOUND : sensor_msgs::msg::Range::INFRARED;
    msg.field_of_view=range_fov_[i];
    msg.min_range=range_min_[i]; msg.max_range=range_max_[i]; msg.range=m;
    range_pubs_[i]->publish(msg);
    // Keep historical front/floor clouds, but do not revive the rear legacy slots.
    DistanceSensor *legacy=nullptr;
    if (i<2) {
      auto it=srf10_sensors_.find(uint8_t(112+i));
      if (it!=srf10_sensors_.end()) legacy=&it->second;
    } else if (i==4) {
      auto it=adc_sensors_.find(8);
      if (it!=adc_sensors_.end()) legacy=&it->second;
    }
    if (legacy) {
      legacy->cloud.points[0].x=static_cast<float>(m);
      legacy->cloud.header.stamp=msg.header.stamp;
      legacy->pub->publish(legacy->cloud);
    }
  }
}

void SensorController::snapshotDiagnostics(diagnostic_updater::DiagnosticStatusWrapper &status)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  if (!snapshot_ok_ || std::chrono::steady_clock::now()-snapshot_received_>std::chrono::seconds(1)) {
    status.summary(DiagnosticStatus::ERROR,"Sensor snapshot unavailable/stale");
    return;
  }
  if (!snapshot_v2_) {
    status.summary(DiagnosticStatus::WARN,"RC4-B stationary bench; ranges not qualified for navigation");
    status.add("Motor inhibit","BENCH");
  } else {
    if (snapshot_[1]!=0 || snapshot_[2]!=0)
      status.summary(DiagnosticStatus::WARN,"Local safety condition active; rear acquisition disabled");
    else
      status.summary(DiagnosticStatus::OK,"Front and floor reporting; rear acquisition disabled");
    status.add("Motor inhibit","Not forced by firmware; local protections remain");
    status.add("Last blocked command",snapshotReasons[snapshot_[4]]);
    status.add("Ranges","Not qualified for navigation");
  }
  status.add("Safety reason",snapshotReasons[snapshot_[1]]);
  status.add("LCD detected",snapshot_[3]&qboSnapshot::LCD_PRESENT ? "yes":"no");
  const uint8_t mask=snapshot_[2];
  status.add("IMU bad",bool(mask&qboSnapshot::IMU_BAD));
  status.add("Floor bad",bool(mask&qboSnapshot::FLOOR_BAD));
  status.add("Front left unknown",bool(mask&qboSnapshot::L_UNKNOWN));
  status.add("Front right unknown",bool(mask&qboSnapshot::R_UNKNOWN));
  status.add("Front left near",bool(mask&qboSnapshot::L_NEAR));
  status.add("Front right near",bool(mask&qboSnapshot::R_NEAR));
  for (size_t i=0;i<5;++i) {
    const auto *v=snapshot_.data()+5+7*i;
    const std::string name=snapshotNames[i];
    status.add(name+" state",snapshotStates[v[0]]);
    status.add(name+" raw mm",int(qboSnapshot::get16(v+3)));
    status.add(name+" age ms",int(qboSnapshot::get16(v+5)));
    status.add(name+" raw status",int(v[1]));
    status.add(name+" I2C status",int(v[2]));
  }
}
