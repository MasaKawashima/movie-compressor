// Publishes the robot-imu board's serial stream as sensor_msgs/Imu.
#include <atomic>
#include <chrono>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>

#include "rimu/protocol.hpp"
#include "serial_port.hpp"
#include "stamp_filter.hpp"

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;
using std_srvs::srv::Trigger;

class ImuNode : public rclcpp::Node {
 public:
  ImuNode() : Node("robot_imu") {
    port_ = declare_parameter("port", "/dev/robot_imu");
    baud_ = static_cast<int>(declare_parameter("baud", 921600));
    frame_id_ = declare_parameter("frame_id", "imu_link");
    const double tilt = declare_parameter("tilt_stddev", 0.02), yaw = declare_parameter("yaw_stddev", 0.01),
                 gyro = declare_parameter("gyro_stddev", 0.001), accel = declare_parameter("accel_stddev", 0.05);
    msg_.header.frame_id = frame_id_;
    msg_.orientation_covariance = {tilt * tilt, 0, 0, 0, tilt * tilt, 0, 0, 0, yaw * yaw};
    for (size_t i : {0, 4, 8}) {
      msg_.angular_velocity_covariance[i] = gyro * gyro;
      msg_.linear_acceleration_covariance[i] = accel * accel;
    }
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS().reliable());
    yaw_pub_ = create_publisher<std_msgs::msg::Float64>("imu/yaw", rclcpp::SensorDataQoS().reliable());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    zero_ = commandService("~/zero_yaw", "zero");
    calibrate_ = commandService("~/calibrate", "cal");
    timer_ = create_wall_timer(1s, [this] { diagnose(); });
    thread_ = std::thread([this] { run(); });
  }
  ~ImuNode() override {
    stop_ = true;
    thread_.join();
  }

 private:
  // The board stops streaming on a port once it receives a command there; "run" resumes it.
  rclcpp::Service<Trigger>::SharedPtr commandService(const char* name, const std::string& command) {
    return create_service<Trigger>(name, [this, command](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
      res->success = serial_.write(command + "\rrun\r");
      res->message = res->success ? "sent" : "IMU not connected";
    });
  }

  void run() {
    bool complained = false;
    while (!stop_ && rclcpp::ok()) {
      const std::string error = serial_.open(port_, baud_);
      if (!error.empty()) {
        if (!complained) RCLCPP_ERROR(get_logger(), "%s: %s (retrying)", port_.c_str(), error.c_str());
        complained = true;
        std::this_thread::sleep_for(500ms);
        continue;
      }
      complained = false;
      RCLCPP_INFO(get_logger(), "opened %s", port_.c_str());
      serial_.write("\rrun\r");  // in case a terminal left the console open
      receive();
      serial_.close();
      if (!stop_ && rclcpp::ok()) RCLCPP_ERROR(get_logger(), "%s disconnected", port_.c_str());
    }
  }

  void receive() {
    rimu::SerialDecoder decoder;
    StampFilter clock;
    uint8_t buf[512];
    bool first = true;
    uint8_t seq = 0;
    for (;;) {
      const int n = serial_.read(buf, sizeof buf, 100);
      if (stop_ || !rclcpp::ok() || n < 0) return;
      const int64_t arrival = now().nanoseconds();
      for (int i = 0; i < n; ++i) {
        const uint32_t errors = decoder.errors;
        const bool complete = decoder.push(buf[i]);
        if (!first) bad_ += decoder.errors - errors;  // the first frame is usually cut
        if (!complete) continue;
        const rimu::Sample& s = decoder.sample;
        const int step = first ? 1 : static_cast<uint8_t>(s.seq - seq);
        first = false;
        seq = s.seq;
        if (step > 1) lost_ += static_cast<uint32_t>(step - 1);
        ++received_;
        publish(s, clock.stamp(arrival, step));
      }
    }
  }

  void publish(const rimu::Sample& s, int64_t stamp) {
    const bool calibrated = s.status & rimu::kCalibrated;
    status_ = s.status;
    if (calibrated != was_calibrated_) {
      if (calibrated) RCLCPP_INFO(get_logger(), "calibrated");
      else RCLCPP_WARN(get_logger(), "calibrating, nothing is published: keep the robot still");
    }
    was_calibrated_ = calibrated;
    if (!calibrated) return;
    msg_.header.stamp = rclcpp::Time(stamp);
    msg_.orientation.w = s.attitude.w, msg_.orientation.x = s.attitude.x;
    msg_.orientation.y = s.attitude.y, msg_.orientation.z = s.attitude.z;
    msg_.angular_velocity.x = s.rate.x, msg_.angular_velocity.y = s.rate.y, msg_.angular_velocity.z = s.rate.z;
    msg_.linear_acceleration.x = s.accel.x, msg_.linear_acceleration.y = s.accel.y, msg_.linear_acceleration.z = s.accel.z;
    imu_pub_->publish(msg_);
    std_msgs::msg::Float64 yaw;
    yaw.data = s.yaw;
    yaw_pub_->publish(yaw);
  }

  void diagnose() {
    const uint32_t received = received_.exchange(0);
    const uint8_t status = status_;
    DiagnosticStatus d;
    d.name = "robot_imu";
    d.hardware_id = port_;
    d.level = DiagnosticStatus::OK;
    d.message = "OK";
    if (received == 0) d.level = DiagnosticStatus::ERROR, d.message = "no data";
    else if (!(status & rimu::kCalibrated)) d.level = DiagnosticStatus::WARN, d.message = "calibrating, keep still";
    else if (status & rimu::kSensorError) d.level = DiagnosticStatus::WARN, d.message = "sensor missing or rejected";
    const auto add = [&d](const char* key, uint32_t value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = std::to_string(value);
      d.values.push_back(kv);
    };
    add("rate [Hz]", received);
    add("lost samples", lost_);
    add("corrupt frames", bad_);
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now();
    a.status.push_back(d);
    diag_pub_->publish(a);
  }

  std::string port_, frame_id_;
  int baud_;
  SerialPort serial_;
  sensor_msgs::msg::Imu msg_;
  bool was_calibrated_ = true;
  std::atomic<uint32_t> received_{0}, lost_{0}, bad_{0};
  std::atomic<uint8_t> status_{0};
  std::atomic<bool> stop_{false};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Service<Trigger>::SharedPtr zero_, calibrate_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread thread_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuNode>());
  rclcpp::shutdown();
}
