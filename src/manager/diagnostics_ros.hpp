/*********************************************************************************************************************
Lidar health diagnostics for ROS 2 (/diagnostics), one status per lidar.
Reports temperature, motor speed, DIFOP reception, serial number and firmware.
Thresholds come from the "ros" section of the lidar config (see robosense.yaml).
*********************************************************************************************************************/

#pragma once

#ifdef ROS2_FOUND

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "source/source.hpp"
#include "utility/yaml_reader.hpp"

namespace robosense
{
namespace lidar
{

class DiagnosticsRos
{
public:
  DiagnosticsRos(Source::Ptr source, const YAML::Node& config)
  : source_(source)
  {
    yamlRead<std::string>(config["ros"], "ros_frame_id", frame_id_, "rslidar");
    yamlRead<double>(config["ros"], "diagnostics_period_s", period_s_, 1.0);
    yamlRead<double>(config["ros"], "diagnostics_temp_min", temp_min_, -20.0);
    yamlRead<double>(config["ros"], "diagnostics_temp_warn_max", temp_warn_max_, 75.0);
    yamlRead<double>(config["ros"], "diagnostics_temp_error_max", temp_error_max_, 80.0);
    yamlRead<double>(config["ros"], "diagnostics_rpm_nominal", rpm_nominal_, 600.0);
    yamlRead<double>(config["ros"], "diagnostics_rpm_tolerance", rpm_tol_, 0.1);

    node_ = std::make_shared<rclcpp::Node>("rslidar_diagnostics_" + frame_id_);
    pub_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    thread_ = std::thread(&DiagnosticsRos::loop, this);
  }

  ~DiagnosticsRos()
  {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
  }

private:
  static diagnostic_msgs::msg::KeyValue kv(const std::string& key, const std::string& value)
  {
    diagnostic_msgs::msg::KeyValue p;
    p.key = key;
    p.value = value;
    return p;
  }

  static std::string fmt(double v, int precision)
  {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", precision, v);
    return buf;
  }

  void publishOnce()
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;

    float temperature = 0.0f;
    bool temp_valid = false;
    uint16_t rpm = 0;
    bool difop_received = false;
    const bool have_device =
      source_ != nullptr && source_->getDeviceHealth(temperature, temp_valid, rpm, difop_received);

    std::string serial;
    std::string firmware;
    const bool have_info = source_ != nullptr && source_->getDeviceInfoStrings(serial, firmware);

    uint32_t total_minutes = 0;
    uint32_t startup_times = 0;
    const bool have_counters = source_ != nullptr && source_->getDeviceCounters(total_minutes, startup_times);

    // Severity is the worst of all checks; every problem is listed in the message.
    unsigned char level = DS::OK;
    std::string message;
    auto problem = [&](unsigned char lvl, const std::string& text) {
      if (lvl > level) level = lvl;
      message += (message.empty() ? "" : "; ") + text;
    };

    if (!have_device)
    {
      problem(DS::ERROR, "no lidar device");
    }
    else if (!difop_received)
    {
      problem(DS::WARN, "no DIFOP packet received yet");
    }
    else
    {
      if (rpm == 0)
      {
        problem(DS::ERROR, "motor not spinning");
      }
      else if (std::fabs(rpm - rpm_nominal_) > rpm_tol_ * rpm_nominal_)
      {
        problem(DS::WARN, "motor speed out of range");
      }
    }

    if (have_device)
    {
      if (!temp_valid)
      {
        problem(DS::WARN, "temperature not available");
      }
      else if (temperature > temp_error_max_)
      {
        problem(DS::ERROR, "temperature above " + fmt(temp_error_max_, 0) + " C");
      }
      else if (temperature > temp_warn_max_)
      {
        problem(DS::WARN, "temperature above " + fmt(temp_warn_max_, 0) + " C");
      }
      else if (temperature < temp_min_)
      {
        problem(DS::WARN, "temperature below " + fmt(temp_min_, 0) + " C");
      }
    }

    DS st;
    st.name = "rslidar: " + frame_id_;
    st.hardware_id = frame_id_;
    st.level = level;
    st.message = message.empty() ? "OK" : message;

    st.values.push_back(kv("temperature_c", temp_valid ? fmt(temperature, 1) : "n/a"));
    st.values.push_back(kv("temperature_warn_above_c", fmt(temp_warn_max_, 0)));
    st.values.push_back(kv("temperature_error_above_c", fmt(temp_error_max_, 0)));
    st.values.push_back(kv("motor_rpm", std::to_string(rpm)));
    st.values.push_back(kv("difop_received", difop_received ? "true" : "false"));
    st.values.push_back(kv("serial_number", have_info ? serial : "n/a"));
    st.values.push_back(kv("firmware", have_info ? firmware : "n/a"));
    st.values.push_back(kv("operating_time",
      have_counters ? std::to_string(total_minutes / 60) + " h " + std::to_string(total_minutes % 60) + " min" : "n/a"));
    st.values.push_back(kv("startup_times", have_counters ? std::to_string(startup_times) : "n/a"));

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = node_->now();
    arr.status.push_back(st);
    pub_->publish(arr);
  }

  void loop()
  {
    const auto period = std::chrono::duration<double>(period_s_ > 0.0 ? period_s_ : 1.0);
    while (!stop_)
    {
      publishOnce();
      // Sleep in short steps so the destructor can stop the thread promptly.
      const auto deadline = std::chrono::steady_clock::now() + period;
      while (!stop_ && std::chrono::steady_clock::now() < deadline)
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
  }

  Source::Ptr source_;
  std::string frame_id_;
  double period_s_{1.0};
  double temp_min_{-20.0};
  double temp_warn_max_{75.0};
  double temp_error_max_{80.0};
  double rpm_nominal_{600.0};
  double rpm_tol_{0.1};

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace lidar
}  // namespace robosense

#endif  // ROS2_FOUND
