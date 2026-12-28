/*********************************************************************************************************************
Copyright (c) 2020 RoboSense
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For RoboSense LiDAR SDK Library
(3-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

3. Neither the names of the RoboSense, nor Suteng Innovation Technology, nor the names of other contributors may be used
to endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*********************************************************************************************************************/

#pragma once

#include "source/source.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace robosense
{
namespace lidar
{
namespace
{

#ifdef POINT_TYPE_XYZIRCAEDT
inline uint32_t toAutowareTimeStamp(double point_ts, double cloud_ts)
{
  if (!(point_ts > cloud_ts))
  {
    return 0;
  }
  const double dt_ns = (point_ts - cloud_ts) * 1e9;
  if (dt_ns >= static_cast<double>(std::numeric_limits<uint32_t>::max()))
  {
    return std::numeric_limits<uint32_t>::max();
  }
  return static_cast<uint32_t>(dt_ns);
}

inline void resolveAutowarePolar(const LidarPointCloudMsg::PointT& point, float& azimuth, float& elevation,
                                 float& distance)
{
  // Autoware defines azimuth/elevation/distance from the published Cartesian point.
  // The driver already computes these from the same geometry (agreement ~1e-7 rad, ~5e-6 m),
  // so use them directly when they are valid and skip the per-point atan2/sqrt.
  if (std::isfinite(point.azimuth) && std::isfinite(point.elevation) && std::isfinite(point.distance))
  {
    azimuth = point.azimuth;
    elevation = point.elevation;
    distance = point.distance;
    return;
  }
  if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z))
  {
    const float rxy = std::sqrt(point.x * point.x + point.y * point.y);
    distance = std::sqrt(rxy * rxy + point.z * point.z);
    azimuth = std::atan2(point.y, point.x);
    elevation = std::atan2(point.z, rxy);
    return;
  }
  azimuth = point.azimuth;
  elevation = point.elevation;
  distance = point.distance;
}
#endif

}  // namespace
}  // namespace lidar
}  // namespace robosense

#ifdef ROS_FOUND
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#ifdef ENABLE_IMU_DATA_PARSE
  #include "sensor_msgs/Imu.h"
#endif
namespace robosense
{
namespace lidar
{

inline sensor_msgs::PointCloud2 toRosMsg(const LidarPointCloudMsg& rs_msg, const std::string& frame_id, bool send_by_rows)
{
  sensor_msgs::PointCloud2 ros_msg;

  int fields = 4;
#ifdef POINT_TYPE_XYZIF
  fields = 5;
#elif defined(POINT_TYPE_XYZIRT)
  fields = 6;
#elif defined(POINT_TYPE_XYZIRTF)
  fields = 7;
#elif defined(POINT_TYPE_XYZIRCAEDT)
  fields = 10;
#endif
  ros_msg.fields.clear();
  ros_msg.fields.reserve(fields);

#ifdef POINT_TYPE_XYZIRCAEDT
  // Autoware expects an unorganized cloud: height=1, width=point count.
  // Do not swap width/height (that PCL layout breaks downsample filters).
  ros_msg.height = 1;
  ros_msg.width = static_cast<uint32_t>(rs_msg.points.size());
#else
  if (send_by_rows)
  {
    ros_msg.width = rs_msg.width; 
    ros_msg.height = rs_msg.height; 
  }
  else
  {
    ros_msg.width = rs_msg.height; // exchange width and height to be compatible with pcl::PointCloud<>
    ros_msg.height = rs_msg.width; 
  }
#endif

  int offset = 0;
#ifdef POINT_TYPE_XYZIRCAEDT
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::PointField::UINT8, offset);
  offset = addPointField(ros_msg, "return_type", 1, sensor_msgs::PointField::UINT8, offset);
  offset = addPointField(ros_msg, "channel", 1, sensor_msgs::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "azimuth", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "elevation", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "distance", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "time_stamp", 1, sensor_msgs::PointField::UINT32, offset);
#else
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::PointField::FLOAT32, offset);
#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  offset = addPointField(ros_msg, "ring", 1, sensor_msgs::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "timestamp", 1, sensor_msgs::PointField::FLOAT64, offset);
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  offset = addPointField(ros_msg, "feature", 1, sensor_msgs::PointField::UINT8, offset);
#endif
#endif

#if 0
  std::cout << "off:" << offset << std::endl;
#endif

  ros_msg.point_step = offset;
  ros_msg.row_step = ros_msg.width * ros_msg.point_step;
  ros_msg.is_dense = rs_msg.is_dense;
  ros_msg.data.resize(static_cast<size_t>(ros_msg.point_step) * ros_msg.width * ros_msg.height);

  sensor_msgs::PointCloud2Iterator<float> iter_x_(ros_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y_(ros_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z_(ros_msg, "z");
#ifdef POINT_TYPE_XYZIRCAEDT
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_intensity_(ros_msg, "intensity");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_return_type_(ros_msg, "return_type");
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_channel_(ros_msg, "channel");
  sensor_msgs::PointCloud2Iterator<float> iter_azimuth_(ros_msg, "azimuth");
  sensor_msgs::PointCloud2Iterator<float> iter_elevation_(ros_msg, "elevation");
  sensor_msgs::PointCloud2Iterator<float> iter_distance_(ros_msg, "distance");
  sensor_msgs::PointCloud2Iterator<uint32_t> iter_time_stamp_(ros_msg, "time_stamp");
#else
  sensor_msgs::PointCloud2Iterator<float> iter_intensity_(ros_msg, "intensity");

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_ring_(ros_msg, "ring");
  sensor_msgs::PointCloud2Iterator<double> iter_timestamp_(ros_msg, "timestamp");
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_feature_(ros_msg, "feature");
#endif
#endif

  auto copy_point = [&](const LidarPointCloudMsg::PointT& point) {
    *iter_x_ = point.x;
    *iter_y_ = point.y;
    *iter_z_ = point.z;
#ifdef POINT_TYPE_XYZIRCAEDT
    float azimuth = 0.0f;
    float elevation = 0.0f;
    float distance = 0.0f;
    resolveAutowarePolar(point, azimuth, elevation, distance);
    *iter_intensity_ = point.intensity;
    *iter_return_type_ = point.return_type;
    *iter_channel_ = point.channel;
    *iter_azimuth_ = azimuth;
    *iter_elevation_ = elevation;
    *iter_distance_ = distance;
    *iter_time_stamp_ = toAutowareTimeStamp(point.timestamp, rs_msg.timestamp);
    ++iter_x_;
    ++iter_y_;
    ++iter_z_;
    ++iter_intensity_;
    ++iter_return_type_;
    ++iter_channel_;
    ++iter_azimuth_;
    ++iter_elevation_;
    ++iter_distance_;
    ++iter_time_stamp_;
#else
    *iter_intensity_ = point.intensity;
    ++iter_x_;
    ++iter_y_;
    ++iter_z_;
    ++iter_intensity_;
#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
    *iter_ring_ = point.ring;
    *iter_timestamp_ = point.timestamp;
    ++iter_ring_;
    ++iter_timestamp_;
#endif
#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
    *iter_feature_ = point.feature;
    ++iter_feature_;
#endif
#endif
  };

#ifdef POINT_TYPE_XYZIRCAEDT
  for (size_t i = 0; i < rs_msg.points.size(); i++)
  {
    copy_point(rs_msg.points[i]);
  }
#else
  if (send_by_rows)
  {
    for (size_t i = 0; i < rs_msg.height; i++)
    {
      for (size_t j = 0; j < rs_msg.width; j++)
      {
        copy_point(rs_msg.points[i + j * rs_msg.height]);
      }
    }
  }
  else
  {
    for (size_t i = 0; i < rs_msg.points.size(); i++)
    {
      copy_point(rs_msg.points[i]);
    }
  }
#endif

  ros_msg.header.seq = rs_msg.seq;
  ros_msg.header.stamp = ros_msg.header.stamp.fromSec(rs_msg.timestamp);
  ros_msg.header.frame_id = frame_id;

  return ros_msg;
}
#ifdef ENABLE_IMU_DATA_PARSE
sensor_msgs::Imu toRosMsg(const std::shared_ptr<ImuData>& data, const std::string& frame_id)
{
  sensor_msgs::Imu imu_msg;

  imu_msg.header.stamp = imu_msg.header.stamp.fromSec(data->timestamp);
  imu_msg.header.frame_id = frame_id;
  // Set IMU data
  imu_msg.angular_velocity.x = data->angular_velocity_x;
  imu_msg.angular_velocity.y = data->angular_velocity_y;
  imu_msg.angular_velocity.z = data->angular_velocity_z;

  imu_msg.linear_acceleration.x = data->linear_acceleration_x;
  imu_msg.linear_acceleration.y = data->linear_acceleration_y;
  imu_msg.linear_acceleration.z = data->linear_acceleration_z;
  return imu_msg;
}
#endif
class DestinationPointCloudRos : public DestinationPointCloud
{
public:

  virtual void init(const YAML::Node& config);
  virtual void sendPointCloud(const LidarPointCloudMsg& msg);
  virtual ~DestinationPointCloudRos() = default;
#ifdef ENABLE_IMU_DATA_PARSE
  virtual void sendImuData(const std::shared_ptr<ImuData> & data);
#endif
private:
  std::shared_ptr<ros::NodeHandle> nh_;
  ros::Publisher pub_; 
#ifdef ENABLE_IMU_DATA_PARSE
  ros::Publisher imu_pub_; 
#endif
  std::string frame_id_;
  bool send_by_rows_;
};

inline void DestinationPointCloudRos::init(const YAML::Node& config)
{
  yamlRead<bool>(config["ros"], 
      "ros_send_by_rows", send_by_rows_, false);

  bool dense_points;
  yamlRead<bool>(config["driver"], "dense_points", dense_points, false);
  if (dense_points)
    send_by_rows_ = false;

  yamlRead<std::string>(config["ros"], 
      "ros_frame_id", frame_id_, "rslidar");

  std::string ros_send_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_point_cloud_topic", ros_send_topic, "rslidar_points");



  nh_ = std::unique_ptr<ros::NodeHandle>(new ros::NodeHandle());
  pub_ = nh_->advertise<sensor_msgs::PointCloud2>(ros_send_topic, 10);
#ifdef ENABLE_IMU_DATA_PARSE
  std::string ros_send_imu_data_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_imu_data_topic", ros_send_imu_data_topic, "rslidar_imu_data");
  imu_pub_ = nh_->advertise<sensor_msgs::Imu>(ros_send_imu_data_topic, 1000);
#endif
}

inline void DestinationPointCloudRos::sendPointCloud(const LidarPointCloudMsg& msg)
{
  pub_.publish(toRosMsg(msg, frame_id_, send_by_rows_));
}
#ifdef ENABLE_IMU_DATA_PARSE
inline void DestinationPointCloudRos::sendImuData(const std::shared_ptr<ImuData> & data)
{
  imu_pub_.publish(toRosMsg(data, frame_id_));
}
#endif
}  // namespace lidar
}  // namespace robosense

#endif  // ROS_FOUND

#ifdef ROS2_FOUND
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#ifdef ENABLE_IMU_DATA_PARSE
  #include <sensor_msgs/msg/imu.hpp>
#endif
#include <sstream>

namespace robosense
{
namespace lidar
{

inline sensor_msgs::msg::PointCloud2 toRosMsg(const LidarPointCloudMsg& rs_msg, const std::string& frame_id, bool send_by_rows)
{
  sensor_msgs::msg::PointCloud2 ros_msg;

  int fields = 4;
#ifdef POINT_TYPE_XYZIF
  fields = 5;
#elif defined(POINT_TYPE_XYZIRT)
  fields = 6;
#elif defined(POINT_TYPE_XYZIRTF)
  fields = 7;
#elif defined(POINT_TYPE_XYZIRCAEDT)
  fields = 10;
#endif
  ros_msg.fields.clear();
  ros_msg.fields.reserve(fields);

#ifdef POINT_TYPE_XYZIRCAEDT
  // Autoware expects an unorganized cloud: height=1, width=point count.
  // Do not swap width/height (that PCL layout breaks downsample filters).
  ros_msg.height = 1;
  ros_msg.width = static_cast<uint32_t>(rs_msg.points.size());
#else
  if (send_by_rows)
  {
    ros_msg.width = rs_msg.width; 
    ros_msg.height = rs_msg.height; 
  }
  else
  {
    ros_msg.width = rs_msg.height; // exchange width and height to be compatible with pcl::PointCloud<>
    ros_msg.height = rs_msg.width; 
  }
#endif

  int offset = 0;
#ifdef POINT_TYPE_XYZIRCAEDT
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::msg::PointField::UINT8, offset);
  offset = addPointField(ros_msg, "return_type", 1, sensor_msgs::msg::PointField::UINT8, offset);
  offset = addPointField(ros_msg, "channel", 1, sensor_msgs::msg::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "azimuth", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "elevation", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "distance", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "time_stamp", 1, sensor_msgs::msg::PointField::UINT32, offset);
#else
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32, offset);

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  offset = addPointField(ros_msg, "ring", 1, sensor_msgs::msg::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "timestamp", 1, sensor_msgs::msg::PointField::FLOAT64, offset);
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  offset = addPointField(ros_msg, "feature", 1, sensor_msgs::msg::PointField::UINT8, offset);
#endif
#endif

#if 0
  std::cout << "off:" << offset << std::endl;
#endif

  ros_msg.point_step = offset;
  ros_msg.row_step = ros_msg.width * ros_msg.point_step;
  ros_msg.is_dense = rs_msg.is_dense;
  ros_msg.data.resize(static_cast<size_t>(ros_msg.point_step) * ros_msg.width * ros_msg.height);

  sensor_msgs::PointCloud2Iterator<float> iter_x_(ros_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y_(ros_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z_(ros_msg, "z");
#ifdef POINT_TYPE_XYZIRCAEDT
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_intensity_(ros_msg, "intensity");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_return_type_(ros_msg, "return_type");
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_channel_(ros_msg, "channel");
  sensor_msgs::PointCloud2Iterator<float> iter_azimuth_(ros_msg, "azimuth");
  sensor_msgs::PointCloud2Iterator<float> iter_elevation_(ros_msg, "elevation");
  sensor_msgs::PointCloud2Iterator<float> iter_distance_(ros_msg, "distance");
  sensor_msgs::PointCloud2Iterator<uint32_t> iter_time_stamp_(ros_msg, "time_stamp");
#else
  sensor_msgs::PointCloud2Iterator<float> iter_intensity_(ros_msg, "intensity");
#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_ring_(ros_msg, "ring");
  sensor_msgs::PointCloud2Iterator<double> iter_timestamp_(ros_msg, "timestamp");
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_feature_(ros_msg, "feature");
#endif
#endif

  auto copy_point = [&](const LidarPointCloudMsg::PointT& point) {
    *iter_x_ = point.x;
    *iter_y_ = point.y;
    *iter_z_ = point.z;
#ifdef POINT_TYPE_XYZIRCAEDT
    float azimuth = 0.0f;
    float elevation = 0.0f;
    float distance = 0.0f;
    resolveAutowarePolar(point, azimuth, elevation, distance);
    *iter_intensity_ = point.intensity;
    *iter_return_type_ = point.return_type;
    *iter_channel_ = point.channel;
    *iter_azimuth_ = azimuth;
    *iter_elevation_ = elevation;
    *iter_distance_ = distance;
    *iter_time_stamp_ = toAutowareTimeStamp(point.timestamp, rs_msg.timestamp);
    ++iter_x_;
    ++iter_y_;
    ++iter_z_;
    ++iter_intensity_;
    ++iter_return_type_;
    ++iter_channel_;
    ++iter_azimuth_;
    ++iter_elevation_;
    ++iter_distance_;
    ++iter_time_stamp_;
#else
    *iter_intensity_ = point.intensity;
    ++iter_x_;
    ++iter_y_;
    ++iter_z_;
    ++iter_intensity_;
#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
    *iter_ring_ = point.ring;
    *iter_timestamp_ = point.timestamp;
    ++iter_ring_;
    ++iter_timestamp_;
#endif
#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
    *iter_feature_ = point.feature;
    ++iter_feature_;
#endif
#endif
  };

#ifdef POINT_TYPE_XYZIRCAEDT
  for (size_t i = 0; i < rs_msg.points.size(); i++)
  {
    copy_point(rs_msg.points[i]);
  }
#else
  if (send_by_rows)
  {
    for (size_t i = 0; i < rs_msg.height; i++)
    {
      for (size_t j = 0; j < rs_msg.width; j++)
      {
        copy_point(rs_msg.points[i + j * rs_msg.height]);
      }
    }
  }
  else
  {
    for (size_t i = 0; i < rs_msg.points.size(); i++)
    {
      copy_point(rs_msg.points[i]);
    }
  }
#endif

  ros_msg.header.stamp.sec = (uint32_t)floor(rs_msg.timestamp);
  ros_msg.header.stamp.nanosec = (uint32_t)round((rs_msg.timestamp - ros_msg.header.stamp.sec) * 1e9);
  ros_msg.header.frame_id = frame_id;

  return ros_msg;
}
#ifdef ENABLE_IMU_DATA_PARSE
sensor_msgs::msg::Imu toRosMsg(const std::shared_ptr<ImuData>& data, const std::string& frame_id)
{
  sensor_msgs::msg::Imu imu_msg;

  imu_msg.header.stamp = rclcpp::Time(static_cast<uint64_t>(data->timestamp * 1e9));
  imu_msg.header.frame_id = frame_id;
  // Set IMU data
  imu_msg.angular_velocity.x = data->angular_velocity_x;
  imu_msg.angular_velocity.y = data->angular_velocity_y;
  imu_msg.angular_velocity.z = data->angular_velocity_z;

  imu_msg.linear_acceleration.x = data->linear_acceleration_x;
  imu_msg.linear_acceleration.y = data->linear_acceleration_y;
  imu_msg.linear_acceleration.z = data->linear_acceleration_z;
  return imu_msg;
}
#endif
class DestinationPointCloudRos : virtual public DestinationPointCloud
{
public:

  virtual void init(const YAML::Node& config);
  virtual void sendPointCloud(const LidarPointCloudMsg& msg);
#ifdef ENABLE_IMU_DATA_PARSE
  virtual void sendImuData(const std::shared_ptr<ImuData> & data);
#endif
  virtual ~DestinationPointCloudRos() = default;

private:
  std::shared_ptr<rclcpp::Node> node_ptr_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
#ifdef ENABLE_IMU_DATA_PARSE
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
#endif
  std::string frame_id_;
  bool send_by_rows_;
};

inline void DestinationPointCloudRos::init(const YAML::Node& config)
{
  yamlRead<bool>(config["ros"], 
      "ros_send_by_rows", send_by_rows_, false);

  bool dense_points;
  yamlRead<bool>(config["driver"], "dense_points", dense_points, false);
  if (dense_points)
    send_by_rows_ = false;

  yamlRead<std::string>(config["ros"], 
      "ros_frame_id", frame_id_, "rslidar");

  std::string ros_send_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_point_cloud_topic", ros_send_topic, "rslidar_points");

  size_t ros_queue_length;
  yamlRead<size_t>(config["ros"], "ros_queue_length", ros_queue_length, 100);

  static int node_index = 0;
  std::stringstream node_name;
  node_name << "rslidar_points_destination_" << node_index++;

  node_ptr_.reset(new rclcpp::Node(node_name.str()));

  // Autoware lidar/IMU nodes subscribe with SensorDataQoS (BEST_EFFORT, volatile).
  const rclcpp::QoS cloud_qos = rclcpp::SensorDataQoS().keep_last(ros_queue_length);
  pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(ros_send_topic, cloud_qos);

#ifdef ENABLE_IMU_DATA_PARSE
  std::string ros_send_imu_data_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_imu_data_topic", ros_send_imu_data_topic, "rslidar_imu_data");
  imu_pub_ = node_ptr_->create_publisher<sensor_msgs::msg::Imu>(
      ros_send_imu_data_topic, rclcpp::SensorDataQoS().keep_last(1000));
#endif

}

inline void DestinationPointCloudRos::sendPointCloud(const LidarPointCloudMsg& msg)
{
  pub_->publish(toRosMsg(msg, frame_id_, send_by_rows_));
}
#ifdef ENABLE_IMU_DATA_PARSE
inline void DestinationPointCloudRos::sendImuData(const std::shared_ptr<ImuData> & data)
{
  imu_pub_->publish(toRosMsg(data, frame_id_));
}
#endif
}  // namespace lidar
}  // namespace robosense

#endif

