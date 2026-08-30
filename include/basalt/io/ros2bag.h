/**
BSD 3-Clause License

This file is part of the Basalt project.
https://gitlab.com/VladyslavUsenko/basalt.git

Copyright (c) 2019, Vladyslav Usenko and Nikolaus Demmel.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef ROS2BAG_H
#define ROS2BAG_H

#include <mutex>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <basalt/io/dataset_io.h>

namespace rosbag2_cpp {
class Reader;
}

namespace basalt {

class Rosbag2VioDataset : public VioDataset {
 public:
  ~Rosbag2VioDataset() override;

  size_t get_num_cams() const override { return num_cams; }

  std::vector<int64_t>& get_image_timestamps() override {
    return image_timestamps;
  }

  const Eigen::aligned_vector<AccelData>& get_accel_data() const override {
    return accel_data;
  }

  const Eigen::aligned_vector<GyroData>& get_gyro_data() const override {
    return gyro_data;
  }

  const std::vector<int64_t>& get_gt_timestamps() const override {
    return gt_timestamps;
  }

  const Eigen::aligned_vector<Sophus::SE3d>& get_gt_pose_data()
      const override {
    return gt_pose_data;
  }

  int64_t get_mocap_to_imu_offset_ns() const override {
    return mocap_to_imu_offset_ns;
  }

  std::vector<ImageData> get_image_data(int64_t t_ns) override;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 private:
  struct ImageReference {
    int64_t bag_timestamp_ns = 0;
  };

  std::shared_ptr<rosbag2_cpp::Reader> reader;
  std::mutex reader_mutex;
  std::optional<int64_t> reader_cursor_bag_timestamp_ns;

  size_t num_cams = 0;
  std::vector<std::string> camera_topics;
  std::unordered_map<std::string, size_t> topic_to_camera;
  std::vector<int64_t> image_timestamps;
  std::unordered_map<int64_t,
                     std::vector<std::optional<ImageReference>>>
      image_references;

  Eigen::aligned_vector<AccelData> accel_data;
  Eigen::aligned_vector<GyroData> gyro_data;

  std::vector<int64_t> gt_timestamps;
  Eigen::aligned_vector<Sophus::SE3d> gt_pose_data;
  int64_t mocap_to_imu_offset_ns = 0;

  friend class Rosbag2IO;
};

class Rosbag2IO : public DatasetIoInterface {
 public:
  void read(const std::string& path) override;
  void reset() override { data.reset(); }
  VioDatasetPtr get_data() override { return data; }

 private:
  std::shared_ptr<Rosbag2VioDataset> data;
};

}  // namespace basalt

#include <algorithm>
#include <cctype>
#include <cstring>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace basalt {
namespace ros2bag_detail {

constexpr int64_t kNanosecondsPerSecond = 1000000000LL;

constexpr char IMAGE_TYPE[] = "sensor_msgs/msg/Image";
constexpr char IMU_TYPE[] = "sensor_msgs/msg/Imu";
constexpr char TRANSFORM_TYPE[] = "geometry_msgs/msg/TransformStamped";
constexpr char POSE_TYPE[] = "geometry_msgs/msg/PoseStamped";
constexpr char POINT_TYPE[] = "geometry_msgs/msg/PointStamped";
constexpr char ODOMETRY_TYPE[] = "nav_msgs/msg/Odometry";
constexpr char PATH_TYPE[] = "nav_msgs/msg/Path";

inline int64_t toNanoseconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * kNanosecondsPerSecond +
         stamp.nanosec;
}

template <class MessageT>
MessageT deserialize(
    const rosbag2_storage::SerializedBagMessage& bag_message) {
  MessageT message;
  rclcpp::SerializedMessage serialized(*bag_message.serialized_data);
  rclcpp::Serialization<MessageT> serialization;
  serialization.deserialize_message(&serialized, &message);
  return message;
}

inline Sophus::SE3d toSophus(const geometry_msgs::msg::Pose& pose) {
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x,
                       pose.orientation.y, pose.orientation.z);
  Eigen::Vector3d t(pose.position.x, pose.position.y, pose.position.z);
  return Sophus::SE3d(q.normalized(), t);
}

inline Sophus::SE3d toSophus(
    const geometry_msgs::msg::Transform& transform) {
  Eigen::Quaterniond q(transform.rotation.w, transform.rotation.x,
                       transform.rotation.y, transform.rotation.z);
  Eigen::Vector3d t(transform.translation.x, transform.translation.y,
                    transform.translation.z);
  return Sophus::SE3d(q.normalized(), t);
}

inline double exposureFromFrameId(const std::string& frame_id) {
  if (!frame_id.empty() &&
      std::isdigit(static_cast<unsigned char>(frame_id.front()))) {
    try {
      return std::stoll(frame_id) * 1e-9;
    } catch (const std::exception&) {
    }
  }
  return -1;
}

inline ImageData convertImage(const sensor_msgs::msg::Image& message) {
  ImageData result;
  result.exposure = exposureFromFrameId(message.header.frame_id);

  if (message.width == 0 || message.height == 0) {
    throw std::runtime_error("ROS 2 image has zero width or height");
  }

  result.img.reset(new ManagedImage<uint16_t>(message.width, message.height));

  if (message.encoding == "mono8") {
    if (message.step < message.width ||
        message.data.size() < static_cast<size_t>(message.step) *
                                  message.height) {
      throw std::runtime_error("Invalid mono8 image stride or data size");
    }

    for (size_t y = 0; y < message.height; ++y) {
      const uint8_t* src = message.data.data() + y * message.step;
      uint16_t* dst = result.img->RowPtr(y);
      for (size_t x = 0; x < message.width; ++x) {
        dst[x] = static_cast<uint16_t>(src[x]) << 8;
      }
    }
  } else if (message.encoding == "mono16") {
    const size_t row_bytes = static_cast<size_t>(message.width) * 2;
    if (message.step < row_bytes ||
        message.data.size() < static_cast<size_t>(message.step) *
                                  message.height) {
      throw std::runtime_error("Invalid mono16 image stride or data size");
    }

    for (size_t y = 0; y < message.height; ++y) {
      const uint8_t* src = message.data.data() + y * message.step;
      uint16_t* dst = result.img->RowPtr(y);
      for (size_t x = 0; x < message.width; ++x) {
        const size_t offset = 2 * x;
        if (message.is_bigendian) {
          dst[x] = (static_cast<uint16_t>(src[offset]) << 8) |
                   static_cast<uint16_t>(src[offset + 1]);
        } else {
          dst[x] = static_cast<uint16_t>(src[offset]) |
                   (static_cast<uint16_t>(src[offset + 1]) << 8);
        }
      }
    }
  } else {
    throw std::runtime_error("Unsupported ROS 2 image encoding: " +
                             message.encoding);
  }

  return result;
}

inline int64_t median(std::vector<int64_t>& values) {
  if (values.empty()) return 0;
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return *middle;
}

struct StampedPose {
  int64_t t_ns;
  Sophus::SE3d pose;

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

using StampedPoseVector = Eigen::aligned_vector<StampedPose>;

}  // namespace ros2bag_detail

inline Rosbag2VioDataset::~Rosbag2VioDataset() = default;

inline std::vector<ImageData> Rosbag2VioDataset::get_image_data(
    int64_t t_ns) {
  std::vector<ImageData> result(num_cams);

  const auto references_it = image_references.find(t_ns);
  if (references_it == image_references.end() || !reader) return result;

  const auto& references = references_it->second;
  int64_t first_bag_timestamp = std::numeric_limits<int64_t>::max();
  int64_t last_bag_timestamp = std::numeric_limits<int64_t>::min();
  size_t expected_images = 0;

  for (size_t camera_id = 0; camera_id < references.size(); ++camera_id) {
    if (!references[camera_id]) continue;
    first_bag_timestamp =
        std::min(first_bag_timestamp,
                 references[camera_id]->bag_timestamp_ns);
    last_bag_timestamp =
        std::max(last_bag_timestamp,
                 references[camera_id]->bag_timestamp_ns);
    ++expected_images;
  }

  if (expected_images == 0) return result;

  std::lock_guard<std::mutex> lock(reader_mutex);
  if (!reader_cursor_bag_timestamp_ns ||
      first_bag_timestamp <= *reader_cursor_bag_timestamp_ns) {
    reader->seek(first_bag_timestamp);
    reader_cursor_bag_timestamp_ns.reset();
  }

  std::vector<bool> found(num_cams, false);
  size_t found_images = 0;

  while (reader->has_next() && found_images < expected_images) {
    const auto bag_message = reader->read_next();
    reader_cursor_bag_timestamp_ns = bag_message->time_stamp;
    if (bag_message->time_stamp > last_bag_timestamp) break;

    const auto camera_it = topic_to_camera.find(bag_message->topic_name);
    if (camera_it == topic_to_camera.end()) continue;

    const size_t camera_id = camera_it->second;
    if (camera_id >= references.size() || !references[camera_id] ||
        found[camera_id] ||
        references[camera_id]->bag_timestamp_ns != bag_message->time_stamp) {
      continue;
    }

    const auto image =
        ros2bag_detail::deserialize<sensor_msgs::msg::Image>(*bag_message);
    if (ros2bag_detail::toNanoseconds(image.header.stamp) != t_ns) continue;

    result[camera_id] = ros2bag_detail::convertImage(image);
    found[camera_id] = true;
    ++found_images;
  }

  if (found_images != expected_images) {
    std::cerr << "Could only load " << found_images << " of "
              << expected_images << " images at timestamp " << t_ns
              << std::endl;
  }

  return result;
}

inline void Rosbag2IO::read(const std::string& path) {
  data.reset(new Rosbag2VioDataset);
  data->reader.reset(new rosbag2_cpp::Reader);
  data->reader->open(path);

  const auto topics_and_types = data->reader->get_all_topics_and_types();

  std::set<std::string> camera_topic_set;
  std::vector<std::string> imu_topics;
  std::vector<std::pair<std::string, std::string>> pose_topics;
  std::vector<std::string> point_topics;
  std::vector<std::string> path_topics;

  for (const auto& topic : topics_and_types) {
    if (topic.type == ros2bag_detail::IMAGE_TYPE) {
      camera_topic_set.emplace(topic.name);
    } else if (topic.type == ros2bag_detail::IMU_TYPE &&
               topic.name.rfind("/fcu", 0) != 0) {
      imu_topics.emplace_back(topic.name);
    } else if (topic.type == ros2bag_detail::TRANSFORM_TYPE ||
               topic.type == ros2bag_detail::POSE_TYPE ||
               topic.type == ros2bag_detail::ODOMETRY_TYPE) {
      pose_topics.emplace_back(topic.name, topic.type);
    } else if (topic.type == ros2bag_detail::POINT_TYPE) {
      point_topics.emplace_back(topic.name);
    } else if (topic.type == ros2bag_detail::PATH_TYPE) {
      path_topics.emplace_back(topic.name);
    }
  }

  data->camera_topics.assign(camera_topic_set.begin(), camera_topic_set.end());
  data->num_cams = data->camera_topics.size();
  for (size_t camera_id = 0; camera_id < data->camera_topics.size();
       ++camera_id) {
    data->topic_to_camera[data->camera_topics[camera_id]] = camera_id;
  }

  std::sort(imu_topics.begin(), imu_topics.end());
  std::sort(pose_topics.begin(), pose_topics.end());
  std::sort(point_topics.begin(), point_topics.end());
  std::sort(path_topics.begin(), path_topics.end());

  const std::string imu_topic = imu_topics.empty() ? "" : imu_topics.front();

  // Prefer a full pose stream, then a point-only stream, and finally Path.
  const std::pair<std::string, std::string> pose_topic =
      pose_topics.empty() ? std::make_pair(std::string(), std::string())
                          : pose_topics.front();
  const std::string point_topic =
      pose_topic.first.empty() && !point_topics.empty() ? point_topics.front()
                                                        : "";
  const std::string path_topic =
      pose_topic.first.empty() && point_topic.empty() && !path_topics.empty()
          ? path_topics.front()
          : "";

  if (data->camera_topics.empty()) {
    throw std::runtime_error("ROS 2 bag contains no sensor_msgs/msg/Image "
                             "topics");
  }

  std::cout << "imu_topic: " << imu_topic << std::endl;
  std::cout << "ground_truth_topic: "
            << (!pose_topic.first.empty()
                    ? pose_topic.first
                    : (!point_topic.empty() ? point_topic : path_topic))
            << std::endl;
  std::cout << "cam_topics: ";
  for (const auto& topic : data->camera_topics) std::cout << topic << " ";
  std::cout << std::endl;

  rosbag2_storage::StorageFilter filter;
  filter.topics = data->camera_topics;
  if (!imu_topic.empty()) filter.topics.push_back(imu_topic);
  if (!pose_topic.first.empty()) filter.topics.push_back(pose_topic.first);
  if (!point_topic.empty()) filter.topics.push_back(point_topic);
  if (!path_topic.empty()) filter.topics.push_back(path_topic);
  data->reader->set_filter(filter);

  std::set<int64_t> image_timestamp_set;
  ros2bag_detail::StampedPoseVector ground_truth;
  std::vector<int64_t> system_to_imu_offsets;
  std::vector<int64_t> system_to_gt_offsets;

  int64_t min_time = std::numeric_limits<int64_t>::max();
  int64_t max_time = std::numeric_limits<int64_t>::min();
  size_t num_messages = 0;

  while (data->reader->has_next()) {
    const auto bag_message = data->reader->read_next();
    const auto camera_it =
        data->topic_to_camera.find(bag_message->topic_name);

    if (camera_it != data->topic_to_camera.end()) {
      const auto image =
          ros2bag_detail::deserialize<sensor_msgs::msg::Image>(*bag_message);
      const int64_t t_ns =
          ros2bag_detail::toNanoseconds(image.header.stamp);

      auto& refs = data->image_references[t_ns];
      if (refs.empty()) refs.resize(data->num_cams);
      refs[camera_it->second] =
          Rosbag2VioDataset::ImageReference{bag_message->time_stamp};
      image_timestamp_set.emplace(t_ns);
      min_time = std::min(min_time, t_ns);
      max_time = std::max(max_time, t_ns);
    } else if (bag_message->topic_name == imu_topic) {
      const auto imu =
          ros2bag_detail::deserialize<sensor_msgs::msg::Imu>(*bag_message);
      const int64_t t_ns = ros2bag_detail::toNanoseconds(imu.header.stamp);

      data->accel_data.emplace_back();
      data->accel_data.back().timestamp_ns = t_ns;
      data->accel_data.back().data =
          Eigen::Vector3d(imu.linear_acceleration.x,
                          imu.linear_acceleration.y,
                          imu.linear_acceleration.z);

      data->gyro_data.emplace_back();
      data->gyro_data.back().timestamp_ns = t_ns;
      data->gyro_data.back().data =
          Eigen::Vector3d(imu.angular_velocity.x, imu.angular_velocity.y,
                          imu.angular_velocity.z);

      system_to_imu_offsets.push_back(t_ns - bag_message->time_stamp);
      min_time = std::min(min_time, t_ns);
      max_time = std::max(max_time, t_ns);
    } else if (bag_message->topic_name == pose_topic.first) {
      int64_t t_ns = 0;
      Sophus::SE3d pose;

      if (pose_topic.second == ros2bag_detail::TRANSFORM_TYPE) {
        const auto message =
            ros2bag_detail::deserialize<geometry_msgs::msg::TransformStamped>(
                *bag_message);
        t_ns = ros2bag_detail::toNanoseconds(message.header.stamp);
        pose = ros2bag_detail::toSophus(message.transform);
      } else if (pose_topic.second == ros2bag_detail::POSE_TYPE) {
        const auto message =
            ros2bag_detail::deserialize<geometry_msgs::msg::PoseStamped>(
                *bag_message);
        t_ns = ros2bag_detail::toNanoseconds(message.header.stamp);
        pose = ros2bag_detail::toSophus(message.pose);
      } else {
        const auto message =
            ros2bag_detail::deserialize<nav_msgs::msg::Odometry>(*bag_message);
        t_ns = ros2bag_detail::toNanoseconds(message.header.stamp);
        pose = ros2bag_detail::toSophus(message.pose.pose);
      }

      ground_truth.push_back({t_ns, pose});
      system_to_gt_offsets.push_back(t_ns - bag_message->time_stamp);
    } else if (bag_message->topic_name == point_topic) {
      const auto message =
          ros2bag_detail::deserialize<geometry_msgs::msg::PointStamped>(
              *bag_message);
      const int64_t t_ns =
          ros2bag_detail::toNanoseconds(message.header.stamp);
      ground_truth.push_back(
          {t_ns, Sophus::SE3d(Sophus::SO3d(),
                              Eigen::Vector3d(message.point.x,
                                              message.point.y,
                                              message.point.z))});
      system_to_gt_offsets.push_back(t_ns - bag_message->time_stamp);
    } else if (bag_message->topic_name == path_topic) {
      const auto message =
          ros2bag_detail::deserialize<nav_msgs::msg::Path>(*bag_message);
      for (const auto& stamped_pose : message.poses) {
        ground_truth.push_back(
            {ros2bag_detail::toNanoseconds(stamped_pose.header.stamp),
             ros2bag_detail::toSophus(stamped_pose.pose)});
      }
    }

    ++num_messages;
  }

  data->reader->reset_filter();
  rosbag2_storage::StorageFilter image_filter;
  image_filter.topics = data->camera_topics;
  data->reader->set_filter(image_filter);
  data->image_timestamps.assign(image_timestamp_set.begin(),
                                image_timestamp_set.end());

  if (!system_to_imu_offsets.empty() && !system_to_gt_offsets.empty()) {
    data->mocap_to_imu_offset_ns =
        ros2bag_detail::median(system_to_imu_offsets) -
        ros2bag_detail::median(system_to_gt_offsets);
  }

  std::sort(ground_truth.begin(), ground_truth.end(),
            [](const ros2bag_detail::StampedPose& lhs,
               const ros2bag_detail::StampedPose& rhs) {
              return lhs.t_ns < rhs.t_ns;
            });
  for (const auto& stamped_pose : ground_truth) {
    data->gt_timestamps.push_back(stamped_pose.t_ns +
                                  data->mocap_to_imu_offset_ns);
    data->gt_pose_data.push_back(stamped_pose.pose);
  }

  std::cout << "Total number of selected messages: " << num_messages
            << std::endl;
  std::cout << "Image timestamps: " << data->image_timestamps.size()
            << std::endl;
  std::cout << "IMU measurements: " << data->gyro_data.size() << std::endl;
  std::cout << "Min time: " << min_time << " max time: " << max_time
            << " mocap to imu offset: " << data->mocap_to_imu_offset_ns
            << std::endl;
  std::cout << "Number of ground-truth poses: "
            << data->gt_timestamps.size() << std::endl;
}

}  // namespace basalt

#endif  // ROS2BAG_H
