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

#pragma once

#include <mutex>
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
