// Copyright 2026 Haniel Ulises
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The crates, their covers and the gate of a secret told in the open.
//
// A world plugin. A crate stands on its pallet under a cover until a robot
// takes it: "<bay> <robot>" on /crates/take lifts the cover off and puts the
// crate on the robot's back, on top of those it already carries. "open" and
// "shut" on /gate slide the gate's two leaves. Nothing else moves here, and
// nothing is published: no robot is told anything by it.

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#include "gazebo/common/Plugin.hh"
#include "gazebo/physics/physics.hh"
#include "gazebo_ros/node.hpp"
#include "ignition/math/Pose3.hh"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace gazebo
{

class CratesPlugin : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    if (sdf->HasElement("back")) {back_ = sdf->Get<double>("back");}
    if (sdf->HasElement("top")) {top_ = sdf->Get<double>("top");}
    if (sdf->HasElement("size")) {size_ = sdf->Get<double>("size");}
    if (sdf->HasElement("gate_width")) {gate_width_ = sdf->Get<double>("gate_width");}
    node_ = gazebo_ros::Node::Get(sdf);
    const auto latched = rclcpp::QoS(20).reliable().transient_local();
    take_ = node_->create_subscription<std_msgs::msg::String>(
      "/crates/take", latched, [this](const std_msgs::msg::String::SharedPtr m) {
        std::istringstream in(m->data);
        std::string bay, robot;
        in >> bay >> robot;
        std::lock_guard<std::mutex> lock(mutex_);
        if (carried_.count(bay) || robot.empty()) {return;}
        carried_[bay] = {robot, load_[robot]++};
      });
    gate_ = node_->create_subscription<std_msgs::msg::String>(
      "/gate", latched, [this](const std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        wanted_ = m->data == "open" ? 1.0 : 0.0;
      });
    update_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&CratesPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  void OnUpdate(const common::UpdateInfo & info)
  {
    const double t = info.simTime.Double();
    const double dt = last_ < 0.0 ? 0.0 : t - last_;
    last_ = t;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & [bay, by] : carried_) {
      const auto crate = world_->ModelByName("crate_" + bay);
      const auto robot = world_->ModelByName(by.first);
      if (!crate || !robot) {continue;}
      if (!lifted_[bay]) {
        const auto cover = world_->ModelByName("cover_" + bay);
        if (cover) {cover->SetWorldPose(ignition::math::Pose3d(0, 0, -5.0, 0, 0, 0));}
        lifted_[bay] = true;
      }
      const ignition::math::Pose3d on(back_, 0.0, top_ + size_ * (0.5 + by.second * 1.02), 0.0, 0.0, 0.0);
      crate->SetWorldPose(on + robot->WorldPose());
    }
    if (std::fabs(open_ - wanted_) > 1e-4) {
      const double step = 0.6 * dt;
      open_ += std::clamp(wanted_ - open_, -step, step);
      for (const double side : {-1.0, 1.0}) {
        const auto leaf = world_->ModelByName(side < 0 ? "gate_west" : "gate_east");
        if (!leaf) {continue;}
        auto p = leaf->WorldPose();
        p.Pos().X() = side * gate_width_ * (0.25 + 0.5 * open_);
        leaf->SetWorldPose(p);
      }
    }
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr take_, gate_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  std::map<std::string, std::pair<std::string, int>> carried_;
  std::map<std::string, int> load_;
  std::map<std::string, bool> lifted_;
  double back_{-0.064}, top_{0.20}, size_{0.24}, gate_width_{1.3};
  double open_{0.0}, wanted_{0.0}, last_{-1.0};
};

GZ_REGISTER_WORLD_PLUGIN(CratesPlugin)

}  // namespace gazebo
