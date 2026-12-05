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
//
// The plant. Pump B runs from the beginning. On /plant it takes:
//
//   trip b            B stops
//   start <pump>      the pump runs up; if its relief valve is off, it releases a moment
//                     later and the hall's detectors stop it
//   put bench         the valve d carries goes from its tray to the bench
//   card <pump>       a permit goes into the rack of suspended work
//   open|shut <west|east>   a door
//
// and it says on /plant/state what has happened, "<what> <simulated time>": "tripped=b",
// "pump-a=runs", "pump-a=releases", "card=a". Which valve is off is in the world file (<off>), and
// no robot is told it by the plant before a pump is started.

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "gazebo/common/Plugin.hh"
#include "gazebo/physics/physics.hh"
#include "gazebo_ros/node.hpp"
#include "ignition/math/Pose3.hh"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace gazebo
{

class PlantPlugin : public WorldPlugin
{
  using Pose = ignition::math::Pose3d;

public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    off_ = sdf->Get<std::string>("off", "none").first;
    carrier_ = sdf->Get<std::string>("carrier", "d").first;
    top_ = sdf->Get<double>("top", 0.2).first;
    bench_ = sdf->Get<Pose>("bench", Pose()).first;
    door_ = sdf->Get<double>("door", 1.4).first;
    puffs_ = sdf->Get<int>("puffs", 0).first;
    node_ = gazebo_ros::Node::Get(sdf);
    const auto latched = rclcpp::QoS(50).reliable().transient_local();
    state_ = node_->create_publisher<std_msgs::msg::String>("/plant/state", latched);
    order_ = node_->create_subscription<std_msgs::msg::String>(
      "/plant", latched, [this](const std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        orders_.push_back(m->data);
      });
    speed_["b"] = wanted_["b"] = 1.0;
    update_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&PlantPlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  void say(const std::string & what, double t)
  {
    std_msgs::msg::String m;
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(2);
    out << what << " " << t;
    m.data = out.str();
    state_->publish(m);
  }

  void put(const std::string & name, const Pose & p)
  {
    const auto m = world_->ModelByName(name);
    if (m) {m->SetWorldPose(p);}
  }

  /// A lamp or a card has its place in the world file and waits 20 m under it.
  void raise(const std::string & name, bool up)
  {
    const auto m = world_->ModelByName(name);
    if (!m || up_[name] == up) {return;}
    auto p = m->WorldPose();
    p.Pos().Z() += up ? 20.0 : -20.0;
    m->SetWorldPose(p);
    up_[name] = up;
  }

  void take(const std::string & order, double t)
  {
    std::istringstream in(order);
    std::string what, which;
    in >> what >> which;
    if (what == "trip") {
      wanted_[which] = 0.0;
      raise("lamp_run_" + which, false);
      raise("lamp_trip_" + which, true);
      say("tripped=" + which, t);
    } else if (what == "start") {
      wanted_[which] = 1.0;
      started_[which] = t;
      raise("lamp_run_" + which, true);
    } else if (what == "put") {
      on_bench_ = true;
    } else if (what == "card") {
      raise("card_" + which, true);
      say("card=" + which, t);
    } else if (what == "open" || what == "shut") {
      door_wanted_[which] = what == "open" ? 1.0 : 0.0;
    }
  }

  void OnUpdate(const common::UpdateInfo & info)
  {
    const double t = info.simTime.Double(), dt = last_ < 0.0 ? 0.0 : t - last_;
    last_ = t;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!lit_) {
      lit_ = true;
      raise("lamp_run_b", true);
    }
    for (const auto & o : orders_) {take(o, t);}
    orders_.clear();

    // the couplings turn
    for (const std::string k : {"a", "b", "c"}) {
      const auto rotor = world_->ModelByName("rotor_" + k);
      if (!rotor) {continue;}
      auto & v = speed_[k];
      const double w = wanted_[k];
      v += std::clamp(w - v, -0.5 * dt, 0.7 * dt);
      if (v < 1e-3) {continue;}
      auto p = rotor->WorldPose();
      angle_[k] = std::fmod(angle_[k] + 9.0 * v * dt, 2.0 * M_PI);
      p.Rot() = ignition::math::Quaterniond(angle_[k], 0.0, 0.0);
      rotor->SetWorldPose(p);
    }
    // a started pump delivers, or releases if its valve is off
    for (const auto & [k, since] : started_) {
      if (told_[k] || t < since + 2.5) {continue;}
      told_[k] = true;
      if (k == off_) {
        released_ = t;
        raise("lamp_run_" + k, false);
        raise("lamp_trip_" + k, true);
        raise("alarm", true);
        wanted_[k] = 0.0;
        say("pump-" + k + "=releases", t);
      } else {
        say("pump-" + k + "=runs", t);
      }
    }
    // the release: puffs that rise from the open line and thin out
    if (released_ >= 0.0) {
      const auto line = world_->ModelByName("blank_" + off_);
      if (line) {
        const auto o = line->WorldPose().Pos();
        for (int i = 0; i < puffs_; ++i) {
          const double life = 5.0, age = std::fmod(t - released_ + life * (puffs_ - i) / puffs_, life);
          const bool born = t - released_ > life * i / puffs_;
          const double a = 2.399963 * i, s = age / life;
          put(
            "puff_" + std::to_string(i),
            born ? Pose(
              o.X() + (0.05 + 0.55 * s) * std::cos(a) + 0.35 * s, o.Y() + (0.05 + 0.55 * s) * std::sin(a) + 0.25 * s,
              o.Z() + 0.1 + 1.9 * s, 0, 0, a) : Pose(0, 0, -20, 0, 0, 0));
        }
      }
    }
    // the valve d carries, on its tray and then on the bench
    const auto cargo = world_->ModelByName("cargo");
    if (cargo && !laid_) {
      if (on_bench_) {
        cargo->SetWorldPose(bench_);
        laid_ = true;
      } else if (const auto robot = world_->ModelByName(carrier_)) {
        cargo->SetWorldPose(Pose(-0.064, 0.0, top_, 0.0, 0.0, 0.0) + robot->WorldPose());
      }
    }
    for (const std::string side : {"west", "east"}) {
      auto & open = door_open_[side];
      const double w = door_wanted_[side];
      if (std::fabs(open - w) < 1e-4) {continue;}
      open += std::clamp(w - open, -0.7 * dt, 0.7 * dt);
      const auto leaf = world_->ModelByName("door_" + side);
      if (!leaf) {continue;}
      if (!home_.count(side)) {home_[side] = leaf->WorldPose().Pos().Y();}
      auto p = leaf->WorldPose();
      p.Pos().Y() = home_[side] + door_ * open;
      leaf->SetWorldPose(p);
    }
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr order_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  std::vector<std::string> orders_;
  std::string off_, carrier_;
  Pose bench_;
  std::map<std::string, double> speed_, wanted_, angle_, started_, door_open_, door_wanted_, home_;
  std::map<std::string, bool> up_, told_;
  double top_{0.2}, door_{1.4}, last_{-1.0}, released_{-1.0};
  int puffs_{0};
  bool on_bench_{false}, laid_{false}, lit_{false};
};

GZ_REGISTER_WORLD_PLUGIN(PlantPlugin)

}  // namespace gazebo
