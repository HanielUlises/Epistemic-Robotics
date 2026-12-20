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
// The press hall's machine, beacons, gate and technician.
//
// Orders come on /hall:
//
//   start             the beacons turn amber and the warning sounds for 3 s; then the press and
//                     the arm run up
//   estop             both halt within half a second and the red beacons flash
//   refuse            the start is refused: the beacons stay red
//   gate open|shut    the gate in the south wall slides
//
// and what happens is said on /hall/state, "<key>=<value> <simulated time>": machine=starting,
// machine=running, machine=stopped, start=refused, gate=open, gate=shut.
//
// The technician walks to wherever /technician/go last said, "<x> <y> <m/s>", in a straight line,
// and stands there; /technician/state has where they are, "<x> <y> <yaw> <walking> <simulated
// time>", ten times a second, or "none", once, if nobody is in the hall. The figure is Gazebo's
// actor, its walk advanced by the ground covered, with a helmet and boots on its bones. An actor has no body for a ray
// sensor to meet, so the model technician_legs goes with it: two cylinders at the height of
// the robots' lasers.

#include <algorithm>
#include <cmath>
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

class HallPlugin : public WorldPlugin
{
  using Pose = ignition::math::Pose3d;
  using Vec = ignition::math::Vector3d;

  static constexpr double kTick = 0.02;        // s between two updates of what moves
  static constexpr double kWarning = 3.0;      // s of warning before the machine runs
  static constexpr double kRunUp = 0.25;       // 1/s at which the machine gathers speed
  static constexpr double kHalt = 2.2;         // 1/s at which an emergency stop takes it away
  static constexpr double kTurn = 6.0;         // rad/s, a walker's turn
  static constexpr double kStride = 5.1;       // s of the walking animation's script to a metre

public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    present_ = sdf->Get<bool>("present", true).first;
    place_ = sdf->Get<Vec>("technician", Vec(0, 0, 0)).first;       // x, y and the heading
    slide_ = sdf->Get<Vec>("slide", Vec(0, 0, 1.3)).first;          // the slide at the top of its stroke
    stroke_ = sdf->Get<double>("stroke", 0.4).first;
    line_ = sdf->Get<Vec>("line", Vec(0, 0, 0)).first;              // the blanks' line: its y, z and first x
    pitch_ = sdf->Get<double>("pitch", 0.6).first;
    blanks_ = sdf->Get<int>("blanks", 0).first;
    arm_ = sdf->Get<Vec>("arm", Vec(0, 0, 0.8)).first;              // the arm's shoulder
    upper_ = sdf->Get<double>("upper", 0.85).first;
    fore_ = sdf->Get<double>("fore", 0.85).first;
    tool_ = sdf->Get<double>("tool", 0.3).first;                    // from the wrist down to a part's middle
    pick_ = sdf->Get<Vec>("pick", Vec(1, 1, 0.7)).first;            // a part's place on the pallet
    put_ = sdf->Get<Vec>("put", Vec(-1, -1, 0.7)).first;            // and on the fixture
    gate_w_ = sdf->Get<double>("gate", 1.4).first;
    node_ = gazebo_ros::Node::Get(sdf);
    const auto latched = rclcpp::QoS(50).reliable().transient_local();
    state_ = node_->create_publisher<std_msgs::msg::String>("/hall/state", latched);
    where_ = node_->create_publisher<std_msgs::msg::String>("/technician/state", rclcpp::QoS(10).reliable().transient_local());
    order_ = node_->create_subscription<std_msgs::msg::String>(
      "/hall", latched, [this](const std_msgs::msg::String::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        orders_.push_back(m->data);
      });
    go_ = node_->create_subscription<std_msgs::msg::String>(
      "/technician/go", rclcpp::QoS(10).reliable(), [this](const std_msgs::msg::String::SharedPtr m) {
        std::istringstream in(m->data);
        double x, y, v;
        if (in >> x >> y >> v) {
          std::lock_guard<std::mutex> lock(mutex_);
          to_x_ = x;
          to_y_ = y;
          pace_ = v;
        }
      });
    x_ = to_x_ = place_.X();
    y_ = to_y_ = place_.Y();
    heading_ = place_.Z();
    update_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&HallPlugin::OnUpdate, this, std::placeholders::_1));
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
    auto it = models_.find(name);
    if (it == models_.end()) {it = models_.emplace(name, world_->ModelByName(name)).first;}
    if (it->second) {it->second->SetWorldPose(p);}
  }

  /// The lit lamps of a colour have their place in the world file and wait 20 m under it.
  void lamp(const std::string & colour, bool lit)
  {
    const auto m = world_->ModelByName("cz_lamp_" + colour);
    if (!m || lit_[colour] == lit) {return;}
    auto p = m->WorldPose();
    p.Pos().Z() += lit ? 20.0 : -20.0;
    m->SetWorldPose(p);
    lit_[colour] = lit;
  }

  void take(const std::string & order, double t)
  {
    std::istringstream in(order);
    std::string what, which;
    in >> what >> which;
    if (what == "start" && mode_ != "starting" && mode_ != "running") {
      mode_ = "starting";
      since_ = t;
      say("machine=starting", t);
    } else if (what == "estop" && mode_ != "stopped") {
      mode_ = "stopped";
      since_ = t;
      say("machine=stopped", t);
    } else if (what == "refuse") {
      mode_ = "refused";
      say("start=refused", t);
    } else if (what == "gate") {
      gate_wanted_ = which == "open" ? 1.0 : 0.0;
    }
  }

  static double ease(double s)
  {
    s = std::clamp(s, 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
  }

  /// The press: down, held, up, and the blanks move on by one place.
  void press()
  {
    const double whole = std::floor(stroke_at_), p = stroke_at_ - whole;
    const double down = p < 0.35 ? ease(p / 0.25) : 1.0 - ease((p - 0.35) / 0.25);
    put("cz_slide", Pose(slide_.X(), slide_.Y(), slide_.Z() - stroke_ * down, 0, 0, 0));
    const double on = std::fmod(whole + ease((p - 0.64) / 0.32), blanks_ > 0 ? blanks_ : 1);
    for (int i = 0; i < blanks_; ++i) {
      const double s = std::fmod(i + on, blanks_);
      put("cz_blank_" + std::to_string(i), Pose(line_.Z() + s * pitch_, line_.X(), line_.Y(), 0, 0, 0));
    }
  }

  /// The arm takes a part from the pallet to the fixture in one cycle and back in the next.
  void arm()
  {
    const double whole = std::floor(cycle_at_), p = cycle_at_ - whole;
    const bool out = std::fmod(whole, 2.0) < 0.5;
    const Vec & a = out ? pick_ : put_, & b = out ? put_ : pick_;
    // over a, down, up, across to b, down, up; it begins the next cycle over b, where the part is
    const double across = ease((p - 0.34) / 0.32), lift = 0.42;
    double low = 0.0;                                      // 1 where the gripper is at the part
    if (p < 0.34) {low = p < 0.17 ? ease((p - 0.02) / 0.13) : 1.0 - ease((p - 0.19) / 0.13);}
    if (p > 0.66) {low = p < 0.83 ? ease((p - 0.68) / 0.13) : 1.0 - ease((p - 0.85) / 0.13);}
    const double ya = std::atan2(a.Y() - arm_.Y(), a.X() - arm_.X()), ra = std::hypot(a.X() - arm_.X(), a.Y() - arm_.Y());
    const double yb = std::atan2(b.Y() - arm_.Y(), b.X() - arm_.X()), rb = std::hypot(b.X() - arm_.X(), b.Y() - arm_.Y());
    // it swings over the north side both ways
    const double pi2 = 2.0 * M_PI, na = std::fmod(ya + pi2, pi2), nb = std::fmod(yb + pi2, pi2);
    const double yaw = na + (nb - na) * across;
    const double r = ra + (rb - ra) * across - 0.38 * std::sin(M_PI * across);
    const double z = a.Z() + (b.Z() - a.Z()) * across + tool_ + lift * (1.0 - low) - arm_.Z();
    const double d = std::min(std::hypot(r, z), upper_ + fore_ - 1e-3);
    const double up = std::atan2(z, r) + std::acos((upper_ * upper_ + d * d - fore_ * fore_) / (2 * upper_ * d));
    const double ex = upper_ * std::cos(up), ez = upper_ * std::sin(up);
    const double down = std::atan2(z - ez, r - ex);
    const Vec h(std::cos(yaw), std::sin(yaw), 0.0), elbow = arm_ + h * ex + Vec(0, 0, ez);
    const Vec wrist = arm_ + h * r + Vec(0, 0, z);
    put("cz_arm_turret", Pose(arm_.X(), arm_.Y(), arm_.Z(), 0, 0, yaw));
    put("cz_arm_upper", Pose(arm_, ignition::math::Quaterniond(0, -up, yaw)));
    put("cz_arm_fore", Pose(elbow, ignition::math::Quaterniond(0, -down, yaw)));
    put("cz_arm_tool", Pose(wrist, ignition::math::Quaterniond(0, 0, yaw)));
    if (p < 0.17) {
      put("cz_part", Pose(a, ignition::math::Quaterniond(0, 0, ya)));
    } else if (p < 0.83) {
      put("cz_part", Pose(wrist - Vec(0, 0, tool_), ignition::math::Quaterniond(0, 0, yaw)));
    } else {
      put("cz_part", Pose(b, ignition::math::Quaterniond(0, 0, yb)));
    }
  }

  void animate(const physics::ActorPtr & actor, const std::string & how)
  {
    if (how == gait_) {return;}
    gait_ = how;
    physics::TrajectoryInfoPtr info(new physics::TrajectoryInfo());
    info->type = how;
    info->duration = 1.0;
    actor->SetCustomTrajectory(info);
  }

  /// The helmet goes where the actor's head is, and the boots with its feet.
  void wear()
  {
    const auto at = [this](const std::string & bone, Vec & p) {
        const auto it = bones_.find(bone);
        if (it == bones_.end()) {return false;}
        p = it->second->WorldPose().Pos();
        return std::hypot(p.X() - x_, p.Y() - y_) < 1.5;
      };
    Vec p, q;
    if (at("Head", p)) {
      p += Vec(0.02 * std::cos(heading_), 0.02 * std::sin(heading_), 0.10);
      put("technician_helmet", Pose(p, ignition::math::Quaterniond(0, 0, heading_)));
    }
    for (const std::string side : {"Left", "Right"}) {
      if (!at(side + "Foot", p) || !at(side + "ToeBase", q)) {continue;}
      // a flat foot's toe is 0.28 rad below its ankle
      const Vec d = q - p;
      const double yaw = std::atan2(d.Y(), d.X()), dip = std::atan2(-d.Z(), std::hypot(d.X(), d.Y())) - 0.28;
      put(side == "Left" ? "technician_boot_l" : "technician_boot_r", Pose(p, ignition::math::Quaterniond(0, dip, yaw)));
    }
  }

  void walk(double dt, double t)
  {
    const auto actor = boost::dynamic_pointer_cast<physics::Actor>(world_->ModelByName("technician"));
    if (!actor) {return;}
    if (!dressed_) {
      dressed_ = true;
      animate(actor, "standing");
      for (const auto & l : actor->GetLinks()) {
        const std::string n = l->GetName();
        for (const std::string bone : {"Head", "LeftFoot", "RightFoot", "LeftToeBase", "RightToeBase"}) {
          if (n.size() >= bone.size() && n.compare(n.size() - bone.size(), bone.size(), bone) == 0) {bones_[bone] = l;}
        }
      }
      if (!present_) {
        actor->SetWorldPose(Pose(0, 0, -20, M_PI / 2, 0, 0), false, false);
        put("technician_legs", Pose(0, 0, -20, 0, 0, 0));
        std_msgs::msg::String m;
        m.data = "none";
        where_->publish(m);
      }
    }
    if (!present_) {return;}
    const double dx = to_x_ - x_, dy = to_y_ - y_, d = std::hypot(dx, dy);
    const bool walking = d > 1e-3 && pace_ > 0.0;
    if (walking) {
      const double err = std::remainder(std::atan2(dy, dx) - heading_, 2.0 * M_PI);
      heading_ += std::copysign(std::min(std::fabs(err), kTurn * dt), err);
      const double step = std::min(d, pace_ * dt * (std::fabs(err) > 1.6 ? 0.7 : 1.0));
      x_ += dx / d * step;
      y_ += dy / d * step;
      animate(actor, "walking");
      actor->SetScriptTime(actor->ScriptTime() + step * kStride);
    } else {
      animate(actor, "standing");
      actor->SetScriptTime(actor->ScriptTime() + dt);
    }
    actor->SetWorldPose(Pose(x_, y_, 1.0, M_PI / 2, 0.0, heading_ + M_PI / 2), false, false);
    put("technician_legs", Pose(x_, y_, 0.0, 0.0, 0.0, heading_));
    wear();
    if (t - told_ >= 0.1 - 1e-6) {
      told_ = t;
      std_msgs::msg::String m;
      std::ostringstream out;
      out.setf(std::ios::fixed);
      out.precision(3);
      out << x_ << " " << y_ << " " << std::remainder(heading_, 2.0 * M_PI) << " " << (walking ? 1 : 0) << " " << t;
      m.data = out.str();
      where_->publish(m);
    }
  }

  void gate(double dt, double t)
  {
    if (std::fabs(gate_ - gate_wanted_) < 1e-6) {return;}
    gate_ += std::clamp(gate_wanted_ - gate_, -0.8 * dt, 0.8 * dt);
    const auto leaf = world_->ModelByName("cz_gate");
    if (leaf) {
      if (!gate_home_known_) {
        gate_home_ = leaf->WorldPose();
        gate_home_known_ = true;
      }
      // it comes out of its frame first and then slides along the wall
      auto p = gate_home_;
      p.Pos().Y() -= 0.14 * ease(gate_ / 0.15);
      p.Pos().X() += gate_w_ * std::clamp((gate_ - 0.15) / 0.85, 0.0, 1.0);
      leaf->SetWorldPose(p);
    }
    if (std::fabs(gate_ - gate_wanted_) < 1e-6) {say(gate_wanted_ > 0.5 ? "gate=open" : "gate=shut", t);}
  }

  void OnUpdate(const common::UpdateInfo & info)
  {
    const double t = info.simTime.Double();
    if (last_ >= 0.0 && t - last_ < kTick - 1e-6) {return;}
    const double dt = last_ < 0.0 ? 0.0 : t - last_;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & o : orders_) {take(o, t);}
    orders_.clear();
    if (mode_ == "starting" && t - since_ >= kWarning) {
      mode_ = "running";
      say("machine=running", t);
    }
    const double had = speed_;
    speed_ = std::clamp(speed_ + (mode_ == "running" ? kRunUp : -kHalt) * dt, 0.0, 1.0);
    if (last_ < 0.0 || had > 0.0 || speed_ > 0.0) {
      stroke_at_ += speed_ * dt / 5.0;
      cycle_at_ += speed_ * dt / 7.0;
      press();
      arm();
    }
    const bool blink = std::fmod(t - since_, 0.6) < 0.35;
    lamp("amber", mode_ == "starting" && blink);
    lamp("green", mode_ == "running");
    lamp("red", mode_ == "idle" || mode_ == "refused" || (mode_ == "stopped" && blink));
    gate(dt, t);
    walk(dt, t);
    last_ = t;
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_, where_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr order_, go_;
  event::ConnectionPtr update_;
  std::mutex mutex_;
  std::vector<std::string> orders_;
  std::map<std::string, physics::ModelPtr> models_;
  std::map<std::string, bool> lit_;
  std::map<std::string, physics::LinkPtr> bones_;
  std::string mode_{"idle"}, gait_;
  Vec place_, slide_, line_, arm_, pick_, put_;
  Pose gate_home_;
  double stroke_{0.4}, pitch_{0.6}, upper_{0.85}, fore_{0.85}, tool_{0.3}, gate_w_{1.4};
  double since_{0.0}, last_{-1.0}, told_{-1.0}, speed_{0.0}, stroke_at_{0.0}, cycle_at_{0.0};
  double gate_{0.0}, gate_wanted_{0.0}, x_{0.0}, y_{0.0}, heading_{0.0}, to_x_{0.0}, to_y_{0.0}, pace_{0.0};
  int blanks_{0};
  bool present_{true}, dressed_{false}, gate_home_known_{false};
};

GZ_REGISTER_WORLD_PLUGIN(HallPlugin)

}  // namespace gazebo
