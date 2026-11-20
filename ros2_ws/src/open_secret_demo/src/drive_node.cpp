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

// What a robot does in the hall of a secret told in the open. One node serves one
// action of the executor's vocabulary for one robot, its kind the action's name.
//
//   tour   (tour a m<bays>)  drives the marks the name lists, stops at each for
//          `stop` seconds and goes back to its dock. The name is all it is given:
//          the node does not know whose bays are whose.
//   reply  (reply b)  waits for b's own watcher (/b/view, watch_node.py) to have
//          made out which bay is c's from the tour b's laser saw, drives there,
//          stops, and goes back to its dock. The outcome it reports, e-reply-<k>, is
//          the bay it drove to.
//   leave  (leave c)  takes the robot's own crate, goes out by the gate, and the
//          gate shuts behind it.
//   fetch  (fetch r bay<k>)  drives to bay k's mark and takes its crate.
//
// A leg is a turn on the spot and a straight line; when a laser return lies on the
// line ahead, the dynamic window of the project's earlier demonstrations steers
// round it. The base is controlled from the odometry callback, in simulated time,
// so that a run is the same whatever the simulator's speed.

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
constexpr double kVMax = 0.26;          // m/s, a waffle's
constexpr double kWMax = 1.2;           // rad/s
constexpr double kAccelV = 0.5;         // m/s^2
constexpr double kAccelW = 3.0;         // rad/s^2
constexpr double kDt = 0.1;             // s, one tick of the controller
constexpr double kArrived = 0.05;       // m
constexpr double kAligned = 0.06;       // rad, a turn on the spot ends
constexpr double kAstray = 0.7;         // rad off the leg: stop and turn again
constexpr double kClearLine = 0.34;     // m a return keeps from the line ahead
constexpr double kAhead = 1.3;          // m of the line looked at
constexpr double kCollision = 0.27;     // m a return keeps from the base on an arc
constexpr double kHorizon = 1.6;        // s an arc is rolled
constexpr int kSteps = 12;

double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}
}  // namespace

class HallAction : public plansys2::ActionExecutorClient
{
public:
  HallAction()
  : plansys2::ActionExecutorClient("hall_action")
  {
    declare_parameter<std::string>("robot", "a");
    declare_parameter<std::string>("kind", "tour");
    declare_parameter<std::vector<double>>("mark_x", std::vector<double>{});
    declare_parameter<std::vector<double>>("mark_y", std::vector<double>{});
    declare_parameter<std::vector<double>>("crate_x", std::vector<double>{});
    declare_parameter<std::vector<double>>("crate_y", std::vector<double>{});
    declare_parameter<std::vector<double>>("dock", std::vector<double>{0.0, 0.0, 0.0});
    declare_parameter<double>("stop", 2.5);
    declare_parameter<double>("reply_stop", 4.0);
    declare_parameter<double>("wait", 60.0);
    declare_parameter<double>("out_y", -7.3);
    declare_parameter<double>("wall_y", -5.1);
    declare_parameter<double>("keep", 0.0);       // m from c's post; 0: c is not in the hall
    declare_parameter<double>("detour", 0.85);
    declare_parameter<int>("own_bay", 0);         // leave: the robot's own bay
    robot_ = get_parameter("robot").as_string();
    kind_ = get_parameter("kind").as_string();
    mx_ = get_parameter("mark_x").as_double_array();
    my_ = get_parameter("mark_y").as_double_array();
    cx_ = get_parameter("crate_x").as_double_array();
    cy_ = get_parameter("crate_y").as_double_array();
    dock_ = get_parameter("dock").as_double_array();

    cmd_ = create_publisher<geometry_msgs::msg::Twist>("/" + robot_ + "/cmd_vel", 10);
    const auto latched = rclcpp::QoS(20).reliable().transient_local();
    take_ = create_publisher<std_msgs::msg::String>("/crates/take", latched);
    gate_ = create_publisher<std_msgs::msg::String>("/gate", latched);
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/" + robot_ + "/odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr m) {on_odom(m);});
    scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/" + robot_ + "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(m);});
    if (kind_ == "reply") {
      view_ = create_subscription<std_msgs::msg::String>(
        "/" + robot_ + "/view", latched, [this](const std_msgs::msg::String::SharedPtr m) {
          // "... c=<k> ...": the bay of c's as this robot's own laser has it
          const auto p = m->data.find("c=");
          if (p == std::string::npos) {return;}
          const int k = std::atoi(m->data.c_str() + p + 2);
          std::lock_guard<std::mutex> lock(mutex_);
          if (k > 0) {seen_ = k;}
        });
    }
  }

  plansys2::CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    halt();
    steps_.clear();
    running_ = false;
    begun_ = false;
    return plansys2::ActionExecutorClient::on_deactivate(state);
  }

private:
  struct Step
  {
    enum Kind {GO, FACE, WAIT, TAKE, GATE} kind;
    double x{0.0}, y{0.0};       // GO: where; FACE: towards what; WAIT: x seconds
    std::string text{};          // TAKE, GATE: what is said
  };

  /// To (x, y) in a straight line, or, where that would pass within `keep` of c's post
  /// while c stands there, through a place beside it (tools/layout.py, leg).
  void go(double x, double y)
  {
    const double keep = get_parameter("keep").as_double(), off = get_parameter("detour").as_double();
    if (keep > 0.0) {
      const double lx = x - fx_, ly = y - fy_, n = std::hypot(lx, ly);
      const double s = std::clamp(-(fx_ * lx + fy_ * ly) / std::max(n * n, 1e-9), 0.0, 1.0);
      if (std::hypot(fx_ + s * lx, fy_ + s * ly) < keep && n > 1e-6) {
        const double side = fx_ * ly - fy_ * lx >= 0.0 ? 1.0 : -1.0;
        steps_.push_back({Step::GO, side * off * ly / n, -side * off * lx / n});
      }
    }
    steps_.push_back({Step::GO, x, y});
    fx_ = x;
    fy_ = y;
  }
  void face(double x, double y) {steps_.push_back({Step::FACE, x, y});}
  void wait(double s) {steps_.push_back({Step::WAIT, s, 0.0});}
  void home()
  {
    go(dock_[0], dock_[1]);
    face(dock_[0] + std::cos(dock_[2]), dock_[1] + std::sin(dock_[2]));
  }
  bool bay(int k) const {return k >= 1 && k <= static_cast<int>(mx_.size());}
  void to_mark(int k) {go(mx_[k - 1], my_[k - 1]);}
  void face_crate(int k) {face(cx_[k - 1], cy_[k - 1]);}
  void take(int k)
  {
    face_crate(k);
    wait(1.0);
    steps_.push_back({Step::TAKE, 0.0, 0.0, std::to_string(k) + " " + robot_});
    wait(1.0);
  }

  /// The steps of the action the executor named. Empty: not yet; false: never.
  bool plan(std::string & why)
  {
    const auto & args = get_arguments();
    if (kind_ == "tour") {
      if (args.size() < 2) {why = "no tour named"; return false;}
      for (const char ch : args[1].substr(1)) {
        const int k = ch - '0';
        if (!bay(k)) {why = "no such bay"; return false;}
        to_mark(k);
        wait(get_parameter("stop").as_double());
      }
      home();
      return true;
    }
    if (kind_ == "reply") {
      if (seen_ == 0) {return true;}
      went_ = seen_;
      to_mark(went_);
      face_crate(went_);
      wait(get_parameter("reply_stop").as_double());
      home();
      return true;
    }
    if (kind_ == "leave") {
      const int k = static_cast<int>(get_parameter("own_bay").as_int());
      if (!bay(k)) {why = "the robot knows no bay of its own"; return false;}
      to_mark(k);
      take(k);
      steps_.push_back({Step::GATE, 0.0, 0.0, "open"});
      go(0.0, -2.4);
      go(0.0, get_parameter("wall_y").as_double());
      go(0.0, get_parameter("out_y").as_double());
      steps_.push_back({Step::GATE, 0.0, 0.0, "shut"});
      wait(2.5);
      return true;
    }
    if (args.size() < 2 || args[1].rfind("bay", 0) != 0 || !bay(std::atoi(args[1].c_str() + 3))) {
      why = "no bay named";
      return false;
    }
    const int k = std::atoi(args[1].c_str() + 3);
    to_mark(k);
    take(k);
    return true;
  }

  void do_work() override
  {
    // finish() deactivates the node, which takes the lock again: it is let go first
    std::unique_lock<std::mutex> lock(mutex_);
    const double t = now().seconds();
    if (!begun_) {
      begun_ = true;
      running_ = false;
      steps_.clear();
      at_ = 0;
      began_ = t;
      went_ = 0;
    }
    if (steps_.empty()) {
      std::string why;
      fx_ = dock_[0];                    // a tour and a reply set out from the dock
      fy_ = dock_[1];
      if (!plan(why)) {
        RCLCPP_ERROR(get_logger(), "%s: %s", kind_.c_str(), why.c_str());
        begun_ = false;
        lock.unlock();
        finish(false, 0.0, why);
        return;
      }
      if (steps_.empty()) {
        if (t - began_ > get_parameter("wait").as_double()) {
          RCLCPP_ERROR(get_logger(), "reply: b's own laser never told it which bay is c's");
          begun_ = false;
          lock.unlock();
          finish(false, 0.0, "not made out");
          return;
        }
        send_feedback(0.0, "working out the tour");
        return;
      }
      RCLCPP_INFO(
        get_logger(), "%s %s %s: started", kind_.c_str(), robot_.c_str(),
        get_arguments().size() > 1 ? get_arguments()[1].c_str() : (went_ ? std::to_string(went_).c_str() : ""));
      at_ = 0;
      since_ = -1.0;
      turned_ = false;
      running_ = true;
    }
    if (at_ < steps_.size()) {
      send_feedback(static_cast<float>(at_) / static_cast<float>(steps_.size()), "driving");
      return;
    }
    running_ = false;
    begun_ = false;
    steps_.clear();
    RCLCPP_INFO(get_logger(), "%s %s: done in %.1f s", kind_.c_str(), robot_.c_str(), t - began_);
    const std::string outcome = kind_ == "reply" ? "e-reply-" + std::to_string(went_) : "";
    lock.unlock();
    finish(true, 1.0, kind_, outcome);
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr & m)
  {
    std::vector<std::pair<double, double>> pts;
    for (std::size_t i = 0; i < m->ranges.size(); ++i) {
      const double r = m->ranges[i];
      if (!std::isfinite(r) || r < m->range_min || r > 2.5) {continue;}
      const double a = m->angle_min + i * m->angle_increment;
      pts.emplace_back(r * std::cos(a) - 0.064, r * std::sin(a));      // in the base's frame
    }
    std::lock_guard<std::mutex> lock(mutex_);
    returns_ = std::move(pts);
  }

  void halt()
  {
    if (running_ || v_ != 0.0 || w_ != 0.0) {cmd_->publish(geometry_msgs::msg::Twist());}
    v_ = w_ = 0.0;
  }

  void send(double v, double w)
  {
    v_ = std::clamp(v, v_ - kAccelV * kDt, v_ + kAccelV * kDt);
    w_ = std::clamp(w, w_ - kAccelW * kDt, w_ + kAccelW * kDt);
    geometry_msgs::msg::Twist out;
    out.linear.x = v_;
    out.angular.z = w_;
    cmd_->publish(out);
  }

  /// No return within kClearLine of the line to the goal, over the next kAhead of it.
  bool line_clear(double gx, double gy) const
  {
    const double d = std::hypot(gx, gy), n = std::min(d, kAhead);
    const double ux = gx / std::max(d, 1e-9), uy = gy / std::max(d, 1e-9);
    for (const auto & p : returns_) {
      const double s = std::clamp(p.first * ux + p.second * uy, 0.0, n);
      if (std::hypot(p.first - s * ux, p.second - s * uy) < kClearLine) {return false;}
    }
    return true;
  }

  /// The dynamic window: the arc that gains most on the goal and touches nothing.
  void window(double gx, double gy, double & v, double & w) const
  {
    double best = -1e9;
    v = 0.0;
    w = std::copysign(0.6, std::atan2(gy, gx));
    for (int i = 0; i <= 6; ++i) {
      const double vi = kVMax * i / 6.0;
      for (int j = -10; j <= 10; ++j) {
        const double wj = kWMax * j / 10.0;
        double x = 0.0, y = 0.0, th = 0.0, near = 1e9;
        for (int k = 0; k < kSteps; ++k) {
          th += wj * kHorizon / kSteps;
          x += vi * std::cos(th) * kHorizon / kSteps;
          y += vi * std::sin(th) * kHorizon / kSteps;
          for (const auto & p : returns_) {near = std::min(near, std::hypot(p.first - x, p.second - y));}
        }
        if (vi > 0.0 && near < kCollision) {continue;}
        const double bearing = std::fabs(wrap(std::atan2(gy - y, gx - x) - th));
        const double score = std::hypot(gx, gy) - std::hypot(gx - x, gy - y) + 0.35 * std::min(near, 0.8) -
          0.08 * bearing - (vi == 0.0 ? 0.05 : 0.0);
        if (score > best) {best = score; v = vi; w = wj;}
      }
    }
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr & m)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = rclcpp::Time(m->header.stamp).seconds();
    if (!running_ || at_ >= steps_.size() || t - tick_ < kDt - 1e-3) {return;}
    tick_ = t;
    const auto & q = m->pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const Step & s = steps_[at_];
    if (since_ < 0.0) {since_ = t; turned_ = false;}
    if (s.kind == Step::WAIT) {
      send(0.0, 0.0);
      if (t - since_ >= s.x) {next();}
      return;
    }
    if (s.kind == Step::TAKE || s.kind == Step::GATE) {
      std_msgs::msg::String say;
      say.data = s.text;
      (s.kind == Step::TAKE ? take_ : gate_)->publish(say);
      RCLCPP_INFO(get_logger(), "%s: %s", s.kind == Step::TAKE ? "takes" : "gate", s.text.c_str());
      next();
      return;
    }
    const double dx = s.x - m->pose.pose.position.x, dy = s.y - m->pose.pose.position.y;
    const double d = std::hypot(dx, dy), bearing = wrap(std::atan2(dy, dx) - yaw);
    if (s.kind == Step::GO && d < kArrived) {
      send(0.0, 0.0);
      if (std::fabs(v_) < 0.02) {next();}
      return;
    }
    if (!turned_ || std::fabs(bearing) > kAstray) {
      turned_ = false;
      if (std::fabs(bearing) < kAligned && std::fabs(w_) < 0.35) {
        turned_ = true;
        if (s.kind == Step::FACE) {
          send(0.0, 0.0);
          next();
          return;
        }
      } else {
        send(0.0, std::clamp(2.2 * bearing, -kWMax, kWMax));
        return;
      }
    }
    const double gx = d * std::cos(bearing), gy = d * std::sin(bearing);
    double v = std::clamp(0.9 * d, 0.05, kVMax), w = std::clamp(2.0 * bearing, -kWMax, kWMax);
    if (!line_clear(gx, gy)) {window(gx, gy, v, w);}
    send(v, w);
  }

  void next()
  {
    ++at_;
    since_ = -1.0;
    turned_ = false;
    if (at_ >= steps_.size()) {cmd_->publish(geometry_msgs::msg::Twist()); v_ = w_ = 0.0;}
  }

  std::string robot_, kind_;
  std::vector<double> mx_, my_, cx_, cy_, dock_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr take_, gate_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr view_;
  std::mutex mutex_;
  std::vector<std::pair<double, double>> returns_;
  std::vector<Step> steps_;
  std::size_t at_{0};
  bool begun_{false}, running_{false}, turned_{false};
  double began_{0.0}, since_{-1.0}, tick_{-1.0};
  double v_{0.0}, w_{0.0};
  double fx_{0.0}, fy_{0.0};     // where the last planned leg ends
  int seen_{0}, went_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HallAction>();
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
