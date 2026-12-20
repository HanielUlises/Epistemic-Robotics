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
// One action of the executor's vocabulary for one robot, whose topics begin with `prefix`,
// done as a list of steps the launch file writes from the layout. The parameter `scripts`
// holds one entry for each value the action's arguments after the robot may take,
// "<arguments>|<step>;<step>;...", the arguments separated by blanks. The steps:
//
//   go <x> <y>             a turn on the spot and a straight line
//   face <x> <y>           a turn towards a point
//   wait <s>               stands for s simulated seconds
//   until <t>              stands until simulated time t
//   say <topic> <text>     publishes a line of text
//   await <key> <s> [v]    stands until the line <key>=<value> comes on /<robot>/percept,
//                          /events or /hall/state after the action began; the value is the
//                          action's outcome. After s seconds the value is v, or the action
//                          fails if there is none.
//   watch <key>=<value>    from here on, if that line comes, the robot stops and the action
//                          ends with that value
//
// `outcomes` maps a value to the event of the epistemic action, "<arguments>/<value>|<event>".
//
// When a laser return lies on the line ahead, the dynamic window of the project's earlier
// demonstrations steers round it. The base is controlled from the odometry callback, in
// simulated time, so that a run is the same whatever the simulator's speed.

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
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
constexpr double kWMax = 1.2;           // rad/s
constexpr double kAccelV = 0.5;         // m/s^2
constexpr double kAccelW = 3.0;         // rad/s^2
constexpr double kDt = 0.1;             // s, one tick of the controller
constexpr double kArrived = 0.05;       // m
constexpr double kAligned = 0.06;       // rad, a turn on the spot ends
constexpr double kAstray = 0.7;         // rad off the leg: stop and turn again
constexpr double kClearLine = 0.27;     // m a return keeps from the line ahead
constexpr double kAhead = 1.0;          // m of the line looked at
constexpr double kCollision = 0.25;     // m a return keeps from the base on an arc
constexpr double kHorizon = 1.6;        // s an arc is rolled
constexpr int kSteps = 12;

double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}

std::vector<std::string> split(const std::string & s, char by)
{
  std::vector<std::string> out;
  std::istringstream in(s);
  for (std::string x; std::getline(in, x, by); ) {out.push_back(x);}
  return out;
}
}  // namespace

class RobotAction : public plansys2::ActionExecutorClient
{
public:
  RobotAction()
  : plansys2::ActionExecutorClient("robot_action")
  {
    declare_parameter<std::string>("prefix", "/a");
    declare_parameter<std::vector<std::string>>("scripts", std::vector<std::string>{});
    declare_parameter<std::vector<std::string>>("outcomes", std::vector<std::string>{});
    declare_parameter<double>("speed", 0.26);
    robot_ = get_parameter("prefix").as_string();
    speed_ = get_parameter("speed").as_double();
    const std::vector<std::string> scripts = get_parameter("scripts").as_string_array();      // copies: the parameters are temporaries
    const std::vector<std::string> outcomes = get_parameter("outcomes").as_string_array();
    for (const auto & s : scripts) {
      const auto p = s.find('|');
      if (p != std::string::npos) {scripts_[s.substr(0, p)] = s.substr(p + 1);}
    }
    for (const auto & s : outcomes) {
      const auto p = s.find('|');
      if (p != std::string::npos) {outcomes_[s.substr(0, p)] = s.substr(p + 1);}
    }
    cmd_ = create_publisher<geometry_msgs::msg::Twist>(robot_ + "/cmd_vel", 10);
    odom_ = create_subscription<nav_msgs::msg::Odometry>(
      robot_ + "/odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr m) {on_odom(m);});
    scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      robot_ + "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr m) {on_scan(m);});
    const auto hear = [this](const std_msgs::msg::String::SharedPtr m) {on_line(m->data);};
    lines_.push_back(create_subscription<std_msgs::msg::String>(robot_ + "/percept", 50, hear));
    lines_.push_back(create_subscription<std_msgs::msg::String>("/events", 50, hear));
    lines_.push_back(create_subscription<std_msgs::msg::String>("/hall/state", 50, hear));
    // the topics of every script are advertised before anything is said on them
    for (const auto & s : scripts_) {
      for (const auto & step : split(s.second, ';')) {
        std::istringstream in(step);
        std::string kind, topic;
        in >> kind >> topic;
        if (kind == "say") {talk(topic);}
      }
    }
  }

  plansys2::CallbackReturnT on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (running_) {cmd_->publish(geometry_msgs::msg::Twist());}
    v_ = w_ = 0.0;
    steps_.clear();
    running_ = begun_ = false;
    return plansys2::ActionExecutorClient::on_deactivate(state);
  }

private:
  struct Step
  {
    std::string kind, text, key, otherwise;
    double x{0.0}, y{0.0};
  };

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr talk(const std::string & topic)
  {
    auto & p = says_[topic];
    if (!p) {p = create_publisher<std_msgs::msg::String>(topic, rclcpp::QoS(50).reliable().transient_local());}
    return p;
  }

  bool read(const std::string & script, std::string & why)
  {
    for (const auto & s : split(script, ';')) {
      std::istringstream in(s);
      Step t;
      in >> t.kind;
      if (t.kind == "go" || t.kind == "face") {
        in >> t.x >> t.y;
      } else if (t.kind == "wait" || t.kind == "until") {
        in >> t.x;
      } else if (t.kind == "say") {
        in >> t.key >> std::ws;
        std::getline(in, t.text);
      } else if (t.kind == "await") {
        in >> t.key >> t.x;
        in >> t.otherwise;
        in.clear();
      } else if (t.kind == "watch") {
        in >> t.key;
      } else if (!t.kind.empty()) {
        why = "no such step: " + s;
        return false;
      }
      if (in.fail() && !in.eof()) {why = "step not read: " + s; return false;}
      if (!t.kind.empty()) {steps_.push_back(t);}
    }
    return true;
  }

  void do_work() override
  {
    // finish() deactivates the node, which takes the lock again: it is let go first
    std::unique_lock<std::mutex> lock(mutex_);
    const auto & args = get_arguments();
    if (!begun_) {
      std::string key;
      for (std::size_t i = 1; i < args.size(); ++i) {key += (i > 1 ? " " : "") + args[i];}
      key_ = key;
      std::string why = "no script for '" + key + "'";
      steps_.clear();
      const auto it = scripts_.find(key);
      if (it == scripts_.end() || !read(it->second, why)) {
        RCLCPP_ERROR(get_logger(), "%s", why.c_str());
        lock.unlock();
        finish(false, 0.0, why);
        return;
      }
      heard_.clear();
      watched_.clear();
      value_.clear();
      failed_.clear();
      at_ = 0;
      since_ = -1.0;
      turned_ = false;
      began_ = now().seconds();
      begun_ = running_ = true;
      RCLCPP_INFO(get_logger(), "%s %s: started", get_name(), key.c_str());
    }
    if (at_ < steps_.size() && failed_.empty()) {
      send_feedback(static_cast<float>(at_) / static_cast<float>(steps_.size()), steps_[at_].kind);
      return;
    }
    running_ = begun_ = false;
    const std::string failed = failed_;
    std::string outcome;
    if (!outcomes_.empty()) {
      const auto it = outcomes_.find(key_ + "/" + value_);
      outcome = it == outcomes_.end() ? "" : it->second;
    }
    RCLCPP_INFO(
      get_logger(), "%s: %s in %.1f s%s%s", get_name(), failed.empty() ? "done" : failed.c_str(),
      now().seconds() - began_, value_.empty() ? "" : ", ", value_.c_str());
    const std::string value = value_;
    lock.unlock();
    finish(failed.empty(), failed.empty() ? 1.0 : 0.0, failed.empty() ? value : failed, outcome);
  }

  void on_line(const std::string & line)
  {
    std::istringstream in(line);
    std::string pair;
    in >> pair;
    const auto p = pair.find('=');
    if (p == std::string::npos) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_) {return;}
    heard_[pair.substr(0, p)] = pair.substr(p + 1);
    if (!watched_.empty() && pair == watched_) {
      value_ = pair.substr(p + 1);
      at_ = steps_.size();
      cmd_->publish(geometry_msgs::msg::Twist());
      v_ = w_ = 0.0;
    }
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
      const double vi = speed_ * i / 6.0;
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
    const Step & s = steps_[at_];
    if (since_ < 0.0) {since_ = t; turned_ = false;}
    if (s.kind == "wait" || s.kind == "until") {
      send(0.0, 0.0);
      if (t >= (s.kind == "wait" ? since_ + s.x : s.x)) {next();}
      return;
    }
    if (s.kind == "say") {
      std_msgs::msg::String say;
      say.data = s.text;
      talk(s.key)->publish(say);
      RCLCPP_INFO(get_logger(), "%s: %s", s.key.c_str(), s.text.c_str());
      next();
      return;
    }
    if (s.kind == "watch") {
      watched_ = s.key;
      next();
      return;
    }
    if (s.kind == "await") {
      send(0.0, 0.0);
      const auto it = heard_.find(s.key);
      if (it != heard_.end()) {
        value_ = it->second;
        next();
      } else if (t - since_ >= s.x) {
        if (s.otherwise.empty()) {
          failed_ = "no " + s.key;
        } else {
          value_ = s.otherwise;
          next();
        }
      }
      return;
    }
    const auto & q = m->pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double dx = s.x - m->pose.pose.position.x, dy = s.y - m->pose.pose.position.y;
    const double d = std::hypot(dx, dy), bearing = wrap(std::atan2(dy, dx) - yaw);
    if (s.kind == "go" && d < kArrived) {
      send(0.0, 0.0);
      if (std::fabs(v_) < 0.02) {next();}
      return;
    }
    if (!turned_ || std::fabs(bearing) > kAstray) {
      turned_ = false;
      if (std::fabs(bearing) < kAligned && std::fabs(w_) < 0.35) {
        turned_ = true;
        if (s.kind == "face") {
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
    double v = std::clamp(0.9 * d, 0.05, speed_), w = std::clamp(2.0 * bearing, -kWMax, kWMax);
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

  std::string robot_;
  double speed_{0.26};
  std::map<std::string, std::string> scripts_, outcomes_, heard_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> says_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> lines_;
  std::mutex mutex_;
  std::vector<std::pair<double, double>> returns_;
  std::vector<Step> steps_;
  std::size_t at_{0};
  std::string key_, watched_, value_, failed_;
  bool begun_{false}, running_{false}, turned_{false};
  double began_{0.0}, since_{-1.0}, tick_{-1.0};
  double v_{0.0}, w_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RobotAction>();
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
