#include "bspline_opt/uniform_bspline.h"
#include "nav_msgs/msg/odometry.hpp"
#include "traj_utils/msg/bspline.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"
#include "std_msgs/msg/empty.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ros2top/ros2top.hpp>
#include <algorithm>
#include <cmath>

rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr pos_cmd_pub;

quadrotor_msgs::msg::PositionCommand cmd;
double pos_gain[3] = {0, 0, 0};
double vel_gain[3] = {0, 0, 0};

using ego_planner::UniformBspline;

bool receive_traj_ = false;
vector<UniformBspline> traj_;
double traj_duration_;
rclcpp::Time start_time_;
int traj_id_;

// yaw control
double last_yaw_, last_yaw_dot_;
double time_forward_;

// Goal yaw (from Bspline.yaw_pts) to turn to in place after the trajectory has finished.
bool have_goal_yaw_ = false;
double goal_yaw_ = 0.0;
double goal_yaw_rate_ = 0.5; // rad/s

void bsplineCallback(traj_utils::msg::Bspline::ConstPtr msg,rclcpp::Clock::SharedPtr clock)
{
  // parse pos traj

  Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());

  Eigen::VectorXd knots(msg->knots.size());
  for (size_t i = 0; i < msg->knots.size(); ++i)
  {
    knots(i) = msg->knots[i];
  }

  for (size_t i = 0; i < msg->pos_pts.size(); ++i)
  {
    pos_pts(0, i) = msg->pos_pts[i].x;
    pos_pts(1, i) = msg->pos_pts[i].y;
    pos_pts(2, i) = msg->pos_pts[i].z;
  }

  UniformBspline pos_traj(pos_pts, msg->order, 0.1);
  pos_traj.setKnot(knots);

  // parse yaw traj

  // Eigen::MatrixXd yaw_pts(msg->yaw_pts.size(), 1);
  // for (int i = 0; i < msg->yaw_pts.size(); ++i) {
  //   yaw_pts(i, 0) = msg->yaw_pts[i];
  // }

  // UniformBspline yaw_traj(yaw_pts, msg->order, msg->yaw_dt);
  start_time_ = rclcpp::Time(msg->start_time,clock->get_clock_type());
  traj_id_ = msg->traj_id;

  // Only trajectories that end at the goal carry a yaw; others keep the current yaw at the end.
  have_goal_yaw_ = !msg->yaw_pts.empty();
  if (have_goal_yaw_)
    goal_yaw_ = std::atan2(std::sin(msg->yaw_pts[0]), std::cos(msg->yaw_pts[0]));

  traj_.clear();
  traj_.push_back(pos_traj);
  traj_.push_back(traj_[0].getDerivative());
  traj_.push_back(traj_[1].getDerivative());

  traj_duration_ = traj_[0].getTimeSum();

  receive_traj_ = true;
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, rclcpp::Time &time_now, rclcpp::Time &time_last)
{
  // /clock may not have advanced since the last call (and dt is 0 on the first call). Dividing
  // by that dt gives NaN, which the yaw-rate filter below would then keep forever.
  if ((time_now - time_last).seconds() <= 1e-6)
    return {last_yaw_, last_yaw_dot_};

  constexpr double PI = 3.1415926;
  constexpr double YAW_DOT_MAX_PER_SEC = PI;
  // constexpr double YAW_DOT_DOT_MAX_PER_SEC = PI;
  std::pair<double, double> yaw_yawdot(0, 0);
  double yaw = 0;
  double yawdot = 0;

  Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_ ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
  double yaw_temp = dir.norm() > 0.1 ? atan2(dir(1), dir(0)) : last_yaw_;
  double max_yaw_change = YAW_DOT_MAX_PER_SEC * (time_now - time_last).seconds();
  if (yaw_temp - last_yaw_ > PI)
  {
    if (yaw_temp - last_yaw_ - 2 * PI < -max_yaw_change)
    {
      yaw = last_yaw_ - max_yaw_change;
      if (yaw < -PI)
        yaw += 2 * PI;

      yawdot = -YAW_DOT_MAX_PER_SEC;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ > PI)
        yawdot = -YAW_DOT_MAX_PER_SEC;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).seconds();
    }
  }
  else if (yaw_temp - last_yaw_ < -PI)
  {
    if (yaw_temp - last_yaw_ + 2 * PI > max_yaw_change)
    {
      yaw = last_yaw_ + max_yaw_change;
      if (yaw > PI)
        yaw -= 2 * PI;

      yawdot = YAW_DOT_MAX_PER_SEC;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ < -PI)
        yawdot = YAW_DOT_MAX_PER_SEC;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).seconds();
    }
  }
  else
  {
    if (yaw_temp - last_yaw_ < -max_yaw_change)
    {
      yaw = last_yaw_ - max_yaw_change;
      if (yaw < -PI)
        yaw += 2 * PI;

      yawdot = -YAW_DOT_MAX_PER_SEC;
    }
    else if (yaw_temp - last_yaw_ > max_yaw_change)
    {
      yaw = last_yaw_ + max_yaw_change;
      if (yaw > PI)
        yaw -= 2 * PI;

      yawdot = YAW_DOT_MAX_PER_SEC;
    }
    else
    {
      yaw = yaw_temp;
      if (yaw - last_yaw_ > PI)
        yawdot = -YAW_DOT_MAX_PER_SEC;
      else if (yaw - last_yaw_ < -PI)
        yawdot = YAW_DOT_MAX_PER_SEC;
      else
        yawdot = (yaw_temp - last_yaw_) / (time_now - time_last).seconds();
    }
  }

  if (fabs(yaw - last_yaw_) <= max_yaw_change)
    yaw = 0.5 * last_yaw_ + 0.5 * yaw; // nieve LPF
  yawdot = 0.5 * last_yaw_dot_ + 0.5 * yawdot;
  last_yaw_ = yaw;
  last_yaw_dot_ = yawdot;

  yaw_yawdot.first = yaw;
  yaw_yawdot.second = yawdot;

  return yaw_yawdot;
}

// Turn in place towards goal_yaw_ (shortest direction) at no more than goal_yaw_rate_.
std::pair<double, double> turn_to_goal_yaw(rclcpp::Time &time_now, rclcpp::Time &time_last)
{
  const double dt = std::clamp((time_now - time_last).seconds(), 0.0, 0.1);
  const double max_step = goal_yaw_rate_ * dt;
  const double err = std::atan2(std::sin(goal_yaw_ - last_yaw_), std::cos(goal_yaw_ - last_yaw_));

  double yaw, yawdot;
  if (std::fabs(err) <= max_step)
  {
    yaw = goal_yaw_;
    yawdot = 0.0;
  }
  else
  {
    yaw = last_yaw_ + std::copysign(max_step, err);
    yaw = std::atan2(std::sin(yaw), std::cos(yaw));
    yawdot = std::copysign(goal_yaw_rate_, err);
  }
  last_yaw_ = yaw;
  last_yaw_dot_ = yawdot;
  return {yaw, yawdot};
}

void cmdCallback(rclcpp::Clock::SharedPtr clock)
{
  /* no publishing before receive traj_ */
  if (!receive_traj_)
    return;

  // 统一时间源
  rclcpp::Time time_now = clock->now();
  double t_cur = (time_now - start_time_).seconds();

  // The planner is a separate process, so its /clock can be a tick ahead of ours: a new
  // trajectory may start slightly in our future. Begin at its start point.
  constexpr double CLOCK_SKEW_TOLERANCE = 0.1; // s
  if (t_cur < 0.0 && t_cur > -CLOCK_SKEW_TOLERANCE)
    t_cur = 0.0;

  Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), pos_f;
  std::pair<double, double> yaw_yawdot(0, 0);

  static rclcpp::Time time_last = time_now;
  static bool has_cmd = false;
  if (t_cur < traj_duration_ && t_cur >= 0.0)
  {
    pos = traj_[0].evaluateDeBoorT(t_cur);
    vel = traj_[1].evaluateDeBoorT(t_cur);
    acc = traj_[2].evaluateDeBoorT(t_cur);

    /*** calculate yaw ***/
    yaw_yawdot = calculate_yaw(t_cur, pos, time_now, time_last);
    /*** calculate yaw ***/

    double tf = min(traj_duration_, t_cur + 2.0);
    pos_f = traj_[0].evaluateDeBoorT(tf);
  }
  else if (t_cur >= traj_duration_)
  {
    /* hover when finish traj_ */
    pos = traj_[0].evaluateDeBoorT(traj_duration_);
    vel.setZero();
    acc.setZero();

    if (have_goal_yaw_)
    {
      // Arrived at the goal: hold position and turn to the requested yaw.
      yaw_yawdot = turn_to_goal_yaw(time_now, time_last);
    }
    else
    {
      yaw_yawdot.first = last_yaw_;
      yaw_yawdot.second = 0;
    }

    pos_f = pos;
  }
  else
  {
    // Clock went backwards (sim reset) or is not the planner's clock. Hold the last commanded
    // position instead of commanding the origin.
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("traj_server"), *clock, 1000,
                         "Trajectory starts %.2f s in the future (clock reset or mismatch?)", -t_cur);
    time_last = time_now;
    if (!has_cmd)
      return;
    pos << cmd.position.x, cmd.position.y, cmd.position.z;
    yaw_yawdot = {last_yaw_, 0.0};
  }
  time_last = time_now;

  cmd.header.stamp = time_now;
  // Publish the trajectory sample in its planning frame. The PX4 command
  // converter handles the camera_init -> px4_frd axis conversion.
  cmd.header.frame_id = "camera_init";
  cmd.trajectory_flag = quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;
  cmd.trajectory_id = traj_id_;

  cmd.position.x = pos(0);
  cmd.position.y = pos(1);
  cmd.position.z = pos(2);

  cmd.velocity.x = vel(0);
  cmd.velocity.y = vel(1);
  cmd.velocity.z = vel(2);

  cmd.acceleration.x = acc(0);
  cmd.acceleration.y = acc(1);
  cmd.acceleration.z = acc(2);

  cmd.yaw = yaw_yawdot.first;
  cmd.yaw_dot = yaw_yawdot.second;

  pos_cmd_pub->publish(cmd);
  has_cmd = true;
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("traj_server");

  auto bspline_sub = node->create_subscription<traj_utils::msg::Bspline>(
    "planning/bspline",
    10,
    [clock = node->get_clock()](
        traj_utils::msg::Bspline::ConstPtr msg)
    {
        bsplineCallback(msg, clock);
    });

  pos_cmd_pub = node->create_publisher<quadrotor_msgs::msg::PositionCommand>(
      "/position_cmd",
      50);

  // Node clock: follows /clock with use_sim_time, system time otherwise.
  auto cmd_timer = rclcpp::create_timer(
    node, node->get_clock(), rclcpp::Duration(std::chrono::milliseconds(10)),
    [clock = node->get_clock()]() {
      cmdCallback(clock);
    });

  /* control parameter */
  cmd.kx[0] = pos_gain[0];
  cmd.kx[1] = pos_gain[1];
  cmd.kx[2] = pos_gain[2];

  cmd.kv[0] = vel_gain[0];
  cmd.kv[1] = vel_gain[1];
  cmd.kv[2] = vel_gain[2];

  node->declare_parameter("traj_server/time_forward", -1.0);
  node->get_parameter("traj_server/time_forward", time_forward_);
  node->declare_parameter("traj_server/goal_yaw_rate", 0.5);
  node->get_parameter("traj_server/goal_yaw_rate", goal_yaw_rate_);

  last_yaw_ = 0.0;
  last_yaw_dot_ = 0.0;

  rclcpp::sleep_for(std::chrono::seconds(1));

  RCLCPP_WARN(node->get_logger(), "[Traj server]: ready.");

  // ros2top: register for CPU/RAM/GPU monitoring; heartbeat every 3 s, unregister on exit.
  const std::string top_name = node->get_fully_qualified_name();
  const bool top_registered = ros2top::register_node(
    top_name, {{"description", "EGO-Planner B-spline trajectory server (position commands)"}, {"node_type", "trajectory_server"}});
  const auto top_heartbeat = node->create_wall_timer(
    std::chrono::seconds(3), [top_name]() { ros2top::heartbeat(top_name); });
  rclcpp::spin(node);
  if (top_registered) {
    ros2top::unregister_node(top_name);
  }
  rclcpp::shutdown();

  return 0;
}
