#pragma once

#include "frontier_viewpoint_selection/route_planner.hpp"

#include <dsp_interfaces/srv/path_costs.hpp>
#include <dsp_interfaces/srv/set_goal.hpp>
#include <frontier_segmentation/msg/batch_request.hpp>
#include <frontier_viewpoint_optimization/msg/optimized_frontier_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <Eigen/Core>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace frontier_viewpoint_selection {

class FrontierViewpointSelection final : public rclcpp::Node {
public:
    FrontierViewpointSelection();
    ~FrontierViewpointSelection() override;

private:
    // Node clock (ROS time: /clock with use_sim_time, otherwise system time), so that all
    // durations scale with the simulation speed.
    struct Clock {
        using duration = std::chrono::nanoseconds;
        using time_point = std::chrono::time_point<Clock, duration>;
        static inline rclcpp::Clock::SharedPtr source;
        static time_point now() { return time_point(duration(source->now().nanoseconds())); }
    };
    using Vector = Eigen::Vector3d;
    using Array = frontier_viewpoint_optimization::msg::OptimizedFrontierArray;
    using BatchRequest = frontier_segmentation::msg::BatchRequest;
    using PathCosts = dsp_interfaces::srv::PathCosts;
    using SetGoal = dsp_interfaces::srv::SetGoal;
    using Trigger = std_srvs::srv::Trigger;

    // WAITING: idle until the start service is called (when wait_for_start_trigger is true).
    // COMPUTE: frontiers and viewpoints are being computed for the next decision.
    // SELECT_GOAL: DSP costs are requested and the route is searched.
    // NAVIGATING: committed to a goal. Shortly before it is reached, one batch is computed in advance
    // (prefetch) so that only what changed until arrival is left to do there.
    enum class State { WAITING, COMPUTE, SELECT_GOAL, NAVIGATING, REPLAN, GOAL_REACHED, FINISHED };

    // The viewpoints of one batch and what is known about getting to them. DSP is asked twice: for
    // the legs from the start to every viewpoint, then for all legs within the shortlist.
    struct Decision {
        uint32_t batch{0};
        bool warm_up{false};  // prefetch: only fills DSP's leg cache, nothing is chosen
        Vector start{0.0, 0.0, 0.0};
        std::vector<uint32_t> ids;
        std::vector<geometry_msgs::msg::PoseStamped> poses;
        std::vector<Vector> positions;
        std::vector<double> information, gaussian, rewards;
        std::vector<RouteLeg> legs;
        std::vector<std::size_t> listed;  // shortlist, as indices into the vectors above
        std::vector<RouteLeg> between;    // listed x listed
        Vector gaussian_mean{0.0, 0.0, 0.0};
        uint32_t reused{0}, computed{0};
        Clock::time_point requested{}, viewpoints_received{}, legs_received{};
    };
    enum class CostStage { NONE, LEGS, PAIRS };

    void viewpointsCb(Array::SharedPtr msg);
    void odomCb(nav_msgs::msg::Odometry::SharedPtr msg);
    void startCb(const std::shared_ptr<Trigger::Request> request, std::shared_ptr<Trigger::Response> response);
    void finishCb(const std::shared_ptr<Trigger::Request> request, std::shared_ptr<Trigger::Response> response);
    void planningFailureCb(const std::shared_ptr<Trigger::Request> request, std::shared_ptr<Trigger::Response> response);
    void tick();
    void heartbeatCb();
    void registerTop();
    void unregisterTop();

    // Batches
    void requestBatch(const char *reason, bool prefetch, const Vector &origin, Clock::time_point not_before);
    Vector costOrigin() const;

    // Decisions
    void beginDecision(const Array &msg, bool warm_up);
    void failDecision(const char *reason);
    void serviceCosts();
    void sendCostRequest();
    void cancelCosts();
    void costResponse(uint64_t token, rclcpp::Client<PathCosts>::SharedFuture future);
    void legsKnown(const PathCosts::Response &response);
    void decide();
    void logDecision(const Route &route, double route_ms) const;
    bool onCooldown(uint32_t id) const;
    Vector gaussianMean(const std::vector<Vector> &positions) const;
    double gaussianBonus(const Vector &position, const Vector &mean) const;

    // Goals
    void sendHoldPose();
    void sendCommand(const geometry_msgs::msg::PoseStamped &pose);
    void cancelCommand();
    void serviceCommand();
    void commandResponse(uint64_t token, rclcpp::Client<SetGoal>::SharedFuture future);
    void startGoal(std::size_t index);
    void abandonGoal(const char *reason);
    void putOnCooldown(uint32_t id);
    bool withinPosition() const;
    double yawError() const;
    bool arrived() const;
    void processStateMachine();
    void publishStatus();
    std::string stateName() const;
    static double seconds(Clock::duration duration) { return std::chrono::duration<double>(duration).count(); }
    static Clock::duration toDuration(double seconds) { return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds)); }
    static Vector point(const geometry_msgs::msg::Point &p);
    static geometry_msgs::msg::Point pointMsg(const Vector &p);

    rclcpp::Subscription<Array>::SharedPtr viewpoints_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Client<PathCosts>::SharedPtr cost_client_;
    rclcpp::Service<Trigger>::SharedPtr planning_failure_service_;
    rclcpp::Service<Trigger>::SharedPtr start_service_;
    rclcpp::Service<Trigger>::SharedPtr finish_service_;
    rclcpp::Client<SetGoal>::SharedPtr command_client_;  // DSP /dsp/set_goal
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    rclcpp::Publisher<BatchRequest>::SharedPtr batch_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;

    std::unordered_map<uint32_t, Clock::time_point> cooldown_until_;

    std::string odom_frame_;
    Vector robot_{0.0, 0.0, 0.0};
    geometry_msgs::msg::Quaternion robot_orientation_;
    bool have_odom_{false};

    State state_{State::WAITING};
    std::string published_state_;
    std::chrono::steady_clock::time_point state_published_{};

    // Batches: the open request of each kind, until it is answered.
    uint32_t batch_id_{0};
    std::optional<uint32_t> open_batch_;
    std::optional<uint32_t> prefetch_batch_;
    Clock::time_point open_started_{}, prefetch_started_{};
    Clock::time_point batch_not_before_{};

    // The decision being made.
    Decision decision_;
    CostStage cost_stage_{CostStage::NONE};
    bool cost_inflight_{false};
    uint64_t cost_request_token_{0};
    int64_t cost_request_id_{0};
    Clock::time_point cost_sent_{};
    Clock::time_point select_started_{};

    // The committed goal.
    std::optional<uint32_t> goal_id_;
    geometry_msgs::msg::PoseStamped goal_pose_;
    std::optional<Vector> last_goal_;  // kept after arrival: the next legs start there
    Clock::time_point arrived_since_{};
    Clock::time_point last_progress_time_{};
    double closest_goal_distance_{std::numeric_limits<double>::infinity()};
    double smallest_yaw_error_{std::numeric_limits<double>::infinity()};
    double prefetch_at_{0.0};  // distance to this goal at which the next batch is computed in advance
    bool prefetch_requested_{false};
    std::string replan_reason_{"navigation goal invalidated"};

    // Latest goal/hold pose; re-sent to DSP's set_goal service until it answers success=true.
    std::optional<geometry_msgs::msg::PoseStamped> pending_command_;
    bool command_inflight_{false};
    uint64_t command_request_token_{0};
    int64_t command_request_id_{0};
    uint32_t command_attempts_{0};
    Clock::time_point command_last_sent_{};

    bool ros2top_registered_{false};
    std::string viewpoints_topic_;
    std::string odom_topic_;
    std::string cost_service_;
    std::string planning_failure_service_name_;
    std::string start_service_name_;
    std::string finish_service_name_;
    std::string batch_request_topic_;
    std::string command_service_;
    double command_retry_{0.5};
    double command_timeout_{2.0};
    double information_weight_{1.0};
    RouteWeights weights_;
    double gaussian_weight_{15.0};
    double gaussian_sigma_xy_{8.0};
    double gaussian_sigma_z_{3.0};
    std::string gaussian_mean_mode_{"viewpoint_mean"};
    Vector gaussian_fixed_mean_{0.0, 0.0, 0.0};
    double service_timeout_{4.0};
    double batch_timeout_{60.0};
    double batch_retry_{3.0};
    double selection_timeout_{20.0};
    double no_progress_timeout_{50.0};
    double progress_increment_{0.5};
    double yaw_progress_{0.0873};
    double arrival_tolerance_{0.5};
    double arrival_yaw_tolerance_{0.1745};
    double arrival_hold_{0.2};
    double observation_settle_{0.3};
    double prefetch_distance_{3.0};
    double visited_cooldown_{30.0};
    int shortlist_size_{10};
    bool wait_for_start_{true};
};

}  // namespace frontier_viewpoint_selection
