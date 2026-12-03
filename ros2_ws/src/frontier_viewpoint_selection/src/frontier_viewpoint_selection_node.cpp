#include "frontier_viewpoint_selection/frontier_viewpoint_selection.hpp"

#include <nlohmann/json.hpp>
#include <ros2top/ros2top.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace frontier_viewpoint_selection {
namespace {

constexpr double kPi = 3.14159265358979323846;
// A leg request that could not be answered (no map yet) is repeated after this long [s].
constexpr double kCostRetry = 0.5;

bool validPose(const geometry_msgs::msg::PoseStamped &pose) {
    const auto &p = pose.pose.position;
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

}  // namespace

FrontierViewpointSelection::Vector FrontierViewpointSelection::point(const geometry_msgs::msg::Point &p) {
    return Vector(p.x, p.y, p.z);
}

geometry_msgs::msg::Point FrontierViewpointSelection::pointMsg(const Vector &p) {
    geometry_msgs::msg::Point result;
    result.x = p.x();
    result.y = p.y();
    result.z = p.z();
    return result;
}

FrontierViewpointSelection::FrontierViewpointSelection() : rclcpp::Node("frontier_viewpoint_selection_node") {
    Clock::source = get_clock();
    viewpoints_topic_ = declare_parameter<std::string>("optimized_topic", "/frontier_viewpoints");
    odom_topic_ = declare_parameter<std::string>("odometry_topic", "/Odometry");
    cost_service_ = declare_parameter<std::string>("dsp_costs_service", "/dsp/path_costs");
    planning_failure_service_name_ = declare_parameter<std::string>("planning_failure_service", "/dsp/planning_failure");
    start_service_name_ = declare_parameter<std::string>("start_service", "/frontier_viewpoint_selection/start");
    finish_service_name_ = declare_parameter<std::string>("finish_service", "/frontier_viewpoint_selection/finish");
    command_service_ = declare_parameter<std::string>("dsp_set_goal_service", "/dsp/set_goal");
    batch_request_topic_ = declare_parameter<std::string>("batch_request_topic", "/frontier_navigation/batch_request");
    command_retry_ = declare_parameter<double>("goal_command_retry_seconds", 0.5);
    command_timeout_ = declare_parameter<double>("goal_command_timeout_seconds", 2.0);
    information_weight_ = declare_parameter<double>("information_weight", 1.0);
    weights_.cost_weight = declare_parameter<double>("path_cost_weight", 0.03);
    weights_.distance_weight = declare_parameter<double>("path_distance_weight", 0.8);
    weights_.discount = declare_parameter<double>("route_visit_discount", 0.95);
    gaussian_weight_ = declare_parameter<double>("gaussian_weight", 15.0);
    gaussian_sigma_xy_ = declare_parameter<double>("gaussian_sigma_xy", 8.0);
    gaussian_sigma_z_ = declare_parameter<double>("gaussian_sigma_z", 3.0);
    gaussian_mean_mode_ = declare_parameter<std::string>("gaussian_mean_mode", "viewpoint_mean");
    gaussian_fixed_mean_ = Vector(declare_parameter<double>("gaussian_fixed_mean_x", 0.0), declare_parameter<double>("gaussian_fixed_mean_y", 0.0), declare_parameter<double>("gaussian_fixed_mean_z", 0.0));
    shortlist_size_ = declare_parameter<int>("max_rank_candidates", 10);
    service_timeout_ = declare_parameter<double>("dsp_service_timeout_seconds", 4.0);
    batch_timeout_ = declare_parameter<double>("batch_timeout_seconds", 60.0);
    batch_retry_ = declare_parameter<double>("batch_retry_seconds", 3.0);
    selection_timeout_ = declare_parameter<double>("selection_timeout_seconds", 20.0);
    no_progress_timeout_ = declare_parameter<double>("navigation_no_progress_timeout_seconds", 50.0);
    progress_increment_ = declare_parameter<double>("navigation_progress_increment", 0.5);
    yaw_progress_ = declare_parameter<double>("navigation_yaw_progress_deg", 5.0) * kPi / 180.0;
    arrival_tolerance_ = declare_parameter<double>("arrival_position_tolerance", 0.5);
    arrival_yaw_tolerance_ = declare_parameter<double>("arrival_yaw_tolerance_deg", 10.0) * kPi / 180.0;
    arrival_hold_ = declare_parameter<double>("arrival_hold_seconds", 0.2);
    // The next goal is decided on the first map received this long after arrival.
    observation_settle_ = declare_parameter<double>("observation_settle_seconds", 0.3);
    // Distance to the goal at which the next batch is computed in advance. 0: off.
    prefetch_distance_ = declare_parameter<double>("prefetch_distance_m", 3.0);
    visited_cooldown_ = declare_parameter<double>("visited_frontier_cooldown_seconds", 30.0);
    wait_for_start_ = declare_parameter<bool>("wait_for_start_trigger", true);
    state_ = wait_for_start_ ? State::WAITING : State::COMPUTE;

    if (shortlist_size_ <= 0 || shortlist_size_ > 12) {
        throw std::invalid_argument("max_rank_candidates must be in [1, 12].");
    }
    if (service_timeout_ <= 0.0) {
        throw std::invalid_argument("dsp_service_timeout_seconds must be positive.");
    }
    if (command_retry_ <= 0.0 || command_timeout_ <= 0.0) {
        throw std::invalid_argument("goal_command_retry_seconds and goal_command_timeout_seconds must be positive.");
    }
    if (arrival_tolerance_ <= 0.0 || observation_settle_ < 0.0 || prefetch_distance_ < 0.0 || no_progress_timeout_ <= 0.0 || progress_increment_ <= 0.0) {
        throw std::invalid_argument("Invalid navigation/arrival parameter.");
    }
    if (arrival_yaw_tolerance_ <= 0.0 || arrival_hold_ < 0.0 || yaw_progress_ <= 0.0 || visited_cooldown_ < 0.0 || batch_timeout_ <= 0.0 || batch_retry_ < 0.0 || selection_timeout_ <= 0.0) {
        throw std::invalid_argument("Invalid goal lifecycle parameter.");
    }
    if (information_weight_ < 0.0 || weights_.cost_weight < 0.0 || weights_.distance_weight < 0.0 || gaussian_weight_ < 0.0) {
        throw std::invalid_argument("Utility weights must be nonnegative.");
    }
    if (!std::isfinite(gaussian_weight_) || !std::isfinite(gaussian_sigma_xy_) || !std::isfinite(gaussian_sigma_z_) || gaussian_sigma_xy_ <= 0.0 || gaussian_sigma_z_ < 0.0 || !gaussian_fixed_mean_.allFinite()) {
        throw std::invalid_argument("Gaussian parameters must be finite; gaussian_sigma_xy must be positive and gaussian_sigma_z must be nonnegative.");
    }
    if (gaussian_mean_mode_ != "viewpoint_mean" && gaussian_mean_mode_ != "robot" && gaussian_mean_mode_ != "fixed") {
        throw std::invalid_argument("gaussian_mean_mode must be viewpoint_mean, robot, or fixed.");
    }
    if (weights_.discount <= 0.0 || weights_.discount > 1.0) {
        throw std::invalid_argument("route_visit_discount must be in (0, 1].");
    }

    robot_orientation_.w = 1.0;
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    viewpoints_sub_ = create_subscription<Array>(viewpoints_topic_, latched, std::bind(&FrontierViewpointSelection::viewpointsCb, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::QoS(10), std::bind(&FrontierViewpointSelection::odomCb, this, std::placeholders::_1));

    cost_client_ = create_client<PathCosts>(cost_service_);

    planning_failure_service_ = create_service<Trigger>(planning_failure_service_name_, std::bind(&FrontierViewpointSelection::planningFailureCb, this, std::placeholders::_1, std::placeholders::_2));

    start_service_ = create_service<Trigger>(start_service_name_, std::bind(&FrontierViewpointSelection::startCb, this, std::placeholders::_1, std::placeholders::_2));

    finish_service_ = create_service<Trigger>(finish_service_name_, std::bind(&FrontierViewpointSelection::finishCb, this, std::placeholders::_1, std::placeholders::_2));

    command_client_ = create_client<SetGoal>(command_service_);
    batch_pub_ = create_publisher<BatchRequest>(batch_request_topic_, latched);
    state_pub_ = create_publisher<std_msgs::msg::String>("~/state", rclcpp::QoS(10));
    timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&FrontierViewpointSelection::tick, this));
    registerTop();
    heartbeat_timer_ = create_wall_timer(std::chrono::seconds(3), std::bind(&FrontierViewpointSelection::heartbeatCb, this));
#ifndef __OPTIMIZE__
    RCLCPP_WARN(get_logger(), "Compiled without optimisation; rebuild with -DCMAKE_BUILD_TYPE=Release.");
#endif
    RCLCPP_INFO(get_logger(), "Viewpoint selector started: Gaussian mean=%s weight=%.2f, arrival %.2f m, settle %.2f s, prefetch at %.1f m, start service %s, finish service %s, DSP services %s and %s", gaussian_mean_mode_.c_str(), gaussian_weight_, arrival_tolerance_, observation_settle_, prefetch_distance_, start_service_name_.c_str(), finish_service_name_.c_str(), cost_service_.c_str(), command_service_.c_str());
    if (wait_for_start_) {
        RCLCPP_INFO(get_logger(), "Waiting for start trigger: ros2 service call %s std_srvs/srv/Trigger", start_service_name_.c_str());
    }
}

FrontierViewpointSelection::~FrontierViewpointSelection() {
    cancelCosts();
    if (command_inflight_) {
        command_client_->remove_pending_request(command_request_id_);
    }
    unregisterTop();
}

void FrontierViewpointSelection::registerTop() {
    const nlohmann::json metadata = {
        {"description", "Committed frontier viewpoint selection with Gaussian spatial reward and route search on DSP path costs"},
        {"version", "1.0.0"},
        {"node_type", "exploration_viewpoint_selector"},
        {"topics_subscribed", viewpoints_topic_ + ", " + odom_topic_},
        {"topics_published", batch_request_topic_ + ", ~/state"},
        {"services_provided", start_service_name_ + ", " + finish_service_name_ + ", " + planning_failure_service_name_},
        {"services_consumed", cost_service_ + ", " + command_service_}};
    ros2top_registered_ = ros2top::register_node("/" + std::string(get_name()), metadata);
    if (!ros2top_registered_) {
        RCLCPP_WARN(get_logger(), "ros2top registration failed.");
    }
}

void FrontierViewpointSelection::unregisterTop() {
    if (ros2top_registered_) {
        ros2top::unregister_node("/" + std::string(get_name()));
    }
}

void FrontierViewpointSelection::heartbeatCb() {
    if (ros2top_registered_) {
        ros2top::heartbeat("/" + std::string(get_name()));
    }
}

// ---------------------------------------------------------------------------------------------
// Batches
// ---------------------------------------------------------------------------------------------

// Asks frontier segmentation (and, through it, viewpoint optimization) for one full computation.
void FrontierViewpointSelection::requestBatch(const char *reason, bool prefetch, const Vector &origin, Clock::time_point not_before) {
    BatchRequest request;
    request.id = ++batch_id_;
    request.prefetch = prefetch;
    request.origin = pointMsg(origin);
    request.not_before = rclcpp::Time(not_before.time_since_epoch().count(), get_clock()->get_clock_type());
    (prefetch ? prefetch_batch_ : open_batch_) = batch_id_;
    (prefetch ? prefetch_started_ : open_started_) = Clock::now();
    batch_pub_->publish(request);
    RCLCPP_INFO(get_logger(), "Batch %u requested%s: %s.", batch_id_, prefetch ? " in advance" : "", reason);
}

// Where the next leg starts. While the drone is at the goal it just reached, that is the goal itself,
// so that the legs computed on the way there still apply.
FrontierViewpointSelection::Vector FrontierViewpointSelection::costOrigin() const {
    return last_goal_ && (robot_ - *last_goal_).norm() <= arrival_tolerance_ ? *last_goal_ : robot_;
}

void FrontierViewpointSelection::viewpointsCb(Array::SharedPtr msg) {
    // Only answers to the open requests count. Anything else (a latched message from before, a late
    // one) is ignored, so the viewpoints stay fixed from selection until the goal is reached.
    const Clock::time_point stamp(Clock::duration(rclcpp::Time(msg->header.stamp).nanoseconds()));
    if (open_batch_ && msg->batch_id == *open_batch_ && stamp >= open_started_ && (state_ == State::COMPUTE || state_ == State::GOAL_REACHED)) {
        open_batch_.reset();
        state_ = State::SELECT_GOAL;
        select_started_ = Clock::now();
        beginDecision(*msg, false);
    } else if (prefetch_batch_ && msg->batch_id == *prefetch_batch_ && stamp >= prefetch_started_) {
        prefetch_batch_.reset();
        if (state_ == State::NAVIGATING) {
            beginDecision(*msg, true);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Decisions
// ---------------------------------------------------------------------------------------------

bool FrontierViewpointSelection::onCooldown(uint32_t id) const {
    const auto cooldown = cooldown_until_.find(id);
    return cooldown != cooldown_until_.end() && Clock::now() < cooldown->second;
}

FrontierViewpointSelection::Vector FrontierViewpointSelection::gaussianMean(const std::vector<Vector> &positions) const {
    if (gaussian_mean_mode_ == "fixed") {
        return gaussian_fixed_mean_;
    }
    if (gaussian_mean_mode_ == "robot" || positions.empty()) {
        return robot_;
    }
    Vector mean = Vector::Zero();
    for (const Vector &position : positions) {
        mean += position;
    }
    return mean / static_cast<double>(positions.size());
}

double FrontierViewpointSelection::gaussianBonus(const Vector &position, const Vector &mean) const {
    const Vector delta = position - mean;
    const double horizontal = (delta.x() * delta.x() + delta.y() * delta.y()) / (gaussian_sigma_xy_ * gaussian_sigma_xy_);
    const double vertical = gaussian_sigma_z_ == 0.0 ? 0.0 : (delta.z() * delta.z()) / (gaussian_sigma_z_ * gaussian_sigma_z_);
    return gaussian_weight_ * std::exp(-0.5 * (horizontal + vertical));
}

void FrontierViewpointSelection::beginDecision(const Array &msg, bool warm_up) {
    cancelCosts();
    Decision decision;
    decision.batch = msg.batch_id;
    decision.warm_up = warm_up;
    decision.start = warm_up ? point(goal_pose_.pose.position) : costOrigin();
    decision.requested = warm_up ? prefetch_started_ : open_started_;
    decision.viewpoints_received = Clock::now();
    if (!msg.viewpoints.empty() && msg.header.frame_id != odom_frame_) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Frame mismatch: viewpoints='%s' odometry='%s'. Provide poses in one world frame.", msg.header.frame_id.c_str(), odom_frame_.c_str());
        if (!warm_up) {
            failDecision("viewpoints and odometry are in different frames");
        }
        return;
    }
    for (const auto &view : msg.viewpoints) {
        // The goal being approached will be on cooldown by the time the decision is made.
        const bool current_goal = warm_up && goal_id_ && view.id == *goal_id_;
        if (!validPose(view.viewpoint) || !std::isfinite(view.objective_score) || onCooldown(view.id) || current_goal) {
            continue;
        }
        decision.ids.push_back(view.id);
        decision.poses.push_back(view.viewpoint);
        decision.poses.back().header.frame_id = msg.header.frame_id;
        decision.positions.push_back(point(view.viewpoint.pose.position));
        decision.information.push_back(information_weight_ * view.objective_score);
    }
    if (decision.ids.empty()) {
        if (!warm_up) {
            failDecision("no viewpoints available");
        }
        return;
    }
    decision.gaussian_mean = gaussianMean(decision.positions);
    for (std::size_t i = 0; i < decision.ids.size(); ++i) {
        decision.gaussian.push_back(gaussianBonus(decision.positions[i], decision.gaussian_mean));
        decision.rewards.push_back(decision.information[i] + decision.gaussian[i]);
    }
    decision_ = std::move(decision);
    cost_stage_ = CostStage::LEGS;
    serviceCosts();
}

void FrontierViewpointSelection::failDecision(const char *reason) {
    RCLCPP_WARN(get_logger(), "No goal selected (%s); computing a new batch.", reason);
    cancelCosts();
    open_batch_.reset();
    batch_not_before_ = Clock::now() + toDuration(batch_retry_);
    state_ = State::COMPUTE;
}

void FrontierViewpointSelection::cancelCosts() {
    if (cost_inflight_) {
        cost_client_->remove_pending_request(cost_request_id_);
        cost_inflight_ = false;
    }
    ++cost_request_token_;
    cost_stage_ = CostStage::NONE;
    cost_sent_ = Clock::time_point{};
}

// Sends the next cost request, or gives up on one that is not answered.
void FrontierViewpointSelection::serviceCosts() {
    if (cost_stage_ == CostStage::NONE) {
        return;
    }
    const auto current = Clock::now();
    if (cost_inflight_) {
        if (seconds(current - cost_sent_) < service_timeout_) {
            return;
        }
        cost_client_->remove_pending_request(cost_request_id_);
        ++cost_request_token_;
        cost_inflight_ = false;
        RCLCPP_WARN(get_logger(), "DSP did not answer %s within %.1f s.", cost_service_.c_str(), service_timeout_);
        if (decision_.warm_up) {
            cancelCosts();
            return;
        }
        if (cost_stage_ == CostStage::PAIRS) {
            // The legs from the start are known: choose the best single stop.
            decision_.between.assign(decision_.listed.size() * decision_.listed.size(), RouteLeg{});
            decide();
            return;
        }
    } else if (seconds(current - cost_sent_) < kCostRetry) {
        return;
    }
    if (!cost_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for DSP path-costs service %s.", cost_service_.c_str());
        return;
    }
    sendCostRequest();
}

void FrontierViewpointSelection::sendCostRequest() {
    auto request = std::make_shared<PathCosts::Request>();
    request->start = pointMsg(decision_.start);
    if (cost_stage_ == CostStage::LEGS) {
        for (const Vector &position : decision_.positions) {
            request->stops.push_back(pointMsg(position));
        }
    } else {
        request->pairwise = true;
        for (const std::size_t i : decision_.listed) {
            request->stops.push_back(pointMsg(decision_.positions[i]));
        }
    }
    const uint64_t token = ++cost_request_token_;
    cost_inflight_ = true;
    cost_sent_ = Clock::now();
    const auto pending = cost_client_->async_send_request(request, [this, token](rclcpp::Client<PathCosts>::SharedFuture future) { costResponse(token, future); });
    cost_request_id_ = pending.request_id;
}

void FrontierViewpointSelection::costResponse(uint64_t token, rclcpp::Client<PathCosts>::SharedFuture future) {
    if (state_ == State::FINISHED || !cost_inflight_ || token != cost_request_token_) {
        return;  // superseded, cancelled or timed out
    }
    cost_inflight_ = false;
    PathCosts::Response::SharedPtr response;
    try {
        response = future.get();
    } catch (const std::exception &error) {
        RCLCPP_WARN(get_logger(), "DSP path-costs exception: %s", error.what());
    }
    const std::size_t stops = cost_stage_ == CostStage::LEGS ? decision_.ids.size() : decision_.listed.size();
    if (!response || !response->success || response->cost.size() != stops || response->distance.size() != stops) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "DSP path costs not available yet: %s", response ? response->message.c_str() : "no response");
        return;  // asked again by serviceCosts()
    }
    decision_.reused += response->reused;
    decision_.computed += response->computed;
    if (cost_stage_ == CostStage::LEGS) {
        legsKnown(*response);
        return;
    }
    const std::size_t n = decision_.listed.size();
    decision_.between.assign(n * n, RouteLeg{});
    if (response->pair_cost.size() == n * n && response->pair_distance.size() == n * n) {
        for (std::size_t i = 0; i < n * n; ++i) {
            decision_.between[i] = {response->pair_cost[i], response->pair_distance[i]};
        }
    }
    decide();
}

void FrontierViewpointSelection::legsKnown(const PathCosts::Response &response) {
    decision_.legs_received = Clock::now();
    decision_.legs.clear();
    for (std::size_t i = 0; i < decision_.ids.size(); ++i) {
        decision_.legs.push_back({response.cost[i], response.distance[i]});
    }
    decision_.listed = shortlist(decision_.positions, decision_.rewards, decision_.legs, weights_, static_cast<std::size_t>(shortlist_size_));
    if (decision_.listed.empty()) {
        if (decision_.warm_up) {
            cancelCosts();
        } else {
            failDecision("DSP has no route to any viewpoint");
        }
        return;
    }
    if (decision_.listed.size() == 1) {
        decision_.between.assign(1, RouteLeg{});
        decide();
        return;
    }
    cost_stage_ = CostStage::PAIRS;
    cost_sent_ = Clock::time_point{};
    serviceCosts();
}

// Every cost is known: searches the route and commits to its first stop.
void FrontierViewpointSelection::decide() {
    cost_stage_ = CostStage::NONE;
    if (decision_.warm_up) {
        RCLCPP_INFO(get_logger(), "Batch %u in advance: %zu viewpoints, %u DSP legs kept, %u searched, done %.2f m before the goal.", decision_.batch, decision_.ids.size(), decision_.reused, decision_.computed,
                    (robot_ - point(goal_pose_.pose.position)).norm());
        return;
    }
    if (state_ != State::SELECT_GOAL) {
        return;
    }
    const auto begin = std::chrono::steady_clock::now();
    std::vector<double> rewards;
    std::vector<RouteLeg> legs;
    for (const std::size_t i : decision_.listed) {
        rewards.push_back(decision_.rewards[i]);
        legs.push_back(decision_.legs[i]);
    }
    const Route route = bestRoute(rewards, legs, decision_.between, weights_);
    if (route.stops.empty()) {
        failDecision("no route");
        return;
    }
    logDecision(route, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count());
    startGoal(decision_.listed[route.stops.front()]);
}

void FrontierViewpointSelection::logDecision(const Route &route, double route_ms) const {
    std::ostringstream order;
    order << std::fixed << std::setprecision(2);
    const std::size_t n = decision_.listed.size();
    for (std::size_t k = 0; k < route.stops.size(); ++k) {
        const std::size_t i = decision_.listed[route.stops[k]];
        const RouteLeg &leg = k == 0 ? decision_.legs[i] : decision_.between[route.stops[k - 1] * n + route.stops[k]];
        const Vector &p = decision_.positions[i];
        order << (k ? " -> " : "") << "#" << decision_.ids[i] << " (" << p.x() << ", " << p.y() << ", " << p.z() << ") {DSP leg=" << leg.distance << "m, cost=" << leg.cost << "} {Reward: Information=" << decision_.information[i]
              << ", Gaussian=" << decision_.gaussian[i] << "}";
    }
    std::size_t reachable = 0;
    for (const RouteLeg &leg : decision_.legs) {
        reachable += leg.exists();
    }
    const auto current = Clock::now();
    RCLCPP_INFO(get_logger(), "Visit order selected (Gaussian mean [%.2f, %.2f, %.2f], utility %.2f): %s", decision_.gaussian_mean.x(), decision_.gaussian_mean.y(), decision_.gaussian_mean.z(), route.utility, order.str().c_str());
    RCLCPP_INFO(get_logger(), "Decision %u: %.3f s (map and frontiers %.3f, DSP legs %.3f, DSP pairs %.3f, route %.1f ms); %zu viewpoints, %zu with a route, %zu shortlisted; %u DSP legs kept, %u searched.", decision_.batch,
                seconds(current - decision_.requested), seconds(decision_.viewpoints_received - decision_.requested), seconds(decision_.legs_received - decision_.viewpoints_received), seconds(current - decision_.legs_received), route_ms, decision_.ids.size(),
                reachable, n, decision_.reused, decision_.computed);
}

// ---------------------------------------------------------------------------------------------
// Odometry and services
// ---------------------------------------------------------------------------------------------

void FrontierViewpointSelection::odomCb(nav_msgs::msg::Odometry::SharedPtr msg) {
    const Vector position = point(msg->pose.pose.position);
    if (!position.allFinite()) {
        return;
    }
    robot_ = position;
    robot_orientation_ = msg->pose.pose.orientation;
    const double norm_sq = robot_orientation_.x * robot_orientation_.x + robot_orientation_.y * robot_orientation_.y + robot_orientation_.z * robot_orientation_.z + robot_orientation_.w * robot_orientation_.w;
    if (!std::isfinite(norm_sq) || norm_sq < 1e-8) {
        robot_orientation_ = geometry_msgs::msg::Quaternion();
        robot_orientation_.w = 1.0;
    }
    odom_frame_ = msg->header.frame_id;
    have_odom_ = true;
}

void FrontierViewpointSelection::startCb(const std::shared_ptr<Trigger::Request> /*request*/, std::shared_ptr<Trigger::Response> response) {
    if (state_ == State::FINISHED) {
        response->success = false;
        response->message = "Selector is FINISHED; restart the node to explore again.";
        return;
    }
    if (state_ != State::WAITING) {
        response->success = true;
        response->message = "Exploration already running (state " + stateName() + ").";
        return;
    }
    batch_not_before_ = Clock::time_point{};
    state_ = State::COMPUTE;
    publishStatus();
    response->success = true;
    response->message = "Exploration started.";
    RCLCPP_INFO(get_logger(), "Start trigger received; exploration started.");
}

void FrontierViewpointSelection::finishCb(const std::shared_ptr<Trigger::Request> /*request*/, std::shared_ptr<Trigger::Response> response) {
    response->success = true;
    response->message = "Selector is FINISHED; no further exploration goals will be selected.";
    if (state_ == State::FINISHED) {
        return;
    }
    state_ = State::FINISHED;
    goal_id_.reset();
    open_batch_.reset();
    prefetch_batch_.reset();
    cancelCosts();
    sendHoldPose();
    publishStatus();
    RCLCPP_INFO(get_logger(), "Selector entered terminal FINISHED state.");
}

void FrontierViewpointSelection::planningFailureCb(const std::shared_ptr<Trigger::Request> /*request*/, std::shared_ptr<Trigger::Response> response) {
    // DSP pushes failures by calling this service. std_srvs/Trigger has an empty request,
    // so the originating DSP error text and goal ID cannot be carried by this protocol.
    if (state_ == State::FINISHED) {
        response->success = false;
        response->message = "Selector is FINISHED; planning failure ignored.";
        return;
    }
    if (state_ == State::REPLAN) {
        response->success = true;
        response->message = "Replanning is already pending.";
        return;
    }
    if (state_ != State::NAVIGATING || !goal_id_) {
        response->success = false;
        response->message = "No active navigation goal to replan.";
        return;
    }
    if (withinPosition()) {
        // At the goal and settling or turning to its yaw; no route is needed.
        response->success = true;
        response->message = "Already at the goal position; no replanning required.";
        return;
    }

    const uint32_t failed_id = *goal_id_;
    putOnCooldown(failed_id);
    replan_reason_ = "DSP reported failure to plan a route to the committed viewpoint";
    state_ = State::REPLAN;
    response->success = true;
    response->message = "Planning failure acknowledged; selector entering REPLAN.";
    RCLCPP_WARN(get_logger(), "DSP planning failure received for frontier %u; replanning initiated.", failed_id);
}

// ---------------------------------------------------------------------------------------------
// Goal commands to DSP
// ---------------------------------------------------------------------------------------------

void FrontierViewpointSelection::sendHoldPose() {
    if (!have_odom_ || odom_frame_.empty()) {
        // Still withdraw an unacknowledged goal: the selector no longer wants it flown.
        cancelCommand();
        RCLCPP_WARN(get_logger(), "Cannot send hold command without valid odometry.");
        return;
    }
    geometry_msgs::msg::PoseStamped hold;
    hold.header.frame_id = odom_frame_;
    hold.header.stamp = now();
    hold.pose.position = pointMsg(robot_);
    hold.pose.orientation = robot_orientation_;
    sendCommand(hold);
}

void FrontierViewpointSelection::sendCommand(const geometry_msgs::msg::PoseStamped &pose) {
    // The newest command replaces any older one that has not been acknowledged yet.
    cancelCommand();
    pending_command_ = pose;
    command_attempts_ = 0;
    command_last_sent_ = Clock::time_point{};
    serviceCommand();
}

void FrontierViewpointSelection::cancelCommand() {
    if (command_inflight_) {
        command_client_->remove_pending_request(command_request_id_);
        command_inflight_ = false;
    }
    ++command_request_token_;
    pending_command_.reset();
}

void FrontierViewpointSelection::serviceCommand() {
    if (!pending_command_) {
        return;
    }
    const auto current = Clock::now();
    const double since_sent = seconds(current - command_last_sent_);
    if (command_inflight_) {
        if (since_sent < command_timeout_) {
            return;
        }
        // No answer: drop this request and re-send the same pose.
        command_client_->remove_pending_request(command_request_id_);
        ++command_request_token_;
        command_inflight_ = false;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "DSP set_goal service %s did not answer within %.2f s; re-sending.", command_service_.c_str(), command_timeout_);
    } else if (since_sent < command_retry_) {
        return;
    }
    if (!command_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for DSP set_goal service %s.", command_service_.c_str());
        return;
    }
    auto request = std::make_shared<SetGoal::Request>();
    request->goal = *pending_command_;
    const uint64_t token = ++command_request_token_;
    command_inflight_ = true;
    command_last_sent_ = current;
    ++command_attempts_;
    const auto pending = command_client_->async_send_request(request, [this, token](rclcpp::Client<SetGoal>::SharedFuture future) { commandResponse(token, future); });
    command_request_id_ = pending.request_id;
}

void FrontierViewpointSelection::commandResponse(uint64_t token, rclcpp::Client<SetGoal>::SharedFuture future) {
    if (!command_inflight_ || token != command_request_token_) {
        return;  // Superseded, cancelled or timed out.
    }
    command_inflight_ = false;
    bool success = false;
    std::string message;
    try {
        const auto response = future.get();
        success = response && response->success;
        if (response) {
            message = response->message;
        }
    } catch (const std::exception &error) {
        RCLCPP_WARN(get_logger(), "DSP set_goal service exception: %s", error.what());
    }
    const auto &p = pending_command_->pose.position;
    if (success) {
        // success=true only means DSP accepted the goal; DSP reports later planning failures
        // separately through the planning failure service.
        RCLCPP_INFO(get_logger(), "Goal (%.2f, %.2f, %.2f) accepted by DSP after %u attempt(s): %s", p.x, p.y, p.z, command_attempts_, message.c_str());
        pending_command_.reset();
        return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Goal (%.2f, %.2f, %.2f) not accepted by DSP yet (attempt %u): %s; re-sending every %.2f s.", p.x, p.y, p.z, command_attempts_, message.c_str(), command_retry_);
}

// ---------------------------------------------------------------------------------------------
// Goals and state machine
// ---------------------------------------------------------------------------------------------

bool FrontierViewpointSelection::withinPosition() const {
    return goal_id_ && have_odom_ && (robot_ - point(goal_pose_.pose.position)).norm() <= arrival_tolerance_;
}

double FrontierViewpointSelection::yawError() const {
    const auto yaw = [](const geometry_msgs::msg::Quaternion &q) {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y), q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z);
    };
    const double difference = yaw(robot_orientation_) - yaw(goal_pose_.pose.orientation);
    return std::abs(std::atan2(std::sin(difference), std::cos(difference)));
}

bool FrontierViewpointSelection::arrived() const {
    return withinPosition() && yawError() <= arrival_yaw_tolerance_;
}

void FrontierViewpointSelection::putOnCooldown(uint32_t id) {
    cooldown_until_[id] = Clock::now() + toDuration(visited_cooldown_);
}

void FrontierViewpointSelection::startGoal(std::size_t index) {
    goal_id_ = decision_.ids[index];
    goal_pose_ = decision_.poses[index];
    goal_pose_.header.stamp = now();
    const Vector goal = point(goal_pose_.pose.position);
    last_goal_ = goal;
    last_progress_time_ = Clock::now();
    closest_goal_distance_ = (robot_ - goal).norm();
    smallest_yaw_error_ = std::numeric_limits<double>::infinity();
    arrived_since_ = Clock::time_point{};
    // Not before most of the leg is flown, or the batch would see nothing new.
    prefetch_at_ = std::min(prefetch_distance_, 0.6 * closest_goal_distance_);
    prefetch_requested_ = false;
    state_ = State::NAVIGATING;
    RCLCPP_INFO(get_logger(), "Committed frontier %u at (%.2f, %.2f, %.2f).", *goal_id_, goal.x(), goal.y(), goal.z());
    sendCommand(goal_pose_);
}

void FrontierViewpointSelection::abandonGoal(const char *reason) {
    if (goal_id_) {
        RCLCPP_WARN(get_logger(), "Replanning from frontier %u: %s", *goal_id_, reason);
    }
    // Replaces the old cancel topic: command the robot's current odometry pose.
    sendHoldPose();
    goal_id_.reset();
    prefetch_batch_.reset();
    cancelCosts();
}

std::string FrontierViewpointSelection::stateName() const {
    switch (state_) {
        case State::WAITING: return "WAITING";
        case State::COMPUTE: return "COMPUTE";
        case State::SELECT_GOAL: return "SELECT_GOAL";
        case State::NAVIGATING: return "NAVIGATING";
        case State::REPLAN: return "REPLAN";
        case State::GOAL_REACHED: return "GOAL_REACHED";
        case State::FINISHED: return "FINISHED";
    }
    return "UNKNOWN";
}

void FrontierViewpointSelection::processStateMachine() {
    const auto current = Clock::now();
    if (state_ == State::FINISHED || state_ == State::WAITING) {
        return;
    }
    if (state_ == State::COMPUTE) {
        if (!open_batch_) {
            if (current >= batch_not_before_) {
                requestBatch("new goal needed", false, costOrigin(), current);
            }
        } else if (seconds(current - open_started_) > batch_timeout_) {
            RCLCPP_WARN(get_logger(), "Batch %u not answered within %.0f s; requesting again.", *open_batch_, batch_timeout_);
            requestBatch("previous batch timed out", false, costOrigin(), current);
        }
        return;
    }
    if (state_ == State::SELECT_GOAL) {
        if (seconds(current - select_started_) > selection_timeout_) {
            failDecision("no DSP path costs in time");
        }
        return;
    }
    if (state_ == State::NAVIGATING) {
        // Stays here until the goal pose is reached. Only a DSP planning failure (service
        // callback) or no progress ends it early; disappearing frontiers do not.
        const Vector goal = point(goal_pose_.pose.position);
        const double distance = (robot_ - goal).norm();
        if (!prefetch_requested_ && prefetch_distance_ > 0.0 && distance <= prefetch_at_) {
            prefetch_requested_ = true;
            requestBatch("approaching the goal", true, goal, current);
        }
        if (arrived()) {
            if (arrived_since_ == Clock::time_point{}) {
                arrived_since_ = current;
            }
            if (seconds(current - arrived_since_) >= arrival_hold_) {
                RCLCPP_INFO(get_logger(), "Reached frontier %u: %.2f m, %.1f deg off.", *goal_id_, distance, yawError() * 180.0 / kPi);
                putOnCooldown(*goal_id_);
                goal_id_.reset();
                prefetch_batch_.reset();
                state_ = State::GOAL_REACHED;
                // Decide on a map that shows what the camera sees here. The settling time runs from
                // the moment of arrival, so it passes while the arrival is being confirmed.
                requestBatch("goal reached", false, goal, arrived_since_ + toDuration(observation_settle_));
            }
            return;
        }
        arrived_since_ = Clock::time_point{};
        if (distance < closest_goal_distance_ - progress_increment_) {
            closest_goal_distance_ = distance;
            last_progress_time_ = current;
        }
        // Turning only counts as progress at the goal position.
        if (withinPosition() && yawError() < smallest_yaw_error_ - yaw_progress_) {
            smallest_yaw_error_ = yawError();
            last_progress_time_ = current;
        }
        if (seconds(current - last_progress_time_) > no_progress_timeout_) {
            putOnCooldown(*goal_id_);
            replan_reason_ = "no progress in distance or yaw";
            state_ = State::REPLAN;
        }
        return;
    }
    if (state_ == State::REPLAN) {
        abandonGoal(replan_reason_.c_str());
        batch_not_before_ = Clock::time_point{};
        state_ = State::COMPUTE;
        return;
    }
    if (state_ == State::GOAL_REACHED) {
        state_ = State::COMPUTE;  // the batch was requested on arrival
    }
}

// Every change at once, otherwise every 200 ms.
void FrontierViewpointSelection::publishStatus() {
    const auto current = std::chrono::steady_clock::now();
    const std::string name = stateName();
    if (name == published_state_ && current - state_published_ < std::chrono::milliseconds(200)) {
        return;
    }
    published_state_ = name;
    state_published_ = current;
    std_msgs::msg::String state_msg;
    state_msg.data = name;
    state_pub_->publish(state_msg);
}

void FrontierViewpointSelection::tick() {
    // Before every early return: an unacknowledged command (including the FINISHED hold) keeps being re-sent.
    serviceCommand();
    if (state_ != State::FINISHED && have_odom_) {
        serviceCosts();
        processStateMachine();
    }
    publishStatus();
}

}  // namespace frontier_viewpoint_selection

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<frontier_viewpoint_selection::FrontierViewpointSelection>());
    rclcpp::shutdown();
    return 0;
}
