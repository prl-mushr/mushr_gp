#include <memory>
#include <string>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using geometry_msgs::msg::PoseStamped;
using nav_msgs::msg::Path;
using ComputePathToPose = nav2_msgs::action::ComputePathToPose;

class PlannerNode : public rclcpp::Node
{
  public:
    PlannerNode()
    : rclcpp::Node("global_planner")
    {
        const auto start_topic =
            this->declare_parameter<std::string>("start_topic", "start");
        const auto goal_topic =
            this->declare_parameter<std::string>("goal_topic", "goal");
        const auto path_topic =
            this->declare_parameter<std::string>("path_topic", "path");
        planner_id_ = this->declare_parameter<std::string>("planner_id", "GridBased");
        action_name_ =
            this->declare_parameter<std::string>("action_name", "compute_path_to_pose");
        action_server_timeout_sec_ =
            this->declare_parameter<double>("action_server_timeout", 2.0);

        path_pub_ = this->create_publisher<Path>(path_topic, rclcpp::QoS(1));
        start_sub_ = this->create_subscription<PoseStamped>(
            start_topic, rclcpp::QoS(10),
            std::bind(&PlannerNode::start_cb, this, std::placeholders::_1));
        goal_sub_ = this->create_subscription<PoseStamped>(
            goal_topic, rclcpp::QoS(10),
            std::bind(&PlannerNode::goal_cb, this, std::placeholders::_1));

        planner_client_ = rclcpp_action::create_client<ComputePathToPose>(this, action_name_);

        RCLCPP_INFO(
            this->get_logger(),
            "Planner bridge ready. Waiting for start/goal and Nav2 action '%s'",
            action_name_.c_str());
    }

  private:
    using GoalHandleComputePathToPose =
        rclcpp_action::ClientGoalHandle<ComputePathToPose>;

    void start_cb(const PoseStamped::SharedPtr msg)
    {
        car_pose_ = std::make_unique<PoseStamped>(*msg);
    }

    void goal_cb(const PoseStamped::SharedPtr msg)
    {
        goal_pose_ = std::make_unique<PoseStamped>(*msg);
        if (car_pose_ == nullptr)
        {
            RCLCPP_INFO(this->get_logger(), "Received goal, but no start pose yet");
            return;
        }
        send_plan_request();
    }

    void send_plan_request()
    {
        if (!planner_client_->wait_for_action_server(
                std::chrono::duration<double>(action_server_timeout_sec_)))
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Planner action server '%s' not available",
                action_name_.c_str());
            return;
        }

        ComputePathToPose::Goal goal;
        goal.goal = *goal_pose_;
        goal.start = *car_pose_;
        goal.use_start = true;
        goal.planner_id = planner_id_;

        rclcpp_action::Client<ComputePathToPose>::SendGoalOptions options;
        options.result_callback =
            std::bind(&PlannerNode::result_cb, this, std::placeholders::_1);

        planner_client_->async_send_goal(goal, options);
    }

    void result_cb(const GoalHandleComputePathToPose::WrappedResult & result)
    {
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Planning action failed with result code %d",
                static_cast<int>(result.code));
            return;
        }

        if (result.result->error_code != ComputePathToPose::Result::NONE)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Planner returned error %u: %s",
                result.result->error_code,
                result.result->error_msg.c_str());
            return;
        }

        auto path = result.result->path;
        if (path.header.stamp.sec == 0 && path.header.stamp.nanosec == 0)
        {
            path.header.stamp = this->now();
        }

        for (auto & pose : path.poses)
        {
            if (pose.header.frame_id.empty())
            {
                pose.header.frame_id = path.header.frame_id;
            }
            if (pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0)
            {
                pose.header.stamp = path.header.stamp;
            }
        }

        path_pub_->publish(path);
        RCLCPP_INFO(
            this->get_logger(),
            "Published path with %zu poses from SmacPlannerLattice",
            path.poses.size());
    }

    rclcpp::Publisher<Path>::SharedPtr path_pub_;
    rclcpp::Subscription<PoseStamped>::SharedPtr start_sub_;
    rclcpp::Subscription<PoseStamped>::SharedPtr goal_sub_;
    rclcpp_action::Client<ComputePathToPose>::SharedPtr planner_client_;

    std::unique_ptr<PoseStamped> car_pose_;
    std::unique_ptr<PoseStamped> goal_pose_;
    std::string planner_id_;
    std::string action_name_;
    double action_server_timeout_sec_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
