#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <future>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/joy_feedback.hpp"
#include "rclcpp/time_source.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"

#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

using namespace std;

enum class GoalStatus
{
    HOME,
    X,
    Y,
    NONE
};

class AutoJoyTeleop : public rclcpp::Node
{
public:
    AutoJoyTeleop() : Node("auto_joy_teleop")
    {
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>("joy", 10, std::bind(&AutoJoyTeleop::joy_callback, this, placeholders::_1));
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
        rumble_pub_ = this->create_publisher<sensor_msgs::msg::JoyFeedback>("/joy/set_feedback", 10);
        pid_pub_ = this->create_publisher<std_msgs::msg::Int32>("pid/control", 10);
        nav_status_pub_  = this->create_publisher<std_msgs::msg::Int32>("robot/nav_status", 10);
        goal_status_pub_ = this->create_publisher<std_msgs::msg::String>("goal_status", 10);
        hill_hold_pub_ = this->create_publisher<std_msgs::msg::Bool>("hill_hold_control", 10);
        cancel_goal_client_ = this->create_client<action_msgs::srv::CancelGoal>("/navigate_to_pose/_action/cancel_goal");
        clear_costmap_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>("/local_costmap/clear_entirely_local_costmap");
        rumble_timer_ = this->create_wall_timer(100ms, std::bind(&AutoJoyTeleop::rumble_callback, this)); // Lower period than 100ms won't lead to any significant effect

        // Subscribe to Nav2 navigate_to_pose action status to drive robot/nav_status
        nav_status_sub_ = this->create_subscription<action_msgs::msg::GoalStatusArray>(
            "/navigate_to_pose/_action/status", 10,
            std::bind(&AutoJoyTeleop::nav_status_callback, this, placeholders::_1));

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        a_scale_ = 0.5;
        l_scale_ = 0.5;

        increment_ = 0.01;

        goal_status_ = GoalStatus::NONE;

        rumble_clear_costmap_ = 0;
        rumble_cancel_goal_ = 0;

        log_interval_ = 2000;

        home_.header.frame_id = "map";
        home_.header.stamp = this->now();
        home_.pose.position.x = 0.0;
        home_.pose.position.y = 0.0;
        home_.pose.position.z = 0.0;
        home_.pose.orientation.x = 0.0;
        home_.pose.orientation.y = 0.0;
        home_.pose.orientation.z = 0.0;
        home_.pose.orientation.w = 1.0;

        x_goal_set_ = false;
        y_goal_set_ = false;

        trigger_ = false;

        rumble_.type = sensor_msgs::msg::JoyFeedback::TYPE_RUMBLE;
        rumble_.id = 0;
        start_time_1 = std::clock();
        start_time_2 = std::clock();

        hill_hold_control_ = false;
        hill_hold_button_pressed_ = false;

        RCLCPP_INFO(this->get_logger(), "[NODE INITIATED]");
    }

private:
    void joy_callback(const sensor_msgs::msg::Joy &joy_msg)
    {
        int x_axis = 1;
        int y_axis = 3;
        int z_axis = 0;
        int l_inc = 7;
        int a_inc = 6;

        l_scale_ = l_scale_ >= 0.0 ? l_scale_ + joy_msg.axes[l_inc] * increment_ : 0.0;
        a_scale_ = a_scale_ >= 0.0 ? a_scale_ - joy_msg.axes[a_inc] * increment_ : 0.0;

        x_vel_ = joy_msg.axes[2] < 0.0 ? l_scale_ * joy_msg.axes[x_axis] : 0.0;
        y_vel_ = joy_msg.axes[2] < 0.0 ? l_scale_ * joy_msg.axes[y_axis] : 0.0;
        z_vel_ = joy_msg.axes[2] < 0.0 ? a_scale_ * joy_msg.axes[z_axis] : 0.0;

        if (joy_msg.axes[2] < 1.0)
        {
            auto robot_vel = geometry_msgs::msg::Twist();
            robot_vel.linear.x = x_vel_;
            robot_vel.linear.y = y_vel_;
            robot_vel.linear.z = 0.0;
            robot_vel.angular.x = 0.0;
            robot_vel.angular.y = 0.0;
            robot_vel.angular.z = z_vel_;

            trigger_ = true;
            
            now_time_1 = std::clock();
            double elapsed_time = double(now_time_1 - start_time_1) / double(CLOCKS_PER_SEC);
            if ( elapsed_time > THROTTLE_RATE ){
                cmd_vel_pub_->publish(robot_vel);
                start_time_1 = std::clock();
            }
        }
        else
        {
            if (trigger_)
            {
                auto robot_vel = geometry_msgs::msg::Twist();
                robot_vel.linear.x = 0.0;
                robot_vel.linear.y = 0.0;
                robot_vel.linear.z = 0.0;
                robot_vel.angular.x = 0.0;
                robot_vel.angular.y = 0.0;
                robot_vel.angular.z = 0.0;

                trigger_ = false;
                
                now_time_2 = std::clock();
                double elapsed_time = double(now_time_2 - start_time_2) / double(CLOCKS_PER_SEC);
                if ( elapsed_time > THROTTLE_RATE ){
                    cmd_vel_pub_->publish(robot_vel);
                    start_time_2 = std::clock();
                }
            }
        }

        if (joy_msg.buttons[0] && goal_status_ != GoalStatus::HOME)
        {
            goal_pub_->publish(home_);
            goal_status_ = GoalStatus::HOME;
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Setting Robot Goal: HOME");
        }
        else if (joy_msg.buttons[1])
        {
            auto request = std::make_shared<action_msgs::srv::CancelGoal::Request>();

            if (!cancel_goal_client_->service_is_ready())
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Cancel Goal Service not available");
            }
            else
            {
                cancelled_goal_ = true;
                auto result = cancel_goal_client_->async_send_request(request);
                goal_status_ = GoalStatus::NONE;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Cancelling Current Goal");
            }
        }
        else if (joy_msg.buttons[2] && goal_status_ != GoalStatus::X)
        {
            if (x_goal_set_)
            {
                goal_pub_->publish(x_goal_);
                goal_status_ = GoalStatus::X;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Setting Robot Goal: X");
            }
            else
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Store X goal before send goal");
            }
        }
        else if (joy_msg.buttons[3] && goal_status_ != GoalStatus::Y)
        {
            if (y_goal_set_)
            {
                goal_pub_->publish(y_goal_);
                goal_status_ = GoalStatus::Y;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Setting Robot Goal: Y");
            }
            else
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Store Y goal before send goal");
            }
        }

        if (joy_msg.buttons[4])
        {
            geometry_msgs::msg::TransformStamped t;
            try
            {
                t = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);

                x_goal_.header.frame_id = "map";
                x_goal_.header.stamp = this->now();
                x_goal_.pose.position.x = t.transform.translation.x;
                x_goal_.pose.position.y = t.transform.translation.y;
                x_goal_.pose.position.z = 0.0;
                x_goal_.pose.orientation.x = 0.0;
                x_goal_.pose.orientation.y = 0.0;
                x_goal_.pose.orientation.z = t.transform.rotation.z;
                x_goal_.pose.orientation.w = t.transform.rotation.w;

                x_goal_set_ = true;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Storing X goal");
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Could not transform: %s", ex.what());
            }
        }
        else if (joy_msg.buttons[5])
        {
            geometry_msgs::msg::TransformStamped t;
            try
            {
                t = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);

                y_goal_.header.frame_id = "map";
                y_goal_.header.stamp = this->now();
                y_goal_.pose.position.x = t.transform.translation.x;
                y_goal_.pose.position.y = t.transform.translation.y;
                y_goal_.pose.position.z = 0.0;
                y_goal_.pose.orientation.x = 0.0;
                y_goal_.pose.orientation.y = 0.0;
                y_goal_.pose.orientation.z = t.transform.rotation.z;
                y_goal_.pose.orientation.w = t.transform.rotation.w;

                y_goal_set_ = true;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Storing Y goal");
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Could not transform: %s", ex.what());
            }
        }
        if (joy_msg.buttons[8])
        {
            auto request = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
            if (!clear_costmap_client_->service_is_ready())
            {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Clear Costmap Service not available");
            }
            else
            {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Clearing Costmap");
                auto result = clear_costmap_client_->async_send_request(request);
                rumble_clear_costmap_ = 5; // For 0.5 seconds rumble
            }
        }
        if (joy_msg.buttons[9])
        {
            if (!hill_hold_button_pressed_)
            {
                hill_hold_control_ = !hill_hold_control_;
                auto hill_hold_msg = std_msgs::msg::Bool();
                hill_hold_msg.data = hill_hold_control_;
                hill_hold_pub_->publish(hill_hold_msg);
                hill_hold_button_pressed_ = true;
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), log_interval_, "Hill Hold Control: %s", hill_hold_control_ ? "ON" : "OFF");
            }
        }
        else
        {
            hill_hold_button_pressed_ = false;
        }
    }

    /**
     * Translates Nav2 action GoalStatus codes into a simple integer published
     * on /robot/nav_status:
     *   0 = IDLE        (no active goal)
     *   1 = NAVIGATING  (ACCEPTED or EXECUTING)
     *   2 = SUCCEEDED
     *   3 = CANCELED
     *   4 = ABORTED / FAILED
     *
     * Nav2 status codes (from action_msgs/GoalStatus):
     *   STATUS_UNKNOWN   = 0
     *   STATUS_ACCEPTED  = 1
     *   STATUS_EXECUTING = 2
     *   STATUS_CANCELING = 3
     *   STATUS_SUCCEEDED = 4
     *   STATUS_CANCELED  = 5
     *   STATUS_ABORTED   = 6
     */
    void nav_status_callback(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
    {
        // Default: idle
        int nav_status = 0;

        // Walk all goals; most recent (last) one wins
        for (const auto & goal_info : msg->status_list)
        {
            switch (goal_info.status)
            {
                case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:
                case action_msgs::msg::GoalStatus::STATUS_EXECUTING:
                case action_msgs::msg::GoalStatus::STATUS_CANCELING:
                    nav_status = 1;  // actively navigating
                    break;
                case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED:
                    nav_status = 2;
                    break;
                case action_msgs::msg::GoalStatus::STATUS_CANCELED:
                    nav_status = 3;
                    break;
                case action_msgs::msg::GoalStatus::STATUS_ABORTED:
                    nav_status = 4;
                    break;
                default:
                    nav_status = 0;
                    break;
            }
        }

        auto status_msg = std_msgs::msg::Int32();
        status_msg.data = nav_status;
        nav_status_pub_->publish(status_msg);

        // Labels shared by both publishers
        static const char* labels[] = {"IDLE", "NAVIGATING", "SUCCEEDED", "CANCELED", "ABORTED"};
        const char* label = (nav_status >= 0 && nav_status <= 4) ? labels[nav_status] : "UNKNOWN";

        // Edge-trigger: only publish /goal_status and log on actual state change
        static int last_status = -1;
        if (nav_status != last_status)
        {
            RCLCPP_INFO(this->get_logger(), "Nav status: %s (%d)", label, nav_status);

            // Publish human-readable status string on /goal_status
            auto gs_msg = std_msgs::msg::String();
            gs_msg.data = label;
            goal_status_pub_->publish(gs_msg);

            last_status = nav_status;
        }
    }

    void rumble_callback()
    {
        if (rumble_clear_costmap_ > 0)
        {
            rumble_clear_costmap_--;
            rumble_.intensity = 1.0;
        }
        else if (rumble_cancel_goal_ > 0)
        {
            rumble_cancel_goal_--;
            rumble_.intensity = 1.0;
        }
        else
        {
            rumble_.intensity = 0.0;
        }

        if (rumble_.intensity != 0.0)
        {
            rumble_pub_->publish(rumble_);
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_status_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JoyFeedback>::SharedPtr rumble_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pid_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr nav_status_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr goal_status_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hill_hold_pub_;

    rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_goal_client_;
    rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_costmap_client_;

    rclcpp::TimerBase::SharedPtr rumble_timer_;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

    geometry_msgs::msg::PoseStamped home_;
    geometry_msgs::msg::PoseStamped x_goal_;
    geometry_msgs::msg::PoseStamped y_goal_;

    sensor_msgs::msg::JoyFeedback rumble_;

    double x_vel_;
    double y_vel_;
    double z_vel_;
    double a_scale_;
    double l_scale_;
    double increment_;

    bool x_goal_set_;
    bool y_goal_set_;
    bool trigger_;
    bool cancelled_goal_;
    bool hill_hold_control_;
    bool hill_hold_button_pressed_;

    GoalStatus goal_status_;

    int log_interval_;
    int rumble_clear_costmap_;
    int rumble_cancel_goal_;

    std::clock_t start_time_1;
    std::clock_t start_time_2;
    std::clock_t now_time_1;
    std::clock_t now_time_2;

    const double THROTTLE_RATE = 0.2;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<AutoJoyTeleop>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
