/*
MIT License

Copyright (c) 2025 FSC Lab

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <fsc_autopilot_ros2_msgs/msg/mocap.hpp>

#include <vector>
#include <string>

struct State
{
    // Poses in inertial frame, velocities in inertial frame, angular rates in body frame (inertial: ENU, body: FLU)
    geometry_msgs::msg::PoseStamped pose_inertial;
    geometry_msgs::msg::TwistStamped twist_inertial;
    geometry_msgs::msg::TwistStamped twist_body;
};

class IsaacsimMocapEmulator : public rclcpp::Node
{
public:
    explicit IsaacsimMocapEmulator(const rclcpp::NodeOptions & options)
        : Node("isaacsim_mocap_emulator", options)
    {
        // Parameters
        this->declare_parameter<std::vector<std::string>>("body_list", {"uav_0"});
        this->get_parameter("body_list", bodies_);
        
        this->declare_parameter<double>("frequency", 60.0);
        double freq;
        this->get_parameter("frequency", freq);

        size_t N = bodies_.size();
        states_.resize(N);
        
        // Create subscriptions for pose and twist and publishers for emulating mocap
        auto qos_isaac = rclcpp::SensorDataQoS(); // quality of service in the IsaacSim subscribers
        static constexpr uint32_t qos_mocap = 10u; // quality of service in the Mocap publisher
        for (size_t i = 0; i < N; ++i) {
            const auto & u = bodies_[i];
            
            // Pose from IsaacSim in ENU frame
            auto pose_inertial_topic = "/" + u + "/state/pose";
            pose_inertial_subs_.push_back(this->create_subscription<geometry_msgs::msg::PoseStamped>(
                pose_inertial_topic, qos_isaac,
                [this, i](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                    states_[i].pose_inertial = *msg;
                }));

            // Twist from IsaacSim in ENU frame
            auto twist_inertial_topic = "/" + u + "/state/twist_inertial";
            twist_inertial_subs_.push_back(this->create_subscription<geometry_msgs::msg::TwistStamped>(
                twist_inertial_topic, qos_isaac,
                [this, i](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    states_[i].twist_inertial = *msg;
                }));
               
                // Twist from IsaacSim in FLU frame
            auto twist_body_topic = "/" + u + "/state/twist";
            twist_body_subs_.push_back(this->create_subscription<geometry_msgs::msg::TwistStamped>(
                twist_body_topic, qos_isaac,
                [this, i](geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                    states_[i].twist_body = *msg;
                }));
               
            // Mocap publisher
            auto topic = "/" + u + "/mocap";
            mocap_pubs_.push_back(this->create_publisher<fsc_autopilot_ros2_msgs::msg::Mocap>(topic, qos_mocap));

            RCLCPP_INFO(this->get_logger(), "Emulating Mocap topics for: %s", u.c_str());
        }

        // Timer to publish at fixed rate. use_sim_time:=true (the simulator's SIM_TIME=1): on the node's ROS
        // clock, i.e. /clock -- freq Hz of SIMULATED time, so the mocap keeps its rate relative to the plant at
        // any real-time factor instead of re-sending held samples. Otherwise the wall timer, as before.
        const bool sim_time = this->get_parameter("use_sim_time").as_bool();
        if (sim_time) {
            timer_ = rclcpp::create_timer(
                this, this->get_clock(), rclcpp::Duration::from_seconds(1.0 / freq),
                std::bind(&IsaacsimMocapEmulator::publishMocap, this));
        } else {
            timer_ = this->create_wall_timer(
                std::chrono::duration<double>(1.0 / freq),
                std::bind(&IsaacsimMocapEmulator::publishMocap, this));
        }

        RCLCPP_INFO(this->get_logger(), "Emulating Mocap at %.1f Hz (%s clock)", freq, sim_time ? "simulated" : "wall");
    }

private:
    std::vector<std::string> bodies_;
    std::vector<State> states_;
    std::vector<rclcpp::Publisher<fsc_autopilot_ros2_msgs::msg::Mocap>::SharedPtr> mocap_pubs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_inertial_subs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> twist_inertial_subs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> twist_body_subs_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Stall watchdog (2026-11-02, log only): ~330 ms gaps in /mocap were found in every clock mode. Each callback
    // compares the time since the previous one on the wall (steady) clock and on the node clock (/clock under
    // use_sim_time): both large = this process stalled; only the node clock large = the timer missed while running.
    rclcpp::Clock steady_{RCL_STEADY_TIME};
    rclcpp::Time last_steady_{0, 0, RCL_STEADY_TIME};
    rclcpp::Time last_node_{0, 0, RCL_ROS_TIME};
    bool have_last_{false};

    void publishMocap()
    {
        const rclcpp::Time now_steady = steady_.now();
        const rclcpp::Time now_node = this->get_clock()->now();
        if (have_last_) {
            const double ds = (now_steady - last_steady_).seconds();
            const double dn = (now_node - last_node_).seconds();
            if (ds > 0.05 || dn > 0.05) {
                RCLCPP_WARN(this->get_logger(), "MOCAP STALL: %.0f ms wall, %.0f ms node clock since the last tick",
                            1e3 * ds, 1e3 * dn);
            }
        }
        last_steady_ = now_steady; last_node_ = now_node; have_last_ = true;
        for (size_t i = 0; i < bodies_.size(); ++i) {
            fsc_autopilot_ros2_msgs::msg::Mocap mocap_msg;
            mocap_msg.header.stamp = states_[i].pose_inertial.header.stamp;
            mocap_msg.header.frame_id = "map";
            mocap_msg.pose = states_[i].pose_inertial.pose;
            mocap_msg.twist.linear = states_[i].twist_inertial.twist.linear;
            mocap_msg.twist.angular = states_[i].twist_body.twist.angular; // angular rates are in body frame
            mocap_pubs_[i]->publish(mocap_msg);
        }
    };

};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<IsaacsimMocapEmulator>(rclcpp::NodeOptions());
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
