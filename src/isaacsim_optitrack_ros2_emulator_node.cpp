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
#include <random>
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
        // MEASUREMENT NOISE (2026-09-26, sim-to-real mirror): zero-mean Gaussian
        // added to the published position and linear velocity at every publish,
        // independent per sample. 0 = the exact PhysX state (the default, every
        // earlier campaign). The real OptiTrack feed carried ~2.4 cm/s of
        // velocity noise in hover (fsc_PegasusSimulator
        // docs/docs_aerial_manipulator/sim2real_tuning_20260926).
        this->declare_parameter<double>("position_noise_std", 0.0);
        this->declare_parameter<double>("velocity_noise_std", 0.0);
        this->declare_parameter<int>("noise_seed", 0);
        this->get_parameter("position_noise_std", pos_noise_);
        this->get_parameter("velocity_noise_std", vel_noise_);
        int seed = 0;
        this->get_parameter("noise_seed", seed);
        rng_.seed(static_cast<unsigned>(seed));
        if (pos_noise_ > 0.0 || vel_noise_ > 0.0) {
            RCLCPP_WARN(this->get_logger(), "Mocap NOISE active: position %.4f m, velocity %.4f m/s (1 sigma, per sample, seed %d)",
                        pos_noise_, vel_noise_, seed);
        }

        size_t N = bodies_.size();
        states_.resize(N);
        seen_.assign(N, false);
        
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
                    seen_[i] = true;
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

        // Timer to publish at fixed rate
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / freq),
            std::bind(&IsaacsimMocapEmulator::publishMocap, this));
        
        RCLCPP_INFO(this->get_logger(), "Emulating Mocap at %.1f Hz", freq);
    }

private:
    std::vector<std::string> bodies_;
    std::vector<State> states_;
    // A body that has never reported a pose is NOT emulated: publishing the
    // zero-initialised state would put a phantom rigid body at the origin
    // (e.g. obj_0 listed for a run whose simulator spawned no marker).
    std::vector<bool> seen_;
    std::vector<rclcpp::Publisher<fsc_autopilot_ros2_msgs::msg::Mocap>::SharedPtr> mocap_pubs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_inertial_subs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> twist_inertial_subs_;
    std::vector<rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr> twist_body_subs_;
    rclcpp::TimerBase::SharedPtr timer_;
    double pos_noise_{0.0};
    double vel_noise_{0.0};
    std::mt19937 rng_{0};
    std::normal_distribution<double> gauss_{0.0, 1.0};

    void publishMocap()
    {
        for (size_t i = 0; i < bodies_.size(); ++i) {
            if (!seen_[i]) {continue;}
            fsc_autopilot_ros2_msgs::msg::Mocap mocap_msg;
            mocap_msg.header.stamp = states_[i].pose_inertial.header.stamp;
            mocap_msg.header.frame_id = "map";
            mocap_msg.pose = states_[i].pose_inertial.pose;
            mocap_msg.twist.linear = states_[i].twist_inertial.twist.linear;
            if (pos_noise_ > 0.0) {
                mocap_msg.pose.position.x += pos_noise_ * gauss_(rng_);
                mocap_msg.pose.position.y += pos_noise_ * gauss_(rng_);
                mocap_msg.pose.position.z += pos_noise_ * gauss_(rng_);
            }
            if (vel_noise_ > 0.0) {
                mocap_msg.twist.linear.x += vel_noise_ * gauss_(rng_);
                mocap_msg.twist.linear.y += vel_noise_ * gauss_(rng_);
                mocap_msg.twist.linear.z += vel_noise_ * gauss_(rng_);
            }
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
