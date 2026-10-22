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

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <string>

struct State
{
    // Poses in inertial frame, velocities in inertial frame, angular rates in body frame (inertial: ENU, body: FLU)
    geometry_msgs::msg::PoseStamped pose_inertial;
    geometry_msgs::msg::TwistStamped twist_inertial;
    geometry_msgs::msg::TwistStamped twist_body;
};

// FAULT INJECTION (2026-10-21, tests of the raw-mocap safety guard). One fault
// at a time, on one body, started by a runtime set of `fault_type`:
//   stop   -- nothing is published for the body;
//   freeze -- the body's last published message is republished: pose
//             bit-identical, twist zero, fresh stamps (what the real OptiTrack
//             processor did when Motive lost a body), no noise;
//   jump   -- the normal sample, position + fault_offset_m, orientation
//             pre-multiplied (world frame) by fault_yaw_deg about +z.
enum class FaultType { kNone, kStop, kFreeze, kJump };

static bool parseFaultType(const std::string & s, FaultType & t)
{
    if (s == "none") {t = FaultType::kNone; return true;}
    if (s == "stop") {t = FaultType::kStop; return true;}
    if (s == "freeze") {t = FaultType::kFreeze; return true;}
    if (s == "jump") {t = FaultType::kJump; return true;}
    return false;
}

static const char * faultTypeName(FaultType t)
{
    switch (t) {
        case FaultType::kStop: return "stop";
        case FaultType::kFreeze: return "freeze";
        case FaultType::kJump: return "jump";
        default: return "none";
    }
}

struct Fault
{
    bool active{false};
    size_t body{0};
    FaultType type{FaultType::kNone};
    double duration_s{0.0};
    bool one_sample{false};  // duration 0: exactly the next publish of the body
    std::chrono::steady_clock::time_point start{};
    std::chrono::steady_clock::time_point end{};
    std::array<double, 3> offset_m{{0.0, 0.0, 0.0}};
    double yaw_deg{0.0};
    double qz_w{1.0};  // the jump's rotation about +z, as a quaternion (w, 0, 0, z)
    double qz_z{0.0};
    bool have_frozen{false};  // freeze: a message had been published for the body
    fsc_autopilot_ros2_msgs::msg::Mocap frozen;
    size_t samples{0};  // publish slots of the body the fault has acted on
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
        // BAND-LIMITED VELOCITY NOISE (2026-10-22, the box-pushing contact tune, fsc_PegasusSimulator
        // archive/box_pushing_contact_stability_tune_20261021): 0 = white per sample (above, the
        // default and every earlier campaign). > 0 = first-order low-passed at this corner [Hz]
        // with the SAME stationary std, as an exact-discretization AR(1) per body and axis
        // (n <- a n + sqrt(1 - a^2) sigma g, a = exp(-2 pi f / frequency)), so the std does not
        // depend on the rate. The hardware's raw-mocap velocity error sits mostly below ~5 Hz
        // (4.5 cm/s, the 10-21 bags), which white noise at the same std cannot reproduce.
        this->declare_parameter<double>("velocity_noise_bw_hz", 0.0);
        this->get_parameter("velocity_noise_bw_hz", vel_bw_hz_);
        vel_ar_a_ = (vel_bw_hz_ > 0.0 && freq > 0.0) ? std::exp(-2.0 * M_PI * vel_bw_hz_ / freq) : 0.0;
        if (pos_noise_ > 0.0 || vel_noise_ > 0.0) {
            RCLCPP_WARN(this->get_logger(), "Mocap NOISE active: position %.4f m, velocity %.4f m/s (1 sigma, %s, seed %d)",
                        pos_noise_, vel_noise_,
                        vel_bw_hz_ > 0.0 ? ("velocity band-limited to " + std::to_string(vel_bw_hz_) + " Hz").c_str()
                                         : "per sample", seed);
        }

        declareFaultParameters();

        size_t N = bodies_.size();
        states_.resize(N);
        vel_ar_.assign(N, {0.0, 0.0, 0.0});
        seen_.assign(N, false);
        last_pub_.resize(N);
        have_last_pub_.assign(N, false);
        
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
    double vel_bw_hz_{0.0};                           // 0 = white velocity noise
    double vel_ar_a_{0.0};                            // its AR(1) pole per sample
    std::vector<std::array<double, 3>> vel_ar_;       // its state per body
    std::mt19937 rng_{0};
    std::normal_distribution<double> gauss_{0.0, 1.0};

    // Fault injection state. The parameter callback and the publish timer run
    // in the same (default, mutually exclusive) callback group, so no lock.
    std::vector<fsc_autopilot_ros2_msgs::msg::Mocap> last_pub_;  // last message published per body
    std::vector<bool> have_last_pub_;
    Fault fault_;
    bool start_pending_{false};  // fault_type was set to stop/freeze/jump ...
    std::chrono::steady_clock::time_point pending_start_{};  // ... at this moment
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kMaxFaultDurationS = 1.0e6;

    void declareFaultParameters()
    {
        auto desc = [](const std::string & d) {
            rcl_interfaces::msg::ParameterDescriptor pd;
            pd.description = d;
            return pd;
        };
        this->declare_parameter<std::string>("fault_body", "uav_0",
            desc("body the next fault acts on; one of body_list"));
        this->declare_parameter<std::string>("fault_type", "none",
            desc("none | stop | freeze | jump. EVERY set of stop/freeze/jump (re)starts a fault on fault_body "
                 "for fault_duration_s; none ends any active fault at once"));
        this->declare_parameter<double>("fault_duration_s", 1.0,
            desc("fault length [s], >= 0; 0 = exactly one sample (the next publish of the body)"));
        this->declare_parameter<std::vector<double>>("fault_offset_m", {0.18, 0.0, 0.0},
            desc("jump: added to the position [dx, dy, dz] (world frame) [m]"));
        this->declare_parameter<double>("fault_yaw_deg", 110.0,
            desc("jump: the orientation is pre-multiplied (world frame) by this rotation about +z [deg]"));

        // Startup values: refuse a bad one outright; a fault_body outside
        // body_list only matters once a fault starts (a set of fault_type is
        // then refused with the reason), so it is only reported here.
        for (const char * n : {"fault_type", "fault_duration_s", "fault_offset_m", "fault_yaw_deg"}) {
            const std::string why = checkFaultParameter(this->get_parameter(n));
            if (!why.empty()) {
                throw std::invalid_argument("isaacsim_mocap_emulator: " + why);
            }
        }
        const std::string body_why = checkFaultParameter(this->get_parameter("fault_body"));
        if (!body_why.empty()) {
            RCLCPP_WARN(this->get_logger(), "%s -- set fault_body before starting a fault", body_why.c_str());
        }
        if (this->get_parameter("fault_type").as_string() != "none") {
            RCLCPP_WARN(this->get_logger(),
                "fault_type '%s' at startup does NOT start a fault: faults start only on a runtime set",
                this->get_parameter("fault_type").as_string().c_str());
        }

        // Registered after the declarations, so it sees runtime sets only.
        param_cb_ = this->add_on_set_parameters_callback(
            std::bind(&IsaacsimMocapEmulator::onSetParameters, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(),
            "Fault injection ready: ros2 param set %s fault_type stop|freeze|jump (fault_body %s, %.3f s)",
            this->get_fully_qualified_name(), this->get_parameter("fault_body").as_string().c_str(),
            this->get_parameter("fault_duration_s").as_double());
    }

    bool bodyIndex(const std::string & name, size_t * idx) const
    {
        const auto it = std::find(bodies_.begin(), bodies_.end(), name);
        if (it == bodies_.end()) {return false;}
        if (idx != nullptr) {*idx = static_cast<size_t>(it - bodies_.begin());}
        return true;
    }

    std::string bodyListString() const
    {
        std::string s;
        for (const auto & b : bodies_) {s += (s.empty() ? "" : " ") + b;}
        return s;
    }

    // Empty = acceptable; otherwise the reason the value is refused.
    std::string checkFaultParameter(const rclcpp::Parameter & p) const
    {
        const std::string & n = p.get_name();
        auto wrong_type = [&](const char * want) {
            return n + " must be a " + want + " (got " + p.get_type_name() + ")";
        };
        std::ostringstream why;
        if (n == "fault_body") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {return wrong_type("string");}
            if (!bodyIndex(p.as_string(), nullptr)) {
                why << "fault_body '" << p.as_string() << "' is not in body_list [" << bodyListString() << "]";
            }
        } else if (n == "fault_type") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {return wrong_type("string");}
            FaultType t;
            if (!parseFaultType(p.as_string(), t)) {
                why << "fault_type '" << p.as_string() << "' is not one of none | stop | freeze | jump";
            }
        } else if (n == "fault_duration_s") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {return wrong_type("double");}
            const double d = p.as_double();
            if (!std::isfinite(d) || d < 0.0 || d > kMaxFaultDurationS) {
                why << "fault_duration_s must be finite, >= 0 and <= " << kMaxFaultDurationS << " s (got " << d << ")";
            }
        } else if (n == "fault_offset_m") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {return wrong_type("double array");}
            const auto v = p.as_double_array();
            if (v.size() != 3) {
                why << "fault_offset_m must have exactly 3 elements [dx, dy, dz] (got " << v.size() << ")";
            } else if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
                why << "fault_offset_m must be finite";
            }
        } else if (n == "fault_yaw_deg") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {return wrong_type("double");}
            if (!std::isfinite(p.as_double())) {why << "fault_yaw_deg must be finite";}
        }
        return why.str();
    }

    // Runs BEFORE rclcpp stores the values; a SetParameters request calls it
    // once per parameter (in request order), SetParametersAtomically once.
    rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter> & params)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        auto refuse = [&](const std::string & why) {
            result.successful = false;
            result.reason = why;
            RCLCPP_WARN(this->get_logger(), "Parameter set refused: %s", why.c_str());
            return result;
        };

        // 1) Validate every fault_* value in this call.
        const rclcpp::Parameter * body_in_call = nullptr;
        for (const auto & p : params) {
            const std::string why = checkFaultParameter(p);
            if (!why.empty()) {return refuse(why);}
            if (p.get_name() == "fault_body") {body_in_call = &p;}
        }
        // 2) A fault start needs a valid body: the one in this call, else the
        //    stored one (only invalid if body_list lacks the startup default).
        for (const auto & p : params) {
            FaultType t;
            if (p.get_name() != "fault_type" || !parseFaultType(p.as_string(), t) || t == FaultType::kNone) {
                continue;
            }
            const std::string body = body_in_call != nullptr ?
                body_in_call->as_string() : this->get_parameter("fault_body").as_string();
            if (!bodyIndex(body, nullptr)) {
                return refuse("cannot start a fault: fault_body '" + body + "' is not in body_list [" +
                              bodyListString() + "]; set fault_body first");
            }
        }
        // 3) Act on fault_type, in request order. A start is only RECORDED
        //    here (its wall-clock moment); it begins at the next publish tick,
        //    after the whole set_parameters call has been applied, so the
        //    other fault_* values may come in the same call in any order.
        for (const auto & p : params) {
            FaultType t;
            if (p.get_name() != "fault_type" || !parseFaultType(p.as_string(), t)) {continue;}
            if (t == FaultType::kNone) {
                const bool was_pending = start_pending_;
                start_pending_ = false;
                if (fault_.active) {
                    endFault("fault_type set to none");
                } else {
                    RCLCPP_INFO(this->get_logger(), "fault_type none: %s",
                                was_pending ? "requested fault cancelled before it began" : "no fault active");
                }
            } else {
                start_pending_ = true;
                pending_start_ = std::chrono::steady_clock::now();
            }
        }
        return result;
    }

    void startPendingFault()
    {
        start_pending_ = false;
        // The fault_* values as they stand after the set_parameters call.
        const std::string body = this->get_parameter("fault_body").as_string();
        FaultType type = FaultType::kNone;
        size_t idx = 0;
        if (!parseFaultType(this->get_parameter("fault_type").as_string(), type) ||
            type == FaultType::kNone || !bodyIndex(body, &idx))
        {
            RCLCPP_ERROR(this->get_logger(), "Fault NOT started: fault_type '%s', fault_body '%s'",
                         this->get_parameter("fault_type").as_string().c_str(), body.c_str());
            return;
        }
        if (fault_.active) {endFault("restarted by a new fault_type set");}

        Fault f;
        f.active = true;
        f.body = idx;
        f.type = type;
        f.duration_s = this->get_parameter("fault_duration_s").as_double();
        f.one_sample = (f.duration_s == 0.0);
        f.start = pending_start_;
        f.end = f.start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(f.duration_s));
        const auto off = this->get_parameter("fault_offset_m").as_double_array();
        f.offset_m = {{off[0], off[1], off[2]}};
        f.yaw_deg = this->get_parameter("fault_yaw_deg").as_double();
        const double half = 0.5 * f.yaw_deg * kPi / 180.0;
        f.qz_w = std::cos(half);
        f.qz_z = std::sin(half);
        if (type == FaultType::kFreeze && have_last_pub_[idx]) {
            f.have_frozen = true;
            f.frozen = last_pub_[idx];
            f.frozen.twist = geometry_msgs::msg::Twist();  // zero
        }
        fault_ = f;

        std::ostringstream what;
        what.setf(std::ios::fixed);
        what.precision(3);
        what << "MOCAP FAULT START: body " << body << ", type " << faultTypeName(type) << ", duration ";
        if (f.one_sample) {what << "0 s (exactly one sample)";} else {what << f.duration_s << " s";}
        switch (type) {
            case FaultType::kStop:
                what << " -- publishing nothing";
                break;
            case FaultType::kFreeze:
                if (f.have_frozen) {
                    const auto & q = f.frozen.pose.position;
                    what << " -- republishing the last sample, pose (" << q.x << ", " << q.y << ", " << q.z
                         << ") bit-identical, twist 0, fresh stamps";
                } else {
                    what << " -- nothing was published for the body yet, so nothing is republished";
                }
                break;
            case FaultType::kJump:
                what << " -- offset [" << f.offset_m[0] << ", " << f.offset_m[1] << ", " << f.offset_m[2]
                     << "] m, yaw " << f.yaw_deg << " deg about +z";
                break;
            default:
                break;
        }
        if (!seen_[idx]) {what << " (body not seen yet)";}
        RCLCPP_WARN(this->get_logger(), "%s", what.str().c_str());
    }

    void endFault(const char * reason)
    {
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - fault_.start).count();
        RCLCPP_WARN(this->get_logger(),
            "MOCAP FAULT END:   body %s, type %s, duration %.3f s -- %s, %.3f s after the start, %zu samples affected",
            bodies_[fault_.body].c_str(), faultTypeName(fault_.type), fault_.duration_s, reason, elapsed,
            fault_.samples);
        fault_.active = false;
    }

    void countFaultSample()
    {
        ++fault_.samples;
        if (fault_.one_sample) {endFault("its one sample done");}
    }

    void applyJump(fsc_autopilot_ros2_msgs::msg::Mocap & m) const
    {
        m.pose.position.x += fault_.offset_m[0];
        m.pose.position.y += fault_.offset_m[1];
        m.pose.position.z += fault_.offset_m[2];
        // q <- q_z(yaw) * q  (Hamilton product, rotation applied in the world frame)
        const auto q = m.pose.orientation;
        const double c = fault_.qz_w;
        const double s = fault_.qz_z;
        m.pose.orientation.w = c * q.w - s * q.z;
        m.pose.orientation.x = c * q.x - s * q.y;
        m.pose.orientation.y = c * q.y + s * q.x;
        m.pose.orientation.z = c * q.z + s * q.w;
    }

    void publishMocap()
    {
        if (start_pending_) {startPendingFault();}
        if (fault_.active && !fault_.one_sample && std::chrono::steady_clock::now() >= fault_.end) {
            endFault("duration elapsed");
        }

        for (size_t i = 0; i < bodies_.size(); ++i) {
            if (!seen_[i]) {continue;}
            const bool faulted = fault_.active && fault_.body == i;
            if (faulted && fault_.type == FaultType::kStop) {
                countFaultSample();
                continue;
            }
            if (faulted && fault_.type == FaultType::kFreeze) {
                if (fault_.have_frozen) {
                    fsc_autopilot_ros2_msgs::msg::Mocap frozen = fault_.frozen;  // pose bit-identical, twist 0
                    frozen.header.stamp = this->now();  // fresh stamp, like the real processor
                    mocap_pubs_[i]->publish(frozen);
                    last_pub_[i] = frozen;
                }
                countFaultSample();
                continue;
            }
            fsc_autopilot_ros2_msgs::msg::Mocap mocap_msg;
            mocap_msg.header.stamp = states_[i].pose_inertial.header.stamp;
            mocap_msg.header.frame_id = "map";
            mocap_msg.pose = states_[i].pose_inertial.pose;
            mocap_msg.twist.linear = states_[i].twist_inertial.twist.linear;
            if (faulted && fault_.type == FaultType::kJump) {applyJump(mocap_msg);}
            if (pos_noise_ > 0.0) {
                mocap_msg.pose.position.x += pos_noise_ * gauss_(rng_);
                mocap_msg.pose.position.y += pos_noise_ * gauss_(rng_);
                mocap_msg.pose.position.z += pos_noise_ * gauss_(rng_);
            }
            if (vel_noise_ > 0.0 && vel_ar_a_ > 0.0) {
                const double b = std::sqrt(1.0 - vel_ar_a_ * vel_ar_a_) * vel_noise_;
                auto & n = vel_ar_[i];
                for (auto & v : n) {v = vel_ar_a_ * v + b * gauss_(rng_);}
                mocap_msg.twist.linear.x += n[0];
                mocap_msg.twist.linear.y += n[1];
                mocap_msg.twist.linear.z += n[2];
            } else if (vel_noise_ > 0.0) {
                mocap_msg.twist.linear.x += vel_noise_ * gauss_(rng_);
                mocap_msg.twist.linear.y += vel_noise_ * gauss_(rng_);
                mocap_msg.twist.linear.z += vel_noise_ * gauss_(rng_);
            }
            mocap_msg.twist.angular = states_[i].twist_body.twist.angular; // angular rates are in body frame
            mocap_pubs_[i]->publish(mocap_msg);
            last_pub_[i] = mocap_msg;
            have_last_pub_[i] = true;
            if (faulted) {countFaultSample();}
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
