#include "icart_driver/icart_drive.hpp"

#include <algorithm>
#include <cmath>

IcartDriver::IcartDriver(const rclcpp::NodeOptions & options)
: Node("icart_driver", options),
interval_ms(get_parameter("interval_ms").as_int()),
cmd_vel_timeout_ms(get_parameter("cmd_vel_timeout_ms").as_int()),
linear_max_vel(get_parameter("linear_max.vel").as_double()),
linear_max_acc(get_parameter("linear_max.acc").as_double()),
angular_max_vel(get_parameter("angular_max.vel").as_double()),
angular_max_acc(get_parameter("angular_max.acc").as_double()),
p_gain_(get_parameter_or("p_gain", 0.5)),
i_gain_(get_parameter_or("i_gain", 1.0)),
d_gain_(get_parameter_or("d_gain", 0.0)),
drive_yaw_correction_limit_(get_parameter_or("drive_yaw_correction_limit", 0.54)),
odom_frame_id_(get_parameter("odom_frame_id").as_string()),
base_frame_id_(get_parameter("base_frame_id").as_string()),
slip_min_wheel_speed_(get_parameter_or("slip.min_wheel_speed", 0.1)),
slip_window_(get_parameter_or("slip.window", 2.0)),
slip_min_path_(get_parameter_or("slip.min_path", 0.3)),
slip_motion_ratio_(get_parameter_or("slip.motion_ratio", 0.25)),
slip_hold_(get_parameter_or("slip.hold", 1.0)),
slip_half_tread_(get_parameter_or("slip.half_tread", 0.26))
{
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/icart/odom", 10);

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, std::bind(&IcartDriver::cmd_vel_callback, this, std::placeholders::_1));

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/rsf/imu", rclcpp::SensorDataQoS(), std::bind(&IcartDriver::imu_callback, this, std::placeholders::_1));

    restart_sub_ = this->create_subscription<std_msgs::msg::Empty>(
        "restart", 10, std::bind(&IcartDriver::restart_callback, this, std::placeholders::_1));

    emergency_sub_ = this->create_subscription<std_msgs::msg::Empty>(
        "emergency", 10, std::bind(&IcartDriver::emergency_callback, this, std::placeholders::_1));

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        get_parameter_or<std::string>("slip.pose_topic", "/rsf_3d_localization/pose_with_covariance"), 10,
        std::bind(&IcartDriver::pose_callback, this, std::placeholders::_1));
    slip_pub_ = this->create_publisher<std_msgs::msg::Bool>("icart/drive_slip", 10);

    wheel_status_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("icart/wheel_status", 10);
    twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("icart/wheel_twist", 10);
    twist_ref_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("icart/wheel_twist_ref", 10);

    bringup_ypspur();

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(interval_ms),
        std::bind(&IcartDriver::loop, this));
}

IcartDriver::~IcartDriver()
{
    Spur_free();
}

void IcartDriver::apply_limits()
{
    Spur_set_vel(linear_max_vel);
    Spur_set_angvel(angular_max_vel + drive_yaw_correction_limit_);
    Spur_set_accel(linear_max_acc);
    Spur_set_angaccel(angular_max_acc);
}

void IcartDriver::init_params()
{
    apply_limits();

    Spur_set_pos_GL(0, 0, 0);
    Spur_free();
}

void IcartDriver::bringup_ypspur()
{
    if(Spur_init() == 1){
        RCLCPP_INFO(this->get_logger(), "Bring up ypspur");
        ypspur_flag_ = true;
        init_params();
    }else{
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Waiting for ypspur-coordinator...");
    }
}

void IcartDriver::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    const auto now = std::chrono::steady_clock::now();
    const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);
    const double dt = stamp.nanoseconds() != 0
        ? (stamp - last_imu_stamp_).seconds()
        : std::chrono::duration<double>(now - last_imu_).count();
    const double rate = msg->angular_velocity.y;
    if(dt <= 0.0 || dt > cmd_vel_timeout_ms * 1e-3){
        // 初回・途絶後はフィルタを初期化
        yaw_rate_ = rate;
    }else{
        yaw_rate_ += dt / (YAW_RATE_FILTER_TAU + dt) * (rate - yaw_rate_);
    }
    last_imu_stamp_ = stamp;
    last_imu_ = now;
}

void IcartDriver::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_cmd_vel_).count();
    const bool moving = msg->linear.x != 0.0 || msg->angular.z != 0.0;
    const bool imu_alive = now - last_imu_ < std::chrono::milliseconds(cmd_vel_timeout_ms);
    const double limit = drive_yaw_correction_limit_;
    const double cmd_angular = std::clamp(msg->angular.z, -angular_max_vel, angular_max_vel);

    // yawの補正
    double angular = cmd_angular;
    if(moving && imu_alive && cmd_vel_active_ && dt > 0.0){
        const double error = cmd_angular - yaw_rate_;
        yaw_error_integral_ = std::clamp(yaw_error_integral_ + i_gain_ * error * dt, -limit, limit);
        angular += std::clamp(
            p_gain_ * error + yaw_error_integral_ + d_gain_ * (error - last_yaw_error_) / dt, -limit, limit);
        last_yaw_error_ = error;
    }else{
        yaw_error_integral_ = 0.0;
        last_yaw_error_ = 0.0;
    }
    Spur_vel(msg->linear.x, angular);
    last_cmd_vel_ = now;
    cmd_vel_active_ = true;
}

void IcartDriver::restart_callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    (void)msg;
    bringup_ypspur();
    Spur_unfreeze();
    RCLCPP_INFO(this->get_logger(), "Restart ypspur");
}

void IcartDriver::emergency_callback(const std_msgs::msg::Empty::SharedPtr msg)
{
    (void)msg;
    Spur_freeze();
    RCLCPP_INFO(this->get_logger(), "Emergency stop ypspur");
}

void IcartDriver::pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
    pose_x_ = msg->pose.pose.position.x;
    pose_y_ = msg->pose.pose.position.y;
    pose_valid_ = true;
    last_pose_ = std::chrono::steady_clock::now();
}

void IcartDriver::update_slip()
{
    const auto now_tp = std::chrono::steady_clock::now();
    const double now = std::chrono::duration<double>(now_tp.time_since_epoch()).count();
    double v, w;
    Spur_get_vel(&v, &w);
    const double right = v + w * slip_half_tread_;
    const double left = v - w * slip_half_tread_;
    const bool imu_alive = now_tp - last_imu_ < std::chrono::milliseconds(cmd_vel_timeout_ms);
    const bool pose_alive = pose_valid_ && now_tp - last_pose_ < std::chrono::seconds(1);
    const double dt = slip_last_t_ < 0.0 ? 0.0 : std::min(now - slip_last_t_, 0.3);
    slip_last_t_ = now;
    slip_path_ += (std::abs(right) + std::abs(left)) / 2.0 * dt;
    slip_yaw_ += yaw_rate_ * dt;

    bool candidate = false;
    if(!imu_alive || !pose_alive){
        slip_samples_.clear();
        slip_moving_since_ = -1.0;
    }else{
        slip_samples_.push_back({now, slip_path_, slip_yaw_, pose_x_, pose_y_});
        while(!slip_samples_.empty() && now - slip_samples_.front().t > slip_window_ + 0.5){
            slip_samples_.pop_front();
        }
        if(std::max(std::abs(right), std::abs(left)) >= slip_min_wheel_speed_){
            if(slip_moving_since_ < 0.0) slip_moving_since_ = now;
        }else{
            slip_moving_since_ = -1.0;
        }
        if(slip_moving_since_ >= 0.0 && now - slip_moving_since_ >= slip_window_){
            const auto it = std::find_if(slip_samples_.begin(), slip_samples_.end(),
                [&](const SlipSample & s){ return s.t >= now - slip_window_; });
            if(it != slip_samples_.end()){
                const auto & last = slip_samples_.back();
                const double path = last.path - it->path;
                const double motion = std::hypot(last.x - it->x, last.y - it->y)
                    + std::abs(last.yaw - it->yaw) * slip_half_tread_;
                candidate = path >= slip_min_path_ && motion < slip_motion_ratio_ * path;
            }
        }
    }

    if(candidate){
        if(slip_candidate_since_ < 0.0) slip_candidate_since_ = now;
    }else{
        slip_candidate_since_ = -1.0;
    }
    const bool slip = slip_candidate_since_ >= 0.0 && now - slip_candidate_since_ >= slip_hold_;
    if(slip != slip_){
        if(slip){
            RCLCPP_WARN(this->get_logger(), "drive slip: wheels turning but body not moving (v %.2f, w %.2f)", v, w);
        }else{
            RCLCPP_INFO(this->get_logger(), "drive slip cleared");
        }
        slip_ = slip;
    }
    std_msgs::msg::Bool msg;
    msg.data = slip_;
    slip_pub_->publish(msg);
}

void IcartDriver::publish_status()
{
    double ang_r, ang_l, vel_r, vel_l, torque_r, torque_l, v, w, v_ref, w_ref;
    YP_get_wheel_ang(&ang_r, &ang_l);
    YP_get_wheel_vel(&vel_r, &vel_l);
    YP_get_wheel_torque(&torque_r, &torque_l);
    Spur_get_vel(&v, &w);
    YP_get_vref(&v_ref, &w_ref);

    sensor_msgs::msg::JointState states;
    states.header.stamp = this->now();
    states.name = {"right_wheel", "left_wheel"};
    states.position = {ang_r, ang_l};
    states.velocity = {vel_r, vel_l};
    states.effort = {torque_r, torque_l};
    wheel_status_pub_->publish(states);

    geometry_msgs::msg::TwistStamped twist;
    twist.header = states.header;
    twist.twist.linear.x = v;
    twist.twist.angular.z = w;
    twist_pub_->publish(twist);

    twist.twist.linear.x = v_ref;
    twist.twist.angular.z = w_ref;
    twist_ref_pub_->publish(twist);
}

void IcartDriver::loop()
{
    if(!ypspur_flag_){
        bringup_ypspur();
        return;
    }

    publish_status();

    if(cmd_vel_active_ && std::chrono::steady_clock::now() - last_cmd_vel_ > std::chrono::milliseconds(cmd_vel_timeout_ms)){
        Spur_vel(0.0, 0.0);
        cmd_vel_active_ = false;
        RCLCPP_WARN(this->get_logger(), "cmd_vel timed out, stopping");
    }

    publish_odom();
    update_slip();

    loop_count_++;
    if(loop_count_ * interval_ms >= 1000){
        loop_count_ = 0;
        apply_limits();
        if(YP_get_error_state()){
            RCLCPP_WARN(this->get_logger(), "Lost connection to ypspur-coordinator. Reconnecting...");
            ypspur_flag_ = false;
        }
    }
}

void IcartDriver::publish_odom()
{
    double x, y, yaw, v, w;
    Spur_get_pos_GL(&x, &y, &yaw);
    double stamp = Spur_get_vel(&v, &w);
    if(stamp <= last_odom_stamp_) return;
    last_odom_stamp_ = stamp;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = this->now();
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = base_frame_id_;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
    odom.twist.twist.linear.x = v;
    odom.twist.twist.angular.z = w;
    odom_pub_->publish(odom);
}
