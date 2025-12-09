// formation_pid_controller.cpp
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>

#include <cmath>
#include <algorithm>
#include <fstream>   // <-- 新增：文件输出


// ------------ Leader 轨迹参数 ------------
const double A = 5.0;          // y 方向正弦振幅
const double omega = 0.5;      // 正弦角频率
const double z_height = 2.0;   // 领机相对起点的高度抬升
const double speed_x = 1.0;    // x 方向匀速

// ------------ 编队几何（等边三角形，leader 在前） ------------
const double L = 5.0; // 边长（可根据场地调整）

// leader 偏移（用于统一接口，实际为 0）
double x0_offset = 0.0, y0_offset = 0.0, z0_offset = 0.0;
// follower1：左后
double x1_offset = -L/2.0;
double y1_offset = -std::sqrt(3.0)/2.0 * L;
double z1_offset = 0.0;
// follower2：右后
double x2_offset =  L/2.0;
double y2_offset = -std::sqrt(3.0)/2.0 * L;
double z2_offset = 0.0;

// ------------ PID 初值（可 rosparam/动态调参扩展） ------------
double pid_kp_default = 1.2;
double pid_ki_default = 0.01;
double pid_kd_default = 0.10;

// MAV 状态与位姿
mavros_msgs::State current_state;

geometry_msgs::PoseStamped actual_pose0, actual_pose1, actual_pose2;
bool have_pose0=false, have_pose1=false, have_pose2=false;

geometry_msgs::TwistStamped vel1_actual; bool have_v1=false;
void v1_cb(const geometry_msgs::TwistStamped::ConstPtr& msg){ vel1_actual=*msg; have_v1=true; }

void state_callback(const mavros_msgs::State::ConstPtr& msg){ current_state = *msg; }
void pose0_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){ actual_pose0 = *msg; have_pose0 = true; }
void pose1_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){ actual_pose1 = *msg; have_pose1 = true; }
void pose2_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){ actual_pose2 = *msg; have_pose2 = true; }

// ------------ 简单 PID ------------
class PID {
public:
    PID(double kp=0, double ki=0, double kd=0, double i_max=1.0, double out_max=2.0)
        : kp_(kp), ki_(ki), kd_(kd), i_max_(i_max), out_max_(out_max),
          integral_(0.0), prev_error_(0.0), first_(true) {}

    double update(double error, double dt) {
        if (dt <= 0) return 0.0;
        if (first_) { prev_error_ = error; first_ = false; }
        // P
        double P = kp_ * error;
        // I
        integral_ += error * dt;
        integral_ = clamp(integral_, -i_max_, i_max_);
        double I = ki_ * integral_;
        // D（对误差微分）
        double derivative = (error - prev_error_) / dt;
        double D = kd_ * derivative;
        prev_error_ = error;

        double out = P + I + D;
        out = clamp(out, -out_max_, out_max_);
        return out;
    }

    void reset(){ integral_ = 0.0; prev_error_ = 0.0; first_ = true; }
    void setGains(double kp, double ki, double kd){ kp_=kp; ki_=ki; kd_=kd; }

private:
    double kp_, ki_, kd_;
    double i_max_, out_max_;
    double integral_, prev_error_;
    bool first_;
    static double clamp(double v, double lo, double hi){ return std::min(hi, std::max(lo, v)); }
};
inline double clampd(double v, double lo, double hi){ return std::min(hi, std::max(lo, v)); }

// follower PID（三轴各一）
PID pid1_x(pid_kp_default, pid_ki_default, pid_kd_default, 5.0, 2.0);
PID pid1_y(pid_kp_default, pid_ki_default, pid_kd_default, 5.0, 2.0);
PID pid1_z(pid_kp_default, pid_ki_default, pid_kd_default, 5.0, 1.0);

PID pid2_x(pid_kp_default, pid_ki_default, pid_kd_default, 5.0, 2.0);
PID pid2_y(pid_kp_default, pid_ki_default, pid_kd_default, 5.0, 2.0);
PID pid2_z(pid_kp_default, pid_ki_default, pid_kd_default, 5.0, 1.0);

// -------- 新增：日志文件句柄 --------
std::ofstream log_file;

int main(int argc, char **argv)
{
    ros::init(argc, argv, "formation_pid_controller");
    ros::NodeHandle nh;

    // ---- Subscribers ----
    ros::Subscriber state_sub_uav0 = nh.subscribe<mavros_msgs::State>("uav0/mavros/state", 10, state_callback);
    ros::Subscriber state_sub_uav1 = nh.subscribe<mavros_msgs::State>("uav1/mavros/state", 10, state_callback);
    ros::Subscriber state_sub_uav2 = nh.subscribe<mavros_msgs::State>("uav2/mavros/state", 10, state_callback);

    ros::Subscriber pose_sub_uav0 = nh.subscribe<geometry_msgs::PoseStamped>("uav0/mavros/local_position/pose", 10, pose0_cb);
    ros::Subscriber pose_sub_uav1 = nh.subscribe<geometry_msgs::PoseStamped>("uav1/mavros/local_position/pose", 10, pose1_cb);
    ros::Subscriber pose_sub_uav2 = nh.subscribe<geometry_msgs::PoseStamped>("uav2/mavros/local_position/pose", 10, pose2_cb);

    ros::Subscriber vel_sub_uav1  = nh.subscribe<geometry_msgs::TwistStamped>("uav1/mavros/local_position/velocity_local", 10, v1_cb);

    // ---- Service clients （保留你的 GUIDED/TOL 流程）----
    ros::ServiceClient set_mode_client_uav0 = nh.serviceClient<mavros_msgs::SetMode>("uav0/mavros/set_mode");
    ros::ServiceClient arming_client_uav0   = nh.serviceClient<mavros_msgs::CommandBool>("uav0/mavros/cmd/arming");
    ros::ServiceClient set_mode_client_uav1 = nh.serviceClient<mavros_msgs::SetMode>("uav1/mavros/set_mode");
    ros::ServiceClient arming_client_uav1   = nh.serviceClient<mavros_msgs::CommandBool>("uav1/mavros/cmd/arming");
    ros::ServiceClient set_mode_client_uav2 = nh.serviceClient<mavros_msgs::SetMode>("uav2/mavros/set_mode");
    ros::ServiceClient arming_client_uav2   = nh.serviceClient<mavros_msgs::CommandBool>("uav2/mavros/cmd/arming");

    ros::ServiceClient takeoff_client_uav0  = nh.serviceClient<mavros_msgs::CommandTOL>("uav0/mavros/cmd/takeoff");
    ros::ServiceClient takeoff_client_uav1  = nh.serviceClient<mavros_msgs::CommandTOL>("uav1/mavros/cmd/takeoff");
    ros::ServiceClient takeoff_client_uav2  = nh.serviceClient<mavros_msgs::CommandTOL>("uav2/mavros/cmd/takeoff");

    // ---- Publishers ----
    ros::Publisher local_pos_pub1 = nh.advertise<geometry_msgs::PoseStamped>("uav1/mavros/setpoint_position/local", 10);                 // leader 用位置
    // ros::Publisher local_vel_pub0 = nh.advertise<geometry_msgs::Twist>("uav0/mavros/setpoint_velocity/cmd_vel_unstamped", 10);           // follower1 用速度
    // ros::Publisher local_vel_pub2 = nh.advertise<geometry_msgs::Twist>("uav2/mavros/setpoint_velocity/cmd_vel_unstamped", 10);           // follower2 用速度
    ros::Publisher local_vel_pub0 = nh.advertise<geometry_msgs::TwistStamped>("uav0/mavros/setpoint_velocity/cmd_vel", 10);
    ros::Publisher local_vel_pub2 = nh.advertise<geometry_msgs::TwistStamped>("uav2/mavros/setpoint_velocity/cmd_vel", 10);

    ros::Rate rate(50.0);

      // -------- 新增：打开日志文件（可改为 rosparam 配置路径）--------
    std::string log_path = "/tmp/formation_log.csv";
    nh.param<std::string>("formation_log_path", log_path, log_path);
    log_file.open(log_path.c_str());
    if (!log_file.is_open()) {
        ROS_ERROR("Failed to open log file: %s", log_path.c_str());
    } else {
        ROS_INFO("Logging formation data to: %s", log_path.c_str());
        // 写入表头：时间 + leader 期望/实际 + follower0 期望/实际 + follower2 期望/实际
        log_file << "t,"
                 << "ld_x,ld_y,ld_z,"   // leader desired
                 << "la_x,la_y,la_z,"   // leader actual
                 << "f0d_x,f0d_y,f0d_z,"// follower0 desired
                 << "f0a_x,f0a_y,f0a_z,"// follower0 actual
                 << "f2d_x,f2d_y,f2d_z,"// follower2 desired
                 << "f2a_x,f2a_y,f2a_z" // follower2 actual
                 << std::endl;
    }

    ROS_INFO("Waiting for pose topics...");
    ros::Time start_wait = ros::Time::now();
    while (ros::ok() && !(have_pose0 && have_pose1 && have_pose2)) {
        ros::spinOnce();
        if ((ros::Time::now()-start_wait).toSec() > 5.0) {
            ROS_WARN("Still waiting for all poses (uav0/1/2). Proceeding anyway.");
            break;
        }
        rate.sleep();
    }

    // ---- 模式、解锁、起飞（与原逻辑一致）----
    mavros_msgs::SetMode guided;
    guided.request.base_mode = 0;
    guided.request.custom_mode = "GUIDED";
    set_mode_client_uav0.call(guided);
    set_mode_client_uav1.call(guided);
    set_mode_client_uav2.call(guided);

    mavros_msgs::CommandBool arm_cmd; arm_cmd.request.value = true;
    arming_client_uav0.call(arm_cmd);
    arming_client_uav1.call(arm_cmd);
    arming_client_uav2.call(arm_cmd);

    mavros_msgs::CommandTOL takeoff;
    takeoff.request.altitude = 2;
    takeoff.request.latitude = 0;
    takeoff.request.longitude = 0;
    takeoff.request.min_pitch = 0;
    takeoff.request.yaw = 0;
    takeoff_client_uav0.call(takeoff);
    takeoff_client_uav1.call(takeoff);
    takeoff_client_uav2.call(takeoff);

    ros::Duration(6.0).sleep();

    // ---- 轨迹起点记录 ----
    bool ref_init = false;
    geometry_msgs::Point ref1_origin;
    ros::Time t_prev = ros::Time::now();
    ros::Time t0 = ros::Time::now(); // 单调时间起点

    // 主循环
    while (ros::ok()) {
        ros::Time now = ros::Time::now();
        double dt = (now - t_prev).toSec();
        if (dt <= 0.0) { ros::spinOnce(); rate.sleep(); continue; }

        // 起飞后记录 leader 起点
        if (!ref_init && have_pose1 && actual_pose1.pose.position.z > 1.5) {
            ref1_origin = actual_pose1.pose.position;
            ref_init = true;
            pid1_x.reset(); pid1_y.reset(); pid1_z.reset();
            pid2_x.reset(); pid2_y.reset(); pid2_z.reset();
        }

        // 生成 leader 期望轨迹（位置 + 速度）
        geometry_msgs::PoseStamped pose1_cmd;
        geometry_msgs::Twist      vel1_cmd;   // 前馈

        double tt = (now - t0).toSec();
        if (!ref_init) { // 未完成起点初始化前，保持当前点上方 hover
            pose1_cmd.pose.position.x = actual_pose1.pose.position.x;
            pose1_cmd.pose.position.y = actual_pose1.pose.position.y;
            pose1_cmd.pose.position.z = actual_pose1.pose.position.z + 0.0; // 可加微小上抬
            vel1_cmd.linear.x = 0.0; vel1_cmd.linear.y = 0.0; vel1_cmd.linear.z = 0.0;
        } else {
            pose1_cmd.pose.position.x = ref1_origin.x + speed_x * tt;
            pose1_cmd.pose.position.y = ref1_origin.y + A * std::sin(omega * tt);
            pose1_cmd.pose.position.z = ref1_origin.z + z_height;

            vel1_cmd.linear.x = speed_x;
            vel1_cmd.linear.y = A * omega * std::cos(omega * tt);
            vel1_cmd.linear.z = 0.0;
        }

        // -------- follower 目标（用 leader “期望” + 偏移）--------
        geometry_msgs::Point des0_pt, des2_pt;
        des0_pt.x = pose1_cmd.pose.position.x + x1_offset;
        des0_pt.y = pose1_cmd.pose.position.y + y1_offset;
        des0_pt.z = pose1_cmd.pose.position.z + z1_offset;

        des2_pt.x = pose1_cmd.pose.position.x + x2_offset;
        des2_pt.y = pose1_cmd.pose.position.y + y2_offset;
        des2_pt.z = pose1_cmd.pose.position.z + z2_offset;

        // 位置误差
        double err0_x = des0_pt.x - actual_pose0.pose.position.x;
        double err0_y = des0_pt.y - actual_pose0.pose.position.y;
        double err0_z = des0_pt.z - actual_pose0.pose.position.z;

        double err2_x = des2_pt.x - actual_pose2.pose.position.x;
        double err2_y = des2_pt.y - actual_pose2.pose.position.y;
        double err2_z = des2_pt.z - actual_pose2.pose.position.z;

        // PID(位置误差->速度校正) + 前馈速度
        geometry_msgs::TwistStamped vel0_cmd, vel2_cmd;

        vel0_cmd.header.stamp = ros::Time::now();
        vel0_cmd.header.frame_id = "map";   // or "world"

        // 限幅（可按需要调大/调小）
        const double VEL_LIM_XY = 2.0;
        const double VEL_LIM_Z  = 1.0;

        vel0_cmd.twist.linear.x = -clampd( vel1_cmd.linear.x + pid1_x.update(err0_x, dt), -VEL_LIM_XY, VEL_LIM_XY );
        vel0_cmd.twist.linear.y = clampd( vel1_cmd.linear.y + pid1_y.update(err0_y, dt), -VEL_LIM_XY, VEL_LIM_XY );
        vel0_cmd.twist.linear.z = clampd( vel1_cmd.linear.z + pid1_z.update(err0_z, dt), -VEL_LIM_Z , VEL_LIM_Z  );

        vel2_cmd.header = vel0_cmd.header;

        vel2_cmd.twist.linear.x = clampd( vel1_cmd.linear.x + pid2_x.update(err2_x, dt), -VEL_LIM_XY, VEL_LIM_XY );
        vel2_cmd.twist.linear.y = clampd( vel1_cmd.linear.y + pid2_y.update(err2_y, dt), -VEL_LIM_XY, VEL_LIM_XY );
        vel2_cmd.twist.linear.z = clampd( vel1_cmd.linear.z + pid2_z.update(err2_z, dt), -VEL_LIM_Z , VEL_LIM_Z  );

        // 发布：leader 用位置；follower 用速度
        local_pos_pub1.publish(pose1_cmd);
        local_vel_pub0.publish(vel0_cmd);
        local_vel_pub2.publish(vel2_cmd);

                // -------- 新增：记录数据到 CSV --------
        if (log_file.is_open() && have_pose0 && have_pose1 && have_pose2) {
            double t = (now - t0).toSec();

            // leader desired
            double ld_x = pose1_cmd.pose.position.x;
            double ld_y = pose1_cmd.pose.position.y;
            double ld_z = pose1_cmd.pose.position.z;

            // leader actual
            double la_x = actual_pose1.pose.position.x;
            double la_y = actual_pose1.pose.position.y;
            double la_z = actual_pose1.pose.position.z;

            // follower0 desired (uav0)
            double f0d_x = des0_pt.x;
            double f0d_y = des0_pt.y;
            double f0d_z = des0_pt.z;

            // follower0 actual
            double f0a_x = actual_pose0.pose.position.x;
            double f0a_y = actual_pose0.pose.position.y;
            double f0a_z = actual_pose0.pose.position.z;

            // follower2 desired (uav2)
            double f2d_x = des2_pt.x;
            double f2d_y = des2_pt.y;
            double f2d_z = des2_pt.z;

            // follower2 actual
            double f2a_x = actual_pose2.pose.position.x;
            double f2a_y = actual_pose2.pose.position.y;
            double f2a_z = actual_pose2.pose.position.z;

            log_file << t << ","
                     << ld_x << "," << ld_y << "," << ld_z << ","
                     << la_x << "," << la_y << "," << la_z << ","
                     << f0d_x << "," << f0d_y << "," << f0d_z << ","
                     << f0a_x << "," << f0a_y << "," << f0a_z << ","
                     << f2d_x << "," << f2d_y << "," << f2d_z << ","
                     << f2a_x << "," << f2a_y << "," << f2a_z
                     << std::endl;
        }

        // debug（可选）
        // ROS_INFO_THROTTLE(1.0, "err0=[%.2f %.2f %.2f] v0=[%.2f %.2f %.2f]",
        //     err0_x, err0_y, err0_z, vel0_cmd.linear.x, vel0_cmd.linear.y, vel0_cmd.linear.z);
        // ROS_INFO_THROTTLE(1.0, "err2=[%.2f %.2f %.2f] v2=[%.2f %.2f %.2f]",
        //     err2_x, err2_y, err2_z, vel2_cmd.linear.x, vel2_cmd.linear.y, vel2_cmd.linear.z);

        t_prev = now;
        ros::spinOnce();
        rate.sleep();
    }


    if (log_file.is_open()) {
        log_file.close();
    }
    
    return 0;
}
