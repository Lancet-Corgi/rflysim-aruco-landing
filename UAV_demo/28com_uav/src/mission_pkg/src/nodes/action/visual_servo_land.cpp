/******************************************************************************
 * @file       visual_servo_land.cpp
 * @brief      二维码(ArUco)视觉伺服降落节点实现
 *
 * @details    控制思路（比气球撞击简单、也更安全）：
 *
 *             下视相机朝正下方，目标在地面上。设当前离地高度 h，
 *             图像上偏离主点 (cx,cy) 的像素误差可以换算成地面上的米级偏差：
 *                 off_right = (u - cx) * h / fx      // 图像右方向
 *                 off_down  = (v - cy) * h / fy      // 图像下方向
 *             再按相机安装方向映射到机体轴（默认俯视、机头朝上，见 sign_body_*）。
 *             得到「目标相对无人机」的水平偏差后做速度控制靠近；
 *             同时用 P 控制维持高度，只有对准稳定后才把期望高度 z_cmd_ 缓慢下压。
 *
 *             为什么用「上锁」的方式下降而不是逐帧判断：
 *             二维码在 1.8m 高时只有 40 来个像素，检测会断续丢帧，
 *             如果每一帧都重新判断"是否对准"，会永远卡在差几厘米的位置不敢下降。
 ******************************************************************************/
#include "nodes/action/visual_servo_land.h"

#include <algorithm>
#include <cmath>

VisualServoLand::VisualServoLand(const std::string& name, const NodeConfig& config)
    : DroneActionNode(name, config),
      fx_(320.0), fy_(320.0), cx_(320.0), cy_(240.0) {
    auto nh = mct->getROSHandle();
    nh->param<double>("fx", fx_, 320.0);
    nh->param<double>("fy", fy_, 320.0);
    nh->param<double>("cx", cx_, 320.0);
    nh->param<double>("cy", cy_, 240.0);
}

PortsList VisualServoLand::providedPorts() {
    return {
        // 来自 ArucoDetector 的实时检测结果（持续刷新，不能用去程留下的旧值）
        InputPort<PixelTarget>("pixel_target", "二维码像素目标(中心+尺寸)"),
        InputPort<double>("marker_angle", 0.0, "二维码在图像中的朝向角(rad)"),

        InputPort<double>("ground_z", 0.0, "地面高度(米)"),
        InputPort<double>("align_tol_m", 0.10, "水平对准判据(米)"),
        InputPort<double>("align_stable_time", 0.6, "连续对准多久才允许下降(s)"),
        InputPort<double>("data_hold", 0.4, "短暂丢帧时沿用上一帧的最长时间(s)"),
        InputPort<double>("descend_speed", 0.20, "下降速度(m/s，已限幅)"),
        InputPort<double>("freeze_alt", 0.45, "低于该高度只垂直下降(m)"),
        InputPort<double>("max_horizontal_speed", 0.40, "水平速度限幅(m/s)"),
        InputPort<double>("max_vz", 0.35, "垂直速度限幅(m/s)"),
        InputPort<double>("k_p_xy", 0.80, "水平误差到速度的比例增益(1/s)"),
        InputPort<double>("k_p_z", 0.80, "高度误差到垂直速度的比例增益(1/s)"),
        InputPort<double>("min_altitude", 0.30, "离地最低高度，到达后交给 Land"),
        InputPort<double>("max_altitude", 2.00, "离地最高高度限幅"),
        InputPort<double>("max_offset", 0.80, "单次水平修正位移上限(m)"),
        InputPort<double>("sign_body_x", -1.0, "图像v->机体x符号，方向跑反就改+1"),
        InputPort<double>("sign_body_y", -1.0, "图像u->机体y符号，方向跑反就改+1"),
        InputPort<double>("search_delay", 5.0, "丢失多久后开始摆头搜索(s)"),
        InputPort<double>("search_yaw_rate", 0.70, "摆头搜索角速度(rad/s)"),
        InputPort<double>("search_amplitude", 0.35, "摆头搜索幅度(rad)"),
        InputPort<double>("lost_handover_alt", 0.55, "近地丢失目标时，低于该高度直接交给 Land"),
        InputPort<double>("max_yaw_rate", 0.20, "航向修正最大角速度(rad/s)"),
        InputPort<bool>("yaw_align", false, "是否用二维码朝向修正航向"),
        InputPort<double>("k_yaw_align", 0.80, "航向修正比例系数"),
        InputPort<double>("yaw_tol", 0.08, "航向死区(rad)"),
        InputPort<double>("yaw_max_correction", 0.80, "允许的最大航向修正量(rad)"),
        InputPort<double>("timeout", 300.0, "降落阶段超时(s)")
    };
}

NodeStatus VisualServoLand::onStart() {
    auto rd = [this](const char* key, double def) {
        auto v = getInput<double>(key);
        return v ? v.value() : def;
    };
    auto rb = [this](const char* key, bool def) {
        auto v = getInput<bool>(key);
        return v ? v.value() : def;
    };

    ground_z_             = rd("ground_z", 0.0);
    align_tol_m_          = rd("align_tol_m", 0.10);
    align_stable_time_    = rd("align_stable_time", 0.6);
    data_hold_            = rd("data_hold", 0.4);
    descend_speed_        = rd("descend_speed", 0.20);
    freeze_alt_           = rd("freeze_alt", 0.45);
    max_horizontal_speed_ = rd("max_horizontal_speed", 0.40);
    max_vz_               = rd("max_vz", 0.35);
    k_p_xy_               = rd("k_p_xy", 0.80);
    k_p_z_                = rd("k_p_z", 0.80);
    min_altitude_         = rd("min_altitude", 0.30);
    max_altitude_         = rd("max_altitude", 2.00);
    max_offset_           = rd("max_offset", 0.80);
    sign_body_x_          = rd("sign_body_x", -1.0);
    sign_body_y_          = rd("sign_body_y", -1.0);
    search_delay_         = rd("search_delay", 5.0);
    search_yaw_rate_      = rd("search_yaw_rate", 0.70);
    search_amplitude_     = rd("search_amplitude", 0.35);
    lost_handover_alt_    = rd("lost_handover_alt", 0.55);
    max_yaw_rate_         = rd("max_yaw_rate", 0.20);
    yaw_align_            = rb("yaw_align", false);
    k_yaw_align_          = rd("k_yaw_align", 0.80);
    yaw_tol_              = rd("yaw_tol", 0.08);
    yaw_max_correction_   = rd("yaw_max_correction", 0.80);
    timeout_              = rd("timeout", 300.0);

    z_min_ = ground_z_ + min_altitude_;
    z_max_ = ground_z_ + max_altitude_;

    start_time_   = ros::Time::now();
    last_tick_    = start_time_;
    last_seen_    = ros::Time(0);
    has_seen_     = false;
    descending_   = false;
    stable_time_  = 0.0;
    last_angle_   = 0.0;
    last_off_norm_ = 10.0;
    searching_    = false;
    search_t0_    = ros::Time(0);
    search_lock_yaw_ = 0.0;

    z_cmd_   = z_max_;
    yaw_cmd_ = 0.0;
    if (odomValid()) {
        z_cmd_   = std::clamp(fcu_odom_ptr->pose.pose.position.z, z_min_, z_max_);
        yaw_cmd_ = getCurrentYaw();
    }

    ROS_INFO("[%s]: Landing servo start. z_cmd=%.2f yaw=%.2f "
             "(tol=%.2fm stable=%.1fs descend=%.2fm/s freeze=%.2fm)",
             name().c_str(), z_cmd_, yaw_cmd_, align_tol_m_,
             align_stable_time_, descend_speed_, freeze_alt_);
    return NodeStatus::RUNNING;
}

NodeStatus VisualServoLand::onRunning() {
    ros::Time now = ros::Time::now();
    double dt = (now - last_tick_).toSec();
    last_tick_ = now;
    dt = std::clamp(dt, 0.001, 0.2);

    if (!odomValid()) {
        ROS_WARN_THROTTLE(1.0, "[%s]: No odometry yet, hovering.", name().c_str());
        return NodeStatus::RUNNING;
    }

    if ((now - start_time_).toSec() > timeout_) {
        ROS_ERROR("[%s]: Landing servo timeout (%.0fs), mission aborted.", name().c_str(), timeout_);
        return NodeStatus::FAILURE;
    }

    geometry_msgs::Point cur = fcu_odom_ptr->pose.pose.position;
    double z = cur.z;
    double h = std::max(z - ground_z_, 0.10);

    // ---------- 1. 读取检测结果（短暂丢帧沿用上一帧） ----------
    PixelTarget pt;
    bool detected = false;
    if (auto res = getInput<PixelTarget>("pixel_target")) {
        const PixelTarget& t = res.value();
        if (t.is_detected && t.width > 1.0 && t.height > 1.0) {
            pt = t;
            detected = true;
        }
    }

    bool fresh = false;
    if (detected) {
        last_target_ = pt;
        last_seen_ = now;
        has_seen_ = true;
        fresh = true;
        // 朝向角也一起缓存：丢帧时黑板里的 marker_angle 会被写成 0，不能直接用
        if (auto ang = getInput<double>("marker_angle")) {
            last_angle_ = ang.value();
        }
    } else if (has_seen_ && (now - last_seen_).toSec() <= data_hold_) {
        // 检测器在这个尺度上会断续丢帧，0.4s 内沿用上一帧，避免对准计时被清零
        pt = last_target_;
        fresh = true;
    }

    // ---------- 2. 真正丢失 ----------
    if (!fresh) {
        double lost_sec = has_seen_ ? (now - last_seen_).toSec() : 1e9;

        // 近地保护：已经在二维码上方、且高度很低时，贴近地面这一小段本来就看不清
        // （机身阴影会盖住标记），此时再悬停等待只会让飞机"犹豫不决"，
        // 直接交给 Land 用 AUTO.LAND 完成最后半米。
        if (has_seen_ && z <= ground_z_ + lost_handover_alt_ &&
            last_off_norm_ <= align_tol_m_ * 1.5) {
            ROS_INFO("[%s]: Marker lost at low altitude (z=%.2f, last_off=%.3fm), "
                     "already above the marker -> hand over to Land.",
                     name().c_str(), z, last_off_norm_);
            return NodeStatus::SUCCESS;
        }

        descending_  = false;
        stable_time_ = 0.0;

        double vz_hold = std::clamp(k_p_z_ * (z_cmd_ - z), -max_vz_, max_vz_);

        if (lost_sec > search_delay_) {
            // 左右小幅摆头搜索（绕丢失时的机头方向摆动），而不是原地整圈打转
            if (!searching_) {
                searching_ = true;
                search_t0_ = now;
                search_lock_yaw_ = yaw_cmd_;
            }
            double t = (now - search_t0_).toSec();
            yaw_cmd_ = normalizeYaw(search_lock_yaw_ +
                                    search_amplitude_ * std::sin(search_yaw_rate_ * t));
            ROS_WARN_THROTTLE(2.0, "[%s]: Marker lost %.1fs, hovering & sweeping (yaw=%.2f).",
                              name().c_str(), lost_sec, yaw_cmd_);
        } else {
            ROS_WARN_THROTTLE(2.0, "[%s]: Marker lost, hovering at z=%.2f (descent paused).",
                              name().c_str(), z);
        }

        publishVelocityWithYaw(0.0, 0.0, vz_hold, yaw_cmd_);
        return NodeStatus::RUNNING;
    }

    searching_ = false;

    // ---------- 3. 像素偏差 -> 机体系水平偏差（单位：米） ----------
    double err_u = pt.center_x - cx_;
    double err_v = pt.center_y - cy_;

    double off_right = err_u * h / fx_;            // 图像右
    double off_down  = err_v * h / fy_;            // 图像下
    double off_fwd   = sign_body_x_ * off_down;    // 机体前
    double off_left  = sign_body_y_ * off_right;   // 机体左

    double off_norm = std::hypot(off_fwd, off_left);
    if (off_norm > max_offset_ && off_norm > 1e-6) {
        double s = max_offset_ / off_norm;
        off_fwd  *= s;
        off_left *= s;
        off_norm  = max_offset_;
    }
    last_off_norm_ = off_norm;

    bool centered = (off_norm <= align_tol_m_);

    // ---------- 4. 对准 -> 上锁开始下降 ----------
    if (!descending_) {
        if (centered) {
            stable_time_ += dt;
        } else {
            stable_time_ = 0.0;
        }
        if (stable_time_ >= align_stable_time_) {
            descending_ = true;
            ROS_INFO("[%s]: Aligned (off=%.3fm), begin descent from z=%.2f.",
                     name().c_str(), off_norm, z);
        }
    }
    if (descending_) {
        z_cmd_ = std::max(z_cmd_ - descend_speed_ * dt, z_min_);
    }
    z_cmd_ = std::clamp(z_cmd_, z_min_, z_max_);

    // ---------- 5. 水平速度控制（限幅；低空只垂直下降） ----------
    double vx_b = 0.0, vy_b = 0.0;
    if (z > ground_z_ + freeze_alt_) {
        vx_b = std::clamp(k_p_xy_ * off_fwd,  -max_horizontal_speed_, max_horizontal_speed_);
        vy_b = std::clamp(k_p_xy_ * off_left, -max_horizontal_speed_, max_horizontal_speed_);
    }

    // 高度 P 控制：跟上 z_cmd_
    double vz_cmd = std::clamp(k_p_z_ * (z_cmd_ - z), -max_vz_, max_vz_);
    if (z_cmd_ <= z_min_ + 1e-3 && z <= z_min_ + 0.15) {
        vz_cmd = std::clamp(vz_cmd, -0.10, max_vz_);
    }

    // ---------- 6. 用二维码朝向修正机头 ----------
    // 下视相机 + 机头朝上的安装方式下，标记在图像里的朝向角 θ 与机头 yaw 是
    // 同向变化的（dθ/dyaw = +1），所以想让 θ→0 就要把 yaw 往 -θ 方向转。
    // 只在已经水平对准时才修正，并且限制最大修正量，避免初始朝向差很多时原地打转。
    if (yaw_align_ && centered && off_norm <= align_tol_m_ * 2.0) {
        double err_yaw = normalizeYaw(last_angle_);
        if (std::abs(err_yaw) > yaw_tol_ &&
            std::abs(err_yaw) < yaw_max_correction_) {
            double step = std::clamp(-k_yaw_align_ * err_yaw,
                                     -max_yaw_rate_ * dt, max_yaw_rate_ * dt);
            yaw_cmd_ = normalizeYaw(yaw_cmd_ + step);
        }
    }

    publishVelocityWithYaw(vx_b, vy_b, vz_cmd, yaw_cmd_);

    // 姿态写进日志，方便判断"低空丢失"是不是机身倾斜/阴影造成的
    const auto& qq = fcu_odom_ptr->pose.pose.orientation;
    double roll_deg = 57.29578 * std::atan2(2.0 * (qq.w * qq.x + qq.y * qq.z),
                                            1.0 - 2.0 * (qq.x * qq.x + qq.y * qq.y));
    double pitch_deg = 57.29578 * std::asin(std::clamp(2.0 * (qq.w * qq.y - qq.z * qq.x), -1.0, 1.0));

    ROS_INFO_THROTTLE(0.5,
        "[%s]: pix(%.0f,%.0f) err(%.0f,%.0f)px -> body(%.2f,%.2f)m "
        "vx=%.2f vy=%.2f vz=%.2f z=%.2f/%.2f xy=(%.2f,%.2f) rp=(%.0f,%.0f)deg %s",
        name().c_str(), pt.center_x, pt.center_y, err_u, err_v,
        off_fwd, off_left, vx_b, vy_b, vz_cmd, z, z_cmd_, cur.x, cur.y,
        roll_deg, pitch_deg, descending_ ? "DESCENDING" : "aligning");

    // ---------- 7. 到达最低高度 -> 交给 Land ----------
    if (z_cmd_ <= z_min_ + 1e-3 && z <= z_min_ + 0.15) {
        ROS_INFO("[%s]: Reached landing altitude (z=%.2f, off=%.3fm), handing over to Land.",
                 name().c_str(), z, off_norm);
        return NodeStatus::SUCCESS;
    }

    return NodeStatus::RUNNING;
}

double VisualServoLand::getCurrentYaw() const {
    if (!odomValid()) return 0.0;
    const auto& q = fcu_odom_ptr->pose.pose.orientation;
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

double VisualServoLand::normalizeYaw(double yaw) const {
    while (yaw > M_PI)  yaw -= 2.0 * M_PI;
    while (yaw < -M_PI) yaw += 2.0 * M_PI;
    return yaw;
}

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<VisualServoLand>("VisualServoLand");
}
