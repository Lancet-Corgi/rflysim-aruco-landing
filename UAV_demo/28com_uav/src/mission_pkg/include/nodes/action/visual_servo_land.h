/******************************************************************************
 * @file       visual_servo_land.h
 * @brief      二维码(ArUco)视觉伺服降落节点
 *
 * @details    使用下视相机 /rflysim/sensor2/img_rgb 上检测到的 ArUco 标记：
 *             1) 用「像素偏差 + 当前离地高度」换算成机体系下的水平误差(米)，
 *                再用速度控制把二维码拉回画面中心（水平速度限幅）；
 *             2) 水平误差连续小于 align_tol_m 并保持 align_stable_time 秒后，
 *                才「上锁」进入下降阶段（descending_ = true）；
 *             3) 一旦进入下降就连续下降到 min_altitude，不再逐帧重新判断，
 *                否则低空时二维码变大、像素抖动变大，会永远卡在"差一点对准"；
 *             4) 二维码真正丢失(超过 data_hold 秒)才解除下降锁、原地悬停，
 *                丢失超过 search_delay 秒后再原地缓慢转向重新搜索；
 *             5) 低于 freeze_alt 后只垂直下降、不再修正水平位置，避免贴地前追着像素跑；
 *             6) 到达 min_altitude 返回 SUCCESS，交给 Land 完成接地并确认解锁。
 *
 * @note       不要照搬 VisualServo（气球撞击）的冲刺参数：那套是前视相机、
 *             vx 前冲撞气球用的，直接拿来做降落会撞地或冲丢目标。
 ******************************************************************************/
#ifndef VISUAL_SERVO_LAND_H
#define VISUAL_SERVO_LAND_H

#include "base/drone_action_node.h"

class VisualServoLand : public DroneActionNode {
public:
    VisualServoLand(const std::string& name, const NodeConfig& config);

    static PortsList providedPorts();

    virtual NodeStatus onStart() override;
    virtual NodeStatus onRunning() override;

private:
    bool odomValid() const
    {
        return fcu_odom_ptr && fcu_odom_ptr->header.stamp != ros::Time(0);
    }
    double getCurrentYaw() const;
    double normalizeYaw(double yaw) const;

    // 相机内参（来自 full_competition.launch 的 fx/fy/cx/cy）
    double fx_, fy_, cx_, cy_;

    // 可调参数
    double ground_z_;            // 地面高度（默认 0）
    double align_tol_m_;         // 水平对准判据(米)：误差小于它算对准
    double align_stable_time_;   // 连续对准多久才允许开始下降(s)
    double data_hold_;           // 检测短暂丢帧时沿用的最长时间(s)
    double descend_speed_;       // 下降速度指令(m/s)
    double freeze_alt_;          // 低于该高度后只垂直下降(m)
    double max_horizontal_speed_;// 水平速度限幅(m/s)
    double max_vz_;              // 垂直速度限幅(m/s)
    double k_p_xy_;              // 水平误差(米) -> 速度 的比例增益(1/s)
    double k_p_z_;               // 高度误差 -> 垂直速度 的比例增益(1/s)
    double min_altitude_;        // 离地最低高度，到达后交给 Land
    double max_altitude_;        // 离地最高高度限幅
    double max_offset_;          // 单次用于修正的水平位移上限(m)
    double sign_body_x_;         // 图像 v 方向 -> 机体 x 的符号（方向跑反就改成 +1）
    double sign_body_y_;         // 图像 u 方向 -> 机体 y 的符号（方向跑反就改成 +1）
    double search_delay_;        // 丢失多久后开始转向搜索(s)
    double search_yaw_rate_;     // 搜索摆头角速度(rad/s)
    double search_amplitude_;    // 搜索摆头幅度(rad)
    double max_yaw_rate_;        // 航向修正最大角速度(rad/s)
    bool   yaw_align_;           // 是否用标记朝向修正航向
    double k_yaw_align_;         // 航向修正比例系数
    double yaw_tol_;             // 航向死区(rad)
    double yaw_max_correction_;  // 允许的最大航向修正量(rad)，防止大幅打转
    double lost_handover_alt_;   // 近地丢失目标时，低于该高度直接交给 Land
    double timeout_;             // 整个降落阶段超时(s)

    // 运行时状态
    ros::Time start_time_;
    ros::Time last_tick_;
    ros::Time last_seen_;
    bool   has_seen_;
    bool   descending_;          // 已经上锁进入下降阶段
    double stable_time_;         // 已连续对准的时间
    double z_cmd_;               // 期望高度（世界系 z）
    double yaw_cmd_;             // 期望航向（绝对 yaw）
    double z_min_, z_max_;       // 绝对高度限幅
    PixelTarget last_target_;    // 最近一帧有效检测，用于短暂丢帧时沿用
    double last_angle_;          // 最近一帧有效的标记朝向角
    double last_off_norm_;       // 最近一帧的水平偏差(米)

    // 丢失后的「摆头」搜索（左右小幅扫视，而不是原地整圈打转）
    bool      searching_;
    ros::Time search_t0_;
    double    search_lock_yaw_;  // 开始搜索时的机头方向，绕它摆动
};

#endif// VISUAL_SERVO_LAND_H
