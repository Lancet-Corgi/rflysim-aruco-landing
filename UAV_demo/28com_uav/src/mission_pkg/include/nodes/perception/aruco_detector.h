/******************************************************************************
 * @file       aruco_detector.h
 * @brief      ArUco 二维码检测行为树节点（支持持续输出像素目标）
 *
 * @details    订阅下视相机 /rflysim/sensor2/img_rgb，用 OpenCV ArUco 检测标记。
 *             - continuous=false：检测到一次就输出 ID 并返回 SUCCESS（去程用法）；
 *             - continuous=true ：每个新图像都刷新输出（ID / 像素中心 / 尺寸 /
 *               标记朝向角 / 由尺寸估算的距离），一直保持 RUNNING，
 *               供 VisualServoLand 做闭环视觉伺服（返航后降落用法）。
 *
 *             检测策略是「三级」的：
 *               第一级：整幅图直接检测（快）；
 *               第二级：直方图均衡后再检测。飞机贴近地面时机身阴影会在二维码上
 *                       投出亮度梯度，不做均衡会整帧解不出 ID；
 *               第三级：以上一帧的位置为中心裁一小块、放大 3 倍再检测，
 *                       对付"二维码只有 40 来个像素"的远距离情况。
 *             三级都失败才输出"无效"，实测能把降落过程中的丢帧压到很低。
 *
 * @note       每次 onStart 都会先把输出清成「无效」，避免黑板里留着去程的旧 ID，
 *             这样验收要求的「重新检测、不能沿用旧值」才算真正做到。
 ******************************************************************************/
#ifndef ARUCO_DETECTOR_H
#define ARUCO_DETECTOR_H

#include "base/drone_action_node.h"

#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>

// 一次检测的结果（坐标都换算回原图）
struct ArucoHit {
    bool   found{false};
    int    id{-1};
    double cx{0.0};
    double cy{0.0};
    double width{0.0};
    double height{0.0};
    double angle{0.0};
};

class ArucoDetector : public DroneActionNode {
public:
    ArucoDetector(const std::string& name, const NodeConfig& config);

    static PortsList providedPorts();

    virtual NodeStatus onStart() override;
    virtual NodeStatus onRunning() override;

private:
    void imageCallback(const sensor_msgs::Image::ConstPtr& msg);

    // 在一幅图上检测；scale/ox/oy 用于把裁剪放大图的坐标换算回原图
    bool detectOnce(const cv::Mat& img, double scale, double ox, double oy, ArucoHit& hit);

    // 把一次检测结果写进黑板（没检测到时写无效值）
    void publishResult(bool detected, int id,
                       double cx, double cy, double w, double h,
                       double angle, double distance);

    ros::Subscriber img_sub_;

    bool has_new_image_;
    cv::Mat last_image_;
    ros::Time start_time_;

    double timeout_;        // <=0 表示不限时
    bool   continuous_;     // 是否持续输出
    bool   show_debug_;     // 是否弹 OpenCV 图像窗口
    int    target_id_;      // 只认这个 ID，-1 表示任意
    double marker_size_;    // 标记真实边长(米)，仅用于估算距离
    double fx_, fy_;        // 相机内参

    // 第二级检测用的「上一次看到的位置」
    bool      has_last_;
    double    last_cx_, last_cy_, last_size_;
    ros::Time last_hit_time_;

    cv::Ptr<cv::aruco::Dictionary> aruco_dict_;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
};

#endif// ARUCO_DETECTOR_H
