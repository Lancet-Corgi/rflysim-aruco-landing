/******************************************************************************
 * @file       aruco_detector.cpp
 * @brief      ArUco 二维码检测行为树节点实现
 *
 * @details    关键点：
 *             1) 图像回调里只做 cv_bridge 转换，检测放在 onRunning 里，
 *                避免在回调线程里长时间阻塞；
 *             2) 用 minAreaRect 求中心/尺寸，比直接取外接矩形更稳（标记旋转时也对）；
 *             3) corner[0]->corner[1] 的方向给出标记在图像里的朝向角，供降落时修正航向；
 *             4) 整幅检测失败时，在上一帧目标位置附近裁剪并放大 3 倍再检测一次，
 *                极大减少小目标/远距离时的丢帧；
 *             5) 用「标记像素尺寸 + 真实尺寸」估算距离，可作为高度判断的交叉验证。
 ******************************************************************************/
#include "nodes/perception/aruco_detector.h"

#include <algorithm>
#include <cmath>

namespace {
// 裁剪放大的倍数（第二级检测）
constexpr double kRoiZoom = 3.0;
// 最近多久内看见过目标，才值得做第二级检测
constexpr double kRoiValidSec = 2.0;
}

ArucoDetector::ArucoDetector(const std::string& name, const NodeConfig& config)
    : DroneActionNode(name, config),
      has_new_image_(false),
      timeout_(20.0),
      continuous_(false),
      show_debug_(false),
      target_id_(-1),
      marker_size_(0.5),
      fx_(320.0),
      fy_(320.0),
      has_last_(false),
      last_cx_(0.0),
      last_cy_(0.0),
      last_size_(0.0) {
    auto nh = mct->getROSHandle();
    nh->param<double>("fx", fx_, 320.0);
    nh->param<double>("fy", fy_, 320.0);

    img_sub_ = nh->subscribe("/rflysim/sensor2/img_rgb", 1,
                             &ArucoDetector::imageCallback, this);

    aruco_dict_     = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    detector_params_ = cv::aruco::DetectorParameters::create();

    // 针对本场景调参：二维码在地面、1.8m 高时只有 40 来个像素，
    // 默认参数下会断续丢帧，所以放宽尺寸/多边形拟合阈值，并打开亚像素角点细化，
    // 让中心点更稳（对角准很重要）。
    detector_params_->minMarkerPerimeterRate      = 0.02;  // 默认 0.03，允许更小的标记
    detector_params_->maxMarkerPerimeterRate      = 4.0;
    detector_params_->polygonalApproxAccuracyRate = 0.05;  // 默认 0.03，放宽
    detector_params_->adaptiveThreshWinSizeMax    = 53;    // 默认 23，光照不均时更稳
    detector_params_->cornerRefinementMethod      = cv::aruco::CORNER_REFINE_SUBPIX;
    detector_params_->cornerRefinementWinSize     = 5;
}

PortsList ArucoDetector::providedPorts() {
    return {
        InputPort<double>("timeout", 20.0, "检测超时时间(秒)，<=0 表示不限时"),
        InputPort<bool>("continuous", false, "true=持续输出并常驻RUNNING"),
        InputPort<bool>("show_debug", false, "是否弹出OpenCV检测窗口"),
        InputPort<int>("target_id", -1, "只接受该ArUco ID，-1表示任意"),
        InputPort<double>("marker_size", 0.5, "标记真实边长(米)，仅用于估算距离"),

        OutputPort<int>("aruco_id", "本次检测到的 ArUco ID（未检测到为 -1）"),
        OutputPort<PixelTarget>("pixel_target", "二维码像素目标(中心+尺寸)"),
        OutputPort<double>("marker_angle", "二维码在图像中的朝向角(rad)"),
        OutputPort<double>("distance", "由标记像素尺寸估算的距离(米)")
    };
}

void ArucoDetector::imageCallback(const sensor_msgs::Image::ConstPtr& msg) {
    try {
        cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
        last_image_ = cv_ptr->image;
        has_new_image_ = true;
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("[%s]: cv_bridge exception: %s", name().c_str(), e.what());
    }
}

bool ArucoDetector::detectOnce(const cv::Mat& img, double scale,
                               double ox, double oy, ArucoHit& hit) {
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(img, aruco_dict_, corners, ids, detector_params_);

    if (ids.empty()) return false;

    // 选目标：优先 target_id_，否则取画面里最大的那个
    int best = -1;
    double best_area = -1.0;
    for (size_t i = 0; i < ids.size(); ++i) {
        if (target_id_ >= 0 && ids[i] != target_id_) continue;
        cv::RotatedRect rr = cv::minAreaRect(corners[i]);
        double area = static_cast<double>(rr.size.width) * rr.size.height;
        if (area > best_area) {
            best_area = area;
            best = static_cast<int>(i);
        }
    }
    if (best < 0) return false;

    const auto& corner = corners[best];
    cv::RotatedRect rr = cv::minAreaRect(corner);

    // 坐标换算回原图
    hit.found  = true;
    hit.id     = ids[best];
    hit.cx     = ox + rr.center.x / scale;
    hit.cy     = oy + rr.center.y / scale;
    hit.width  = rr.size.width / scale;
    hit.height = rr.size.height / scale;

    // 标记朝向：corner[0] -> corner[1]（ArUco 的角点顺序是固定的）
    hit.angle = std::atan2(corner[1].y - corner[0].y, corner[1].x - corner[0].x);
    while (hit.angle > M_PI)  hit.angle -= 2.0 * M_PI;
    while (hit.angle < -M_PI) hit.angle += 2.0 * M_PI;

    return true;
}

void ArucoDetector::publishResult(bool detected, int id,
                                  double cx, double cy, double w, double h,
                                  double angle, double distance) {
    PixelTarget pt;
    pt.center_x = cx;
    pt.center_y = cy;
    pt.width = w;
    pt.height = h;
    pt.timestamp = ros::Time::now().toSec();
    pt.is_detected = detected;

    setOutput("pixel_target", pt);
    setOutput("aruco_id", detected ? id : -1);
    setOutput("marker_angle", angle);
    setOutput("distance", distance);
}

NodeStatus ArucoDetector::onStart() {
    auto rd = [this](const char* key, double def) {
        auto v = getInput<double>(key);
        return v ? v.value() : def;
    };
    auto rb = [this](const char* key, bool def) {
        auto v = getInput<bool>(key);
        return v ? v.value() : def;
    };
    auto ri = [this](const char* key, int def) {
        auto v = getInput<int>(key);
        return v ? v.value() : def;
    };

    timeout_      = rd("timeout", 20.0);
    continuous_   = rb("continuous", false);
    show_debug_   = rb("show_debug", false);
    target_id_    = ri("target_id", -1);
    marker_size_  = rd("marker_size", 0.5);

    // 先清空输出：防止沿用去程黑板里的旧 ID / 旧像素值
    publishResult(false, -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    has_new_image_ = false;
    has_last_      = false;
    last_size_     = 0.0;
    start_time_    = ros::Time::now();

    ROS_INFO("[%s]: ArUco detection started (continuous=%s, timeout=%.1fs, target_id=%d, marker=%.2fm)",
             name().c_str(), continuous_ ? "true" : "false", timeout_, target_id_, marker_size_);
    return NodeStatus::RUNNING;
}

NodeStatus ArucoDetector::onRunning() {
    double elapsed = (ros::Time::now() - start_time_).toSec();
    if (timeout_ > 0.0 && elapsed > timeout_) {
        ROS_WARN("[%s]: ArUco detection timeout (%.1fs)", name().c_str(), timeout_);
        return NodeStatus::FAILURE;
    }

    if (!has_new_image_) {
        return NodeStatus::RUNNING;
    }
    has_new_image_ = false;

    if (last_image_.empty()) {
        return NodeStatus::RUNNING;
    }

    // ---------- 第一级：整幅图检测 ----------
    // 统一先转灰度，后面几级复用，避免重复转换
    cv::Mat gray;
    if (last_image_.channels() == 3) {
        cv::cvtColor(last_image_, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = last_image_;
    }

    ArucoHit hit;
    bool found = detectOnce(gray, 1.0, 0.0, 0.0, hit);

    // ---------- 第二级：直方图均衡后再检测 ----------
    // 关键的一级：飞机贴近地面时，机身阴影会在二维码上投出亮度梯度，
    // 黑白格子被判错、位解码失败（实测在同一帧上做一次 equalizeHist 就能解出 ID）。
    if (!found) {
        cv::Mat eq;
        cv::equalizeHist(gray, eq);
        found = detectOnce(eq, 1.0, 0.0, 0.0, hit);
    }

    // ---------- 第三级：裁剪上一帧位置、放大 3 倍再检测 ----------
    if (!found && has_last_ &&
        (ros::Time::now() - last_hit_time_).toSec() < kRoiValidSec) {
        const int W = gray.cols;
        const int H = gray.rows;
        int half = std::max(80, static_cast<int>(last_size_ * 1.2));
        int x0 = std::max(0, std::min(W - 1, static_cast<int>(last_cx_) - half));
        int y0 = std::max(0, std::min(H - 1, static_cast<int>(last_cy_) - half));
        int x1 = std::max(0, std::min(W, static_cast<int>(last_cx_) + half));
        int y1 = std::max(0, std::min(H, static_cast<int>(last_cy_) + half));

        if (x1 - x0 > 32 && y1 - y0 > 32) {
            cv::Mat roi = gray(cv::Rect(x0, y0, x1 - x0, y1 - y0));
            cv::Mat big;
            cv::resize(roi, big, cv::Size(), kRoiZoom, kRoiZoom, cv::INTER_LINEAR);
            found = detectOnce(big, kRoiZoom, x0, y0, hit);
        }
    }

    if (!found) {
        if (continuous_) {
            publishResult(false, -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        }
        if (show_debug_) {
            cv::imshow("ArUco Camera Feed", gray);
            cv::waitKey(1);
        }
        return NodeStatus::RUNNING;
    }

    // 记住这次的位置，供第二级检测使用
    has_last_      = true;
    last_cx_       = hit.cx;
    last_cy_       = hit.cy;
    last_size_     = std::max(hit.width, hit.height);
    last_hit_time_ = ros::Time::now();

    double pixel_size = std::max(1.0, (hit.width + hit.height) * 0.5);
    double distance = marker_size_ * fx_ / pixel_size;   // 小孔成像近似

    publishResult(true, hit.id, hit.cx, hit.cy, hit.width, hit.height,
                  hit.angle, distance);

    if (show_debug_) {
        cv::Mat dbg = last_image_.clone();
        cv::circle(dbg, cv::Point(hit.cx, hit.cy), 5, cv::Scalar(0, 255, 0), -1);
        cv::putText(dbg, "ID " + std::to_string(hit.id),
                    cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    cv::Scalar(0, 255, 0), 2);
        cv::imshow("ArUco Camera Feed", dbg);
        cv::waitKey(1);
    }

    if (!continuous_) {
        ROS_INFO("[%s]: ================================", name().c_str());
        ROS_INFO("[%s]:   ARUCO ID DETECTED: %d  center:(%.1f,%.1f) size:%.1fx%.1f",
                 name().c_str(), hit.id, hit.cx, hit.cy, hit.width, hit.height);
        ROS_INFO("[%s]: ================================", name().c_str());

        std::string log_dir;
        auto nh = mct->getROSHandle();
        nh->param<std::string>("log_dir", log_dir, "/root/28com_ws/logs/default");
        std::string save_path = log_dir + "/aruco_id_" + std::to_string(hit.id) + ".jpg";
        cv::imwrite(save_path, last_image_);

        return NodeStatus::SUCCESS;
    }

    ROS_INFO_THROTTLE(1.0,
        "[%s]: Tracking ID:%d center:(%.1f,%.1f) size:%.1fx%.1f dist:%.2fm angle:%.2frad",
        name().c_str(), hit.id, hit.cx, hit.cy, hit.width, hit.height,
        distance, hit.angle);

    return NodeStatus::RUNNING;
}

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<ArucoDetector>("ArucoDetector");
}
