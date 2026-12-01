// ROS 2 node of the COLMAP-SLAM visual odometry (module 1).
//
// The odometry itself is cslam::OdometryModule from the C++ code (../../c++),
// linked from the C++ build folder: this node only converts ROS messages to
// images, calls OdometryModule::process() and publishes the results.
//
// Mono when rig_file is empty (one topic, image0), stereo otherwise (image0 and
// image1, synchronized by timestamp).
//
// Subscribes:  image0, image1 (sensor_msgs/Image; remap them in the launch file)
// Publishes:   ~/odometry   nav_msgs/Odometry, pose of cam0 in world_frame
//              ~/path       nav_msgs/Path, all poses
//              ~/keyframes  geometry_msgs/PoseArray, keyframe poses
//              TF world_frame -> camera_frame (publish_tf)
// world_frame is the cam0 frame of the first image (optical convention: x right,
// y down, z forward), in metres for stereo and arbitrary units for mono.
#include <atomic>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "cslam/channel.h"
#include "cslam/io.h"
#include "cslam/odometry/odometry_module.h"

namespace {

using sensor_msgs::msg::Image;
using ExactPolicy = message_filters::sync_policies::ExactTime<Image, Image>;
using ApproxPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;

// One frame waiting for the odometry: images (8-bit, as received) and stamp.
struct FrameInput {
    cv_bridge::CvImageConstPtr img0, img1;  // img1 null in mono
    builtin_interfaces::msg::Time stamp;
};

geometry_msgs::msg::Pose toPose(const cv::Matx44d& T) {
    const cv::Vec4d q = cslam::rotationToQuaternion(T);  // w, x, y, z
    geometry_msgs::msg::Pose p;
    p.position.x = T(0, 3);
    p.position.y = T(1, 3);
    p.position.z = T(2, 3);
    p.orientation.w = q[0];
    p.orientation.x = q[1];
    p.orientation.y = q[2];
    p.orientation.z = q[3];
    return p;
}

// Frame name for the odometry and the trajectory file: the stamp in
// nanoseconds, as the EuRoC image file names.
std::string stampName(const builtin_interfaces::msg::Time& t) {
    return std::to_string(static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec);
}

}  // namespace

class OdometryNode : public rclcpp::Node {
public:
    OdometryNode() : Node("cslam_odometry") {
        // ------------------------------------------------- odometry options --
        cslam::OdometryOptions o;  // dataset_dir empty: streaming
        o.calibration_file = declare_parameter<std::string>("calibration_file", "");
        o.rig_file = declare_parameter<std::string>("rig_file", "");
        o.scale = declare_parameter("scale", o.scale);
        o.pnp = declare_parameter("pnp", o.pnp);
        o.detector = declare_parameter("detector", o.detector);
        o.num_features = static_cast<int>(declare_parameter("num_features", o.num_features));
        o.models_dir = declare_parameter("models_dir", o.models_dir);
        o.feature_device = declare_parameter("feature_device", o.feature_device);
        o.geometric_check = declare_parameter("geometric_check", o.geometric_check);
        o.parallel_cameras = declare_parameter("parallel_cameras", o.parallel_cameras);
        o.opencv_threads = declare_parameter("opencv_threads", o.opencv_threads);
        o.kf_min_translation = declare_parameter("kf_min_translation", o.kf_min_translation);
        o.kf_min_rotation_deg = declare_parameter("kf_min_rotation_deg", o.kf_min_rotation_deg);
        o.kf_max_frame_gap = static_cast<int>(declare_parameter("kf_max_frame_gap", o.kf_max_frame_gap));
        o.motion_check = declare_parameter("motion_check", o.motion_check);
        o.cv_max_rotation_deg = declare_parameter("cv_max_rotation_deg", o.cv_max_rotation_deg);
        o.cv_max_translation = declare_parameter("cv_max_translation", o.cv_max_translation);
        if (o.calibration_file.empty()) {
            throw std::runtime_error("Parameter calibration_file is required");
        }

        // ----------------------------------------------------- ROS options --
        world_frame_ = declare_parameter<std::string>("world_frame", "odom");
        camera_frame_ = declare_parameter<std::string>("camera_frame", "cam0");
        publish_tf_ = declare_parameter("publish_tf", true);
        max_queue_ = static_cast<std::size_t>(declare_parameter("max_queue", 100));
        output_dir_ = declare_parameter<std::string>("output_dir", "");
        const bool approximate_sync = declare_parameter("approximate_sync", false);
        const bool best_effort = declare_parameter("best_effort", true);
        const int sync_queue = static_cast<int>(declare_parameter("sync_queue", 10));

        odometry_ = std::make_unique<cslam::OdometryModule>(o);
        mono_ = odometry_->isMono();
        RCLCPP_INFO(get_logger(), "COLMAP-SLAM odometry: %s, %s features: %d, calibration: %s%s%s",
                    mono_ ? "mono (arbitrary scale)" : "stereo", o.detector.c_str(),
                    o.num_features, o.calibration_file.c_str(), mono_ ? "" : ", rig: ",
                    mono_ ? "" : o.rig_file.c_str());

        if (!output_dir_.empty()) {
            std::filesystem::create_directories(output_dir_);
            trajectory_.emplace((std::filesystem::path(output_dir_) / "trajectory.txt").string());
            keyframe_names_.open(std::filesystem::path(output_dir_) / "keyframes.txt");
        }

        // ------------------------------------------------------ publishers --
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odometry", 10);
        path_pub_ = create_publisher<nav_msgs::msg::Path>("~/path", rclcpp::QoS(1).transient_local());
        kf_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("~/keyframes",
                                                                  rclcpp::QoS(1).transient_local());
        if (publish_tf_) tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        path_.header.frame_id = world_frame_;
        keyframes_.header.frame_id = world_frame_;

        // ---------------------------------------------------- subscriptions --
        // Best effort (default) works with both camera drivers and ros2 bag play.
        rmw_qos_profile_t qos = rmw_qos_profile_sensor_data;
        qos.depth = 10;
        if (!best_effort) qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
        if (mono_) {
            mono_sub_ = create_subscription<Image>(
                "image0", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(qos), qos),
                [this](Image::ConstSharedPtr msg) { enqueue(msg, nullptr); });
        } else {
            sub0_.subscribe(this, "image0", qos);
            sub1_.subscribe(this, "image1", qos);
            if (approximate_sync) {
                approx_sync_ = std::make_unique<message_filters::Synchronizer<ApproxPolicy>>(
                    ApproxPolicy(sync_queue), sub0_, sub1_);
                approx_sync_->registerCallback(&OdometryNode::onStereo, this);
            } else {
                exact_sync_ = std::make_unique<message_filters::Synchronizer<ExactPolicy>>(
                    ExactPolicy(sync_queue), sub0_, sub1_);
                exact_sync_->registerCallback(&OdometryNode::onStereo, this);
            }
        }
        RCLCPP_INFO(get_logger(), "Waiting for images on %s%s%s", sub_topic("image0").c_str(),
                    mono_ ? "" : " and ", mono_ ? "" : sub_topic("image1").c_str());

        worker_ = std::thread([this] { work(); });
    }

    ~OdometryNode() override {
        stopping_ = true;  // frames still queued are not processed
        queue_.close();
        if (worker_.joinable()) worker_.join();
        RCLCPP_INFO(get_logger(), "%zu frames processed, %zu dropped", processed_, dropped_.load());
        if (processed_ > 0) odometry_->printTimings();
    }

private:
    std::string sub_topic(const std::string& name) {
        return get_node_topics_interface()->resolve_topic_name(name);
    }

    void onStereo(const Image::ConstSharedPtr& msg0, const Image::ConstSharedPtr& msg1) {
        enqueue(msg0, msg1);
    }

    // ROS callbacks: convert and queue, never block (the odometry runs on worker_).
    void enqueue(const Image::ConstSharedPtr& msg0, const Image::ConstSharedPtr& msg1) {
        if (queue_.size() >= max_queue_) {
            ++dropped_;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Odometry slower than the images: frame dropped (%zu so far). "
                                 "Play bags slower (rate:=0.5) or raise max_queue.",
                                 dropped_.load());
            return;
        }
        FrameInput in;
        try {
            in.img0 = toCv(msg0);
            if (msg1) in.img1 = toCv(msg1);
        } catch (const std::exception& e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Image conversion: %s", e.what());
            return;
        }
        in.stamp = msg0->header.stamp;
        queue_.push(std::move(in));
    }

    // 8-bit images are passed as they are (gray, BGR, BGRA; colour is converted
    // to gray by the odometry); other encodings are converted to mono8.
    static cv_bridge::CvImageConstPtr toCv(const Image::ConstSharedPtr& msg) {
        const std::string& e = msg->encoding;
        if (e == "mono8" || e == "bgr8" || e == "bgra8") return cv_bridge::toCvShare(msg);
        return cv_bridge::toCvShare(msg, "mono8");
    }

    void work() {
        cslam::OdometryCallbacks callbacks;
        std::optional<builtin_interfaces::msg::Time> stamp;
        callbacks.on_keyframe = [&](cslam::KeyframePtr kf) {
            keyframes_.header.stamp = *stamp;
            keyframes_.poses.push_back(toPose(kf->T_world_cam));
            kf_pub_->publish(keyframes_);
            if (keyframe_names_.is_open()) keyframe_names_ << kf->name << '\n';
        };
        callbacks.on_frame = [&](const cslam::FrameResult& r) { publish(r, *stamp); };

        while (auto in = queue_.pop()) {
            if (stopping_) break;
            stamp = in->stamp;
            try {
                odometry_->process(in->img0->image, in->img1 ? in->img1->image : cv::Mat(),
                                   stampName(in->stamp), callbacks);
                ++processed_;
            } catch (const std::exception& e) {
                RCLCPP_ERROR(get_logger(), "Odometry: %s", e.what());
            }
        }
    }

    void publish(const cslam::FrameResult& r, const builtin_interfaces::msg::Time& stamp) {
        RCLCPP_DEBUG(get_logger(), "%s: %zu points, %d inliers (%s)%s", r.name.c_str(),
                     r.num_points, r.num_inliers, r.status.c_str(), r.is_keyframe ? " keyframe" : "");
        if (!r.pose_updated && r.frame_index > 0) {
            RCLCPP_WARN(get_logger(), "%s: pose not updated (%s)", r.name.c_str(), r.status.c_str());
        }
        const geometry_msgs::msg::Pose pose = toPose(r.T_world_cam);

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = world_frame_;
        odom.child_frame_id = camera_frame_;
        odom.pose.pose = pose;
        odom_pub_->publish(odom);

        geometry_msgs::msg::PoseStamped ps;
        ps.header = odom.header;
        ps.pose = pose;
        path_.header.stamp = stamp;
        path_.poses.push_back(ps);
        path_pub_->publish(path_);

        if (tf_) {
            geometry_msgs::msg::TransformStamped t;
            t.header = odom.header;
            t.child_frame_id = camera_frame_;
            t.transform.translation.x = pose.position.x;
            t.transform.translation.y = pose.position.y;
            t.transform.translation.z = pose.position.z;
            t.transform.rotation = pose.orientation;
            tf_->sendTransform(t);
        }
        if (trajectory_) trajectory_->write(r.name, r.T_world_cam);
    }

    std::unique_ptr<cslam::OdometryModule> odometry_;
    bool mono_ = true;
    std::string world_frame_, camera_frame_, output_dir_;
    bool publish_tf_ = true;
    std::size_t max_queue_ = 100;

    cslam::Channel<FrameInput> queue_;
    std::thread worker_;
    std::size_t processed_ = 0;  // worker thread only
    std::atomic<std::size_t> dropped_{0};
    std::atomic<bool> stopping_{false};

    rclcpp::Subscription<Image>::SharedPtr mono_sub_;
    message_filters::Subscriber<Image> sub0_, sub1_;
    std::unique_ptr<message_filters::Synchronizer<ExactPolicy>> exact_sync_;
    std::unique_ptr<message_filters::Synchronizer<ApproxPolicy>> approx_sync_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr kf_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    nav_msgs::msg::Path path_;                  // worker thread only
    geometry_msgs::msg::PoseArray keyframes_;  // worker thread only
    std::optional<cslam::TrajectoryWriter> trajectory_;
    std::ofstream keyframe_names_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int status = 0;
    try {
        auto node = std::make_shared<OdometryNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("cslam_odometry"), "%s", e.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
