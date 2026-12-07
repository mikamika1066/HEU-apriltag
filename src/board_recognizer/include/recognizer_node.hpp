#pragma once

#include <opencv2/core.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interfaces/msg/board_observation.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "board_detector.hpp"
#include <vector>



namespace board_recognizer {


class DetectorNode : public rclcpp::Node {
public:
    DetectorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    void onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg);
    void INFOsubscribe(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
    geometry_msgs::msg::PoseStamped publishPose(const sensor_msgs::msg::Image::ConstSharedPtr msg, cv::Vec3d tvec, cv::Vec3d rvec, bool islegal);
    void publishImage(cv::Mat inputImage, const std_msgs::msg::Header& header);
    double publishStatus(const DetectorResult& result, const rclcpp::Time& time, bool stale);
    tf2::Quaternion toQuater(cv::Vec3d rvec);
    void stalemonitor();
    cv::Mat draw(cv::Mat image, const DetectorResult& frameResult, const double pose_age);

private:
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr Image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr INFO_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr Pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr Image_pub_;
    rclcpp::Publisher<interfaces::msg::BoardObservation>::SharedPtr Status_pub_;
    rclcpp::TimerBase::SharedPtr stale_timer_;

    bool have_info_ = false;
    unsigned int info_width_ = 0, info_height_ = 0;
    cv::Mat K_, D_;

    bool has_successful_pose = false;
    rclcpp::Time last_image_time_{0, 0, RCL_ROS_TIME};
    geometry_msgs::msg::PoseStamped last_pose_;  //保留上一次有效位姿


    board_recognizer::BoardDetector detector_;
};

}