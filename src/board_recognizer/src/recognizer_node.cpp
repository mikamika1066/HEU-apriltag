#include "recognizer_node.hpp"
#include "board_detector.hpp"
#include "interfaces/msg/board_observation.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <iostream>
#include <sstream>
#include <vector>
#include <chrono>


namespace board_recognizer {

    DetectorNode::DetectorNode(const rclcpp::NodeOptions &options) : Node("board_recognizer", options)
    {
        auto qos = rclcpp::SensorDataQoS().keep_last(1);

        Image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/front/capture", qos,
            [this](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
                this->onImage(msg);
            });

        INFO_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/front/camera_info", qos,
            [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
                this->INFOsubscribe(msg);
            });

        Pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/recognition/board_pose", 10);
            RCLCPP_INFO(get_logger(), "subscribed: /camera/front/capture, /camera/front/camera_info");

        Image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
            "/recognition/debug_image", 10);

        Status_pub_ = this->create_publisher<interfaces::msg::BoardObservation>(
            "/recognition/board_status", 10);

        stale_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() {
                this->stalemonitor();
            });
    }


    void DetectorNode::INFOsubscribe(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
    {
        if (msg->width == 0 || msg->height == 0) {
            return;
        }

        K_ = cv::Mat(3, 3, CV_64F);
        std::copy(msg->k.begin(), msg->k.end(), K_.begin<double>());

        if (msg->d.empty()) {
            D_ = cv::Mat();
        } else {
            D_ = cv::Mat(1, static_cast<int>(msg->d.size()), CV_64F);
            std::copy(msg->d.begin(), msg->d.end(), D_.begin<double>());
        }

        info_width_ = msg->width;
        info_height_ = msg->height;
        have_info_ = true;

    }


    void DetectorNode::onImage(const sensor_msgs::msg::Image::ConstSharedPtr msg)
    {

        if (!have_info_ || msg->width != info_width_ || msg->height != info_height_) {
            return;
        }

        cv::Mat inputImage;
        /*
        将ROS2节点传来的图片转为opencv能处理的
        Mat矩阵
        */
        try {
            inputImage = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8)->image;
            last_image_time_ = this->now();
        } catch (const cv_bridge::Exception &e) {
            RCLCPP_ERROR(this->get_logger(), "Error converting image: %s", e.what());
            return;
        }

        board_recognizer::DetectorResult frameResult = detector_.detector(inputImage, K_, D_);  //1.解算

        bool islegal = frameResult.valid;
        auto pose = publishPose(msg, frameResult.tvec, frameResult.rvec, islegal);                   //2.发布位姿
        if (frameResult.valid) {
            has_successful_pose = true;                                                              //3.如果解算成功，标记为已有成功的帧
            last_pose_ = pose;
        }

        double pose_age = publishStatus(frameResult, msg->header.stamp, false);                      //4.发布状态
        cv::Mat drawnImage = draw(inputImage, frameResult, pose_age);                                //5.绘制图像
        publishImage(drawnImage, msg->header);                                                       //6.发布图像

    }


    geometry_msgs::msg::PoseStamped DetectorNode::publishPose(const sensor_msgs::msg::Image::ConstSharedPtr msg,
        cv::Vec3d tvec, cv::Vec3d rvec, bool islegal)
    {
        geometry_msgs::msg::PoseStamped publishedPose;
        publishedPose.header = msg->header;

        publishedPose.pose.position.x = tvec[0];
        publishedPose.pose.position.y = tvec[1];
        publishedPose.pose.position.z = tvec[2];

        tf2::Quaternion q = toQuater(rvec);
        publishedPose.pose.orientation.x = q.x();
        publishedPose.pose.orientation.y = q.y();
        publishedPose.pose.orientation.z = q.z();
        publishedPose.pose.orientation.w = q.w();

        if (islegal) {
            Pose_pub_->publish(publishedPose);
        }
        return publishedPose;
    }


    void DetectorNode::publishImage(cv::Mat inputImage, const std_msgs::msg::Header& header)
    {
        auto publishImage = cv_bridge::CvImage(header,
                sensor_msgs::image_encodings::BGR8, inputImage).toImageMsg();
        Image_pub_->publish(*publishImage);
    }


    double DetectorNode::publishStatus(const DetectorResult& result, const rclcpp::Time& time, bool stale)
    {
        interfaces::msg::BoardObservation obs;

        obs.header.stamp = time;
        obs.header.frame_id = "camera_frame";

        obs.tag_ids.assign(result.markerIDs.begin(), result.markerIDs.end());
        obs.pose_valid = result.valid;
        obs.has_last_pose = has_successful_pose;
        obs.input_stale = stale;

        if (obs.has_last_pose) {
            obs.last_pose = last_pose_.pose;
            obs.last_pose_stamp = last_pose_.header.stamp;

            obs.pose_age_sec = (this->now() - rclcpp::Time(last_pose_.header.stamp)).seconds();

        } else {
            obs.pose_age_sec = -1;
        }

        Status_pub_->publish(obs);

        return obs.pose_age_sec;

    }


    void DetectorNode::stalemonitor()
    {
        if (this->now() - last_image_time_ > rclcpp::Duration(0, 500000000)) {
            double pose_age = publishStatus({}, this->now(), true);
        }
    }


    tf2::Quaternion DetectorNode::toQuater(cv::Vec3d rvec)
    {
        cv::Mat R;
        cv::Rodrigues(rvec, R);
        tf2::Matrix3x3 QuaMat(  R.at<double>(0, 0), R.at<double>(0, 1), R.at<double>(0, 2),
                                R.at<double>(1, 0), R.at<double>(1, 1), R.at<double>(1, 2),
                                R.at<double>(2, 0), R.at<double>(2, 1), R.at<double>(2, 2));
        tf2::Quaternion q;
        QuaMat.getRotation(q);
        return q;
    }


    cv::Mat DetectorNode::draw(cv::Mat image, const DetectorResult& frameResult, const double pose_age)
    {
        cv::Mat ImageCopy;
        image.copyTo(ImageCopy);

        std::vector<cv::Point3f> originloc = { cv::Point3f(0, 0, 0) };
        std::vector<cv::Point2f> cast;

        cv::projectPoints(originloc, frameResult.rvec, frameResult.tvec, K_, D_, cast);  //得到板子中心在像素图上的坐标，用于画原点

        std::ostringstream oss, oss_stale;
        oss << "CENTRE: (" << frameResult.tvec[0] << "," << frameResult.tvec[1] << "," << frameResult.tvec[2] << ")";

        if (frameResult.valid) {
            cv::drawFrameAxes(ImageCopy, K_, D_, frameResult.rvec, frameResult.tvec, 0.15, 2);
            cv::putText(ImageCopy,
                        oss.str(),
                        cv::Point2f(30, 60),
                        cv::FONT_HERSHEY_PLAIN,
                        2,
                        cv::Scalar(0),
                        2, cv::LINE_AA);
            cv::circle(ImageCopy,
                        cv::Point2f(cast[0].x, cast[0].y),
                        3,
                        cv::Scalar(0, 255, 255), -1);
        } else {
            int baseline = 0;
            oss_stale << "STALE  " << pose_age << "s";
            cv::Size textSize = cv::getTextSize(oss_stale.str(), cv::FONT_HERSHEY_PLAIN, 2, 3, &baseline);
            cv::Point org(ImageCopy.cols - 20 -textSize.width, 20 + textSize.height);
            cv::putText(ImageCopy,
                        oss_stale.str(),
                        org,
                        cv::FONT_HERSHEY_PLAIN,
                        3,
                        cv::Scalar(0, 255, 0),
                        2, cv::LINE_AA);
        }

        if (!frameResult.markerIDs.empty() && !frameResult.markerCorners.empty()) {
            cv::aruco::drawDetectedMarkers(ImageCopy, frameResult.markerCorners, frameResult.markerIDs);
        }

        if (!frameResult.charucoCorner.empty() && !frameResult.charucoID.empty()) {
            cv::aruco::drawDetectedCornersCharuco(ImageCopy, frameResult.charucoCorner, frameResult.charucoID);
        }

        return ImageCopy;

    }

}