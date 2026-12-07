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

namespace board_recognizer {

    DetectorResult BoardDetector::detector(cv::Mat inputImage, const cv::Mat& K, const cv::Mat& D)
    {
        DetectorResult frameResult;

        cv::aruco::detectMarkers(inputImage, dict_, frameResult.markerCorners, frameResult.markerIDs,
            detectorParams, frameResult.rejectedCandidates);

        int thispolateCornersCharuco = 0;

        if (frameResult.markerIDs.size() > 0) {
            thispolateCornersCharuco = cv::aruco::interpolateCornersCharuco(
                frameResult.markerCorners, frameResult.markerIDs, inputImage, board_, frameResult.charucoCorner,
                frameResult.charucoID, K, D);  //解算charuco角点，拿到
        }

        if (frameResult.charucoID.size() > 0) {
            frameResult.valid = cv::aruco::estimatePoseCharucoBoard(frameResult.charucoCorner, frameResult.charucoID, board_, K, D,
                frameResult.rvec, frameResult.tvec);   //解算位姿，拿到charucoCorner和charucoID
        }

        if (frameResult.valid) {
            cv::Vec3d origin(boardcentreX, boardcentreY, 0);
            frameResult.tvec = changeOrigin(frameResult.rvec, frameResult.tvec, origin);
        }

        return frameResult;
    }


    cv::Vec3d BoardDetector::changeOrigin(const cv::Vec3d& input_rvec, const cv::Vec3d& input_tvec, const cv::Vec3d& Origin)
    {
        cv::Matx33d R;
        cv::Rodrigues(input_rvec, R);

        return R * Origin + input_tvec;
    }
}