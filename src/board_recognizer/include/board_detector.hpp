#pragma once

#include <opencv2/core.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <vector>


namespace board_recognizer {

struct BoardConfig  //板子参数
{
    int squares_x = 6;
    int squares_y = 6;
    double square_length_m = 0.15;
    double marker_length_m = 0.12;

};

struct DetectorResult  //处理后的结果
{
    std::vector<int> markerIDs;
    std::vector<std::vector<cv::Point2f>> markerCorners, rejectedCandidates;
    std::vector<int> charucoID;
    std::vector<cv::Point2f> charucoCorner;
    cv::Vec3d rvec, tvec;
    bool valid = false;
};

/*
BoardDetector职责为将从相机传进来的图片
处理出ID, 边框，X、Y、Z 轴
*/
class BoardDetector {
public:
    BoardDetector() = default;
    ~BoardDetector() = default;
    DetectorResult detector(cv::Mat inputImage, const cv::Mat& K, const cv::Mat& D);     //负责进行识别解算
    cv::Vec3d changeOrigin(const cv::Vec3d& input_rvec, const cv::Vec3d& input_tvec, const cv::Vec3d& Origin);
private:
    BoardConfig config;
    cv::Ptr<cv::aruco::Dictionary> dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::Ptr<cv::aruco::CharucoBoard> board_ = cv::aruco::CharucoBoard::create(config.squares_x, config.squares_y, config.square_length_m, config.marker_length_m, dict_);
    cv::Ptr<cv::aruco::DetectorParameters> detectorParams = cv::aruco::DetectorParameters::create();

    const double boardcentreX = config.squares_x * config.square_length_m / 2;
    const double boardcentreY = config.squares_y * config.square_length_m / 2;

};


}