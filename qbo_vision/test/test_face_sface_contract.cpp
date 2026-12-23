#include "face_sface_contract.hpp"
#include <cassert>
#include <iostream>
#include <limits>

int main()
{
    using namespace qbo_vision;
    assert(!valid_sface_crop(cv::Mat{}));
    assert(!valid_sface_crop(cv::Mat(112,112,CV_8UC1)));
    assert(!valid_sface_crop(cv::Mat(111,112,CV_8UC3)));
    assert(valid_sface_crop(cv::Mat(112,112,CV_8UC3)));
    assert(!valid_sface_embedding(cv::Mat{}));
    assert(!valid_sface_embedding(cv::Mat::ones(128,1,CV_32F)));
    assert(!valid_sface_embedding(cv::Mat::ones(1,127,CV_32F)));
    assert(!valid_sface_embedding(cv::Mat::ones(1,128,CV_64F)));
    assert(!valid_sface_embedding(cv::Mat::zeros(1,128,CV_32F)));
    cv::Mat e=cv::Mat::ones(1,128,CV_32F);
    assert(valid_sface_embedding(e));
    e.at<float>(0,17)=std::numeric_limits<float>::quiet_NaN();
    assert(!valid_sface_embedding(e));
    e.at<float>(0,17)=std::numeric_limits<float>::infinity();
    assert(!valid_sface_embedding(e));
    std::cout << "PASS SFace crop and embedding matrix contract\n";
}
