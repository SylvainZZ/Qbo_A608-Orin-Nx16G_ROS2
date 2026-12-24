#ifndef QBO_FACE_SFACE_CONTRACT_HPP
#define QBO_FACE_SFACE_CONTRACT_HPP
#include "face_embedding_contract.hpp"
#include <opencv2/core.hpp>

namespace qbo_vision {
inline bool valid_sface_crop(const cv::Mat &crop)
{
    return crop.dims==2 && crop.rows==112 && crop.cols==112 && crop.type()==CV_8UC3;
}
inline bool valid_sface_embedding(const cv::Mat &m)
{
    return m.dims==2 && m.rows==1 && m.cols==static_cast<int>(embedding_dimensions) &&
        m.type()==CV_32F && m.isContinuous() &&
        valid_embedding_values(m.ptr<float>(), embedding_dimensions);
}
}
#endif
