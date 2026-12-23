#include "face_detection_stats.hpp"
#include <iostream>
#include <stdexcept>
using namespace qbo_vision;
int main()
{
    int checks=0;
    const auto check=[&](bool ok,const char* what) {
        ++checks; if(!ok) throw std::runtime_error(what);
    };
    DetectionStats search, recheck, local;
    search.begin(0);
    check(search.calls==1 && search.rows==0 && search.rejectedRows()==0,"empty is not a rejected row");
    recheck.begin(10);
    for(size_t i=0;i<detection_reject_names.size();++i)
        recheck.reject(static_cast<DetectionReject>(i));
    ++recheck.accepted;
    check(recheck.rows==recheck.accepted+recheck.rejectedRows(),"first-failure accounting");
    check(search.rejectedRows()==0 && local.calls==0,"scope independence");
    local.begin(3); local.reject(DetectionReject::Layout,3);
    check(local.rows==local.rejectedRows(),"malformed layout rows counted");
    check(rectReject("bounds")==DetectionReject::Bounds,"bounds reason");
    check(rectReject("aspect_ratio")==DetectionReject::AspectRatio,"aspect reason");
    check(rectReject("edge_margin")==DetectionReject::EdgeMargin,"margin reason");
    check(rectReject("distance")==DetectionReject::Distance,"distance reason");
    check(rectReject("")==DetectionReject::OtherGeometry,"unknown reason");
    check(detection_reject_names[static_cast<size_t>(DetectionReject::Landmarks)]=="landmarks","stable counter name");
    std::cout<<"PASS face detection stats: "<<checks<<" checks\n";
}
