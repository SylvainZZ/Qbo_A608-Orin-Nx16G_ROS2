#include "face_recognition_input.hpp"
#include <cassert>
#include <limits>
#include <iostream>

int main()
{
    using namespace qbo_vision;
    constexpr int64_t now = 1000000000;
    RecognitionImage i{now, "camera", "rgb8", 320, 240, 960, 230400};
    RecognitionFace f{now, "camera", 320, 240, 1, 1, 1, 3,
        100, 50, 100, 120, 150, 110, 120, 1.0, .9, .9,
        {125,85,175,85,150,110,130,140,170,140}};
    assert(recognition_pair_valid(i,f,now));
    assert(recognition_fresh(now-350000000,now));
    assert(!recognition_fresh(now-350000001,now));
    assert(recognition_fresh(now+50000000,now));
    assert(!recognition_fresh(now+50000001,now));
    auto bad_i = i;
    ++bad_i.stamp;
    assert(!recognition_pair_valid(bad_i,f,now));
    bad_i=i; bad_i.frame="other"; assert(!recognition_pair_valid(bad_i,f,now));
    bad_i=i; bad_i.width=319; assert(!recognition_pair_valid(bad_i,f,now));
    bad_i=i; bad_i.step=320; bad_i.bytes=76800; assert(!recognition_image_valid(bad_i,now));
    bad_i=i; --bad_i.bytes; assert(!recognition_image_valid(bad_i,now));
    bad_i=i; bad_i.encoding="bad"; assert(!recognition_image_valid(bad_i,now));
    auto bad_f=f;
    bad_f.landmarks.fill(0); bad_f.score=bad_f.quality=0;
    assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::KcfOnly);
    assert(!recognition_pair_valid(i,bad_f,now));
    bad_f.score=.9; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.landmarks[0]=std::numeric_limits<float>::quiet_NaN();
    assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.landmarks[0]=bad_f.landmarks[2]; bad_f.landmarks[1]=bad_f.landmarks[3];
    assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.landmarks[0]=300; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.cx=10; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.face_id=0; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.track_id=0; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.quality=std::numeric_limits<double>::quiet_NaN();
    assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f=f; bad_f.state=7; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Invalid);
    bad_f={}; assert(recognition_face_kind(bad_f,now)==RecognitionFaceKind::Idle);
    RecognitionPairBuffer<int,int> q;
    assert(!q.image(1,11));
    auto p=q.face(1,21); assert(p && p->first==11 && p->second==21);
    assert(!q.face(1,22)); assert(!q.image(1,12));
    assert(!q.face(2,22)); assert(q.pending());
    p=q.image(2,12); assert(p && p->first==12 && p->second==22);
    assert(!q.face(3,23)); assert(!q.image(4,14));
    q.skip(4); assert(!q.pending());
    assert(!q.image(3,13));
    assert(!q.face(5,25)); q.clear(); assert(!q.pending());
    assert(!q.image(5,15));
    for (int j=6;j<30;++j) assert(!q.image(j,j));
    assert(q.images()==8);
    assert(!q.face(6,6)); // old image evicted
    q.clear_pending();
    p=q.face(29,29); assert(p && p->first==29);
    std::cout << "PASS exact recognition input contract\n";
}
