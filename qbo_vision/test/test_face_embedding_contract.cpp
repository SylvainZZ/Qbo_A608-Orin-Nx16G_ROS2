#include "face_embedding_contract.hpp"
#include <cassert>
#include <iostream>

int main()
{
    using namespace qbo_vision;
    std::array<float,128> v{};
    assert(!valid_embedding_values(v.data(),v.size()));
    assert(!valid_embedding_values(nullptr,128));
    v[0]=1;
    assert(valid_embedding_values(v.data(),128));
    assert(!valid_embedding_values(v.data(),127));
    assert(!valid_embedding_values(v.data(),129));
    v[0]=1e-8f;
    assert(!valid_embedding_values(v.data(),128));
    v[0]=std::numeric_limits<float>::max();
    assert(valid_embedding_values(v.data(),128));
    v[1]=std::numeric_limits<float>::infinity();
    assert(!valid_embedding_values(v.data(),128));
    v[1]=std::numeric_limits<float>::quiet_NaN();
    assert(!valid_embedding_values(v.data(),128));
    SFaceTiming t;
    assert(t.count()==0 && t.size()==0);
    assert(!t.add({1,1,1,2,20}));
    assert(!t.add({-1,1,1,3,20}));
    assert(!t.add({1,1,1,3,std::numeric_limits<double>::quiet_NaN()}));
    for (int i=0;i<3;++i) assert(t.add({1,2,3,7,-10}));
    assert(t.first_ms()==7 && t.size()==0);
    for (int i=1;i<=20;++i) assert(t.add({1,2,double(i),double(i+4),60}));
    auto s=t.summary(2);
    assert(s.mean==10.5 && s.median==10.5 && s.p95==19 && s.maximum==20);
    assert(t.summary(4).median==60);
    for (int i=0;i<600;++i) assert(t.add({1,2,3,7,60}));
    assert(t.size()==512 && t.count()==623 && t.summary(2).maximum==3);
    std::cout << "PASS embedding value and bounded timing contract\n";
}
