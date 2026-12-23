#include "face_identity_audit.hpp"
#include <cassert>
#include <iostream>

using namespace qbo_vision;
IdentitySample sample(std::size_t group, float x, float y, float z=0)
{
    IdentitySample s{group,{}};
    s.vector[0]=x; s.vector[1]=y; s.vector[2]=z;
    return s;
}
int main()
{
    auto a=sample(0,1,0), b=sample(1,-1,0), c=sample(0,0,1);
    assert(identity_cosine(a.vector,a.vector)==1);
    assert(identity_cosine(a.vector,b.vector)==-1);
    assert(identity_cosine(a.vector,c.vector)==0);
    auto scaled=sample(0,10,0);
    assert(identity_cosine(a.vector,scaled.vector)==1);
    std::map<std::size_t,std::vector<double>> scores{{0,{.9,.2,.1}},{1,{.8,.79,.78}}};
    auto max=identity_rank(scores,IdentityAggregation::Maximum);
    auto top=identity_rank(scores,IdentityAggregation::Top3Mean);
    assert(max[0].group==0 && top[0].group==1);
    assert(std::abs(top[0].score-.79)<1e-10);
    assert(identity_decide(max,.45,.05)==IdentityDecision::Accepted);
    assert(identity_decide(max,.45,.15)==IdentityDecision::Ambiguous);
    assert(identity_decide({{0,.45}},.45,0)==IdentityDecision::BelowThreshold);
    assert(identity_decide({{0,.7},{1,.7}},.45,0)==IdentityDecision::Ambiguous);
    assert(identity_decide({{0,.7}},.45,.15)==IdentityDecision::Accepted);
    assert(identity_decide({},.45,0)==IdentityDecision::NoCandidate);
    std::vector<IdentitySample> samples{
        sample(0,1,0),sample(0,1,.1f),sample(1,0,1),sample(1,.1f,1)};
    auto report=audit_identity_samples(samples);
    assert(report.persons==2 && report.samples==4);
    assert(report.known_trials==4 && report.unknown_trials==4);
    assert(report.unknown_single_candidate==4);
    assert(report.known_exact_loo_correct==4);
    assert(report.rows.size()==41);
    for (auto row:report.rows) {
        assert(row.known_correct==4 && row.known_wrong==0 && row.known_abstain==0);
        assert(row.unknown_rejected==4 && row.unknown_accepted==0);
    }
    assert(report.genuine_margin.min>.7);
    auto duplicates=audit_identity_samples({a,a,b,b});
    assert(duplicates.duplicate_same==2 && duplicates.known_trials==0 &&
        duplicates.known_skipped==4 && duplicates.known_exact_loo_correct==4);
    auto conflict=audit_identity_samples({a,sample(1,1,0),c,sample(1,.1f,1)});
    assert(conflict.duplicate_cross==1 && conflict.unknown_trials==4);
    assert(conflict.rows[0].unknown_accepted>0);
    auto one=audit_identity_samples({a,c});
    assert(one.known_trials==2 && one.unknown_trials==0);
    assert(audit_identity_samples({}).samples==0);
    auto zero=sample(0,0,0);
    bool rejected=false;
    try { audit_identity_samples({zero}); } catch (const std::invalid_argument &) { rejected=true; }
    assert(rejected);
    rejected=false;
    try { identity_decide(max,.45,-1); } catch(const std::invalid_argument &) { rejected=true; }
    assert(rejected);
    rejected=false;
    try { audit_identity_samples(std::vector<IdentitySample>(513,a)); }
    catch (const std::invalid_argument &) { rejected=true; }
    assert(rejected);
    std::cout << "PASS identity comparison, abstention and leakage-free fold contracts\n";
}
