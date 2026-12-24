#ifndef QBO_FACE_IDENTITY_AUDIT_HPP
#define QBO_FACE_IDENTITY_AUDIT_HPP

#include "face_embedding_contract.hpp"
#include <functional>
#include <map>
#include <set>
#include <stdexcept>

namespace qbo_vision {
// Only numeric, process-local group indices. Never return individual scores,
// identifiers, or vectors in the audit report.
using IdentityVector = std::array<float, embedding_dimensions>;
struct IdentitySample {
    std::size_t group;
    IdentityVector vector;
};
enum class IdentityAggregation { Maximum, Top3Mean };
struct IdentityCandidate {
    std::size_t group;
    double score;
};
enum class IdentityDecision { NoCandidate, BelowThreshold, Ambiguous, Accepted };

inline double identity_cosine(const IdentityVector &a, const IdentityVector &b)
{
    if (!valid_embedding_values(a.data(), a.size()) ||
        !valid_embedding_values(b.data(), b.size()))
        throw std::invalid_argument("Invalid embedding in identity audit");
    double dot = 0, aa = 0, bb = 0;
    for (std::size_t i=0; i<a.size(); ++i) {
        dot += double(a[i])*b[i];
        aa += double(a[i])*a[i];
        bb += double(b[i])*b[i];
    }
    return std::clamp(dot/std::sqrt(aa*bb), -1.0, 1.0);
}

inline std::vector<IdentityCandidate> identity_rank(
    std::map<std::size_t,std::vector<double>> grouped, IdentityAggregation method)
{
    std::vector<IdentityCandidate> result;
    for (auto &entry: grouped) {
        auto &scores = entry.second;
        if (scores.empty()) continue;
        for (auto score: scores)
            if (!std::isfinite(score) || score < -1 || score > 1)
                throw std::invalid_argument("Invalid similarity");
        std::sort(scores.begin(), scores.end(), std::greater<double>());
        const auto n = method == IdentityAggregation::Maximum ?
            std::size_t(1) : std::min<std::size_t>(3,scores.size());
        double sum=0;
        for (std::size_t i=0; i<n; ++i) sum+=scores[i];
        result.push_back({entry.first,sum/n});
    }
    std::sort(result.begin(),result.end(),[](auto a,auto b){
        return a.score == b.score ? a.group < b.group : a.score > b.score;
    });
    return result;
}

inline IdentityDecision identity_decide(
    const std::vector<IdentityCandidate> &ranked, double threshold, double margin)
{
    if (!std::isfinite(threshold) || threshold < 0 || threshold > 1 ||
        !std::isfinite(margin) || margin < 0 || margin > 2)
        throw std::invalid_argument("Invalid identity audit policy");
    if (ranked.empty()) return IdentityDecision::NoCandidate;
    if (ranked[0].score <= threshold) return IdentityDecision::BelowThreshold;
    // The margin is between distinct persons, not two samples of one person.
    // Always abstain on numerical ties, even when the configured margin is 0.
    if (ranked.size()>1) {
        const double gap=ranked[0].score-ranked[1].score;
        if (gap <= 1e-6 || gap < margin) return IdentityDecision::Ambiguous;
    }
    // With only one candidate a margin cannot be measured. Threshold only;
    // the report counts these separately for the unknown-validation caveat.
    return IdentityDecision::Accepted;
}

struct IdentityDistribution {
    std::size_t count{};
    double min{}, p05{}, median{}, p95{}, max{};
};
inline IdentityDistribution identity_distribution(std::vector<double> values)
{
    if (values.empty()) return {};
    std::sort(values.begin(),values.end());
    const auto n=values.size();
    return {n,values.front(),values[static_cast<std::size_t>(std::ceil(.05*n))-1],
        (values[(n-1)/2]+values[n/2])/2,
        values[static_cast<std::size_t>(std::ceil(.95*n))-1],values.back()};
}

struct IdentityPolicyRow {
    IdentityAggregation aggregation{};
    double threshold{}, margin{};
    bool legacy{};
    std::size_t known_correct{}, known_wrong{}, known_abstain{};
    std::size_t known_ambiguous{}, known_below{};
    std::size_t unknown_accepted{}, unknown_rejected{};
};
struct IdentityAuditReport {
    std::size_t persons{}, samples{}, duplicate_same{}, duplicate_cross{};
    std::size_t known_trials{}, known_skipped{}, unknown_trials{}, unknown_single_candidate{};
    std::size_t known_exact_loo_correct{}, known_exact_loo_wrong{}, known_exact_loo_abstain{};
    IdentityDistribution genuine_max, impostor_max, genuine_margin;
    IdentityDistribution genuine_top3, impostor_top3, genuine_top3_margin;
    std::vector<IdentityPolicyRow> rows;
};

inline IdentityAuditReport audit_identity_samples(const std::vector<IdentitySample> &samples)
{
    // Bounded quadratic benchmark; no files, network, or external state.
    if (samples.size() > 512) throw std::invalid_argument("Identity audit exceeds 512 samples");
    IdentityAuditReport report;
    report.samples=samples.size();
    std::set<std::size_t> groups;
    for (const auto &s: samples) {
        if (!valid_embedding_values(s.vector.data(),s.vector.size()))
            throw std::invalid_argument("Invalid embedding in identity audit");
        groups.insert(s.group);
    }
    report.persons=groups.size();
    for (std::size_t i=0; i<samples.size(); ++i)
        for (std::size_t j=i+1; j<samples.size(); ++j)
            if (samples[i].vector==samples[j].vector) {
                if (samples[i].group==samples[j].group) ++report.duplicate_same;
                else ++report.duplicate_cross;
            }
    report.rows.push_back({IdentityAggregation::Maximum,.45,0,true});
    for (auto method: {IdentityAggregation::Maximum, IdentityAggregation::Top3Mean})
        for (double threshold: {.35,.45,.55,.65,.75})
            for (double margin: {0.,.05,.10,.15})
                report.rows.push_back({method,threshold,margin,false});
    std::vector<double> genuine,impostor,gaps,genuine3,impostor3,gaps3;
    for (std::size_t i=0;i<samples.size();++i) {
        const auto &probe=samples[i];
        std::map<std::size_t,std::vector<double>> strict_known, unknown;
        bool exact_has_genuine=false;
        double legacy_best=0;
        std::size_t legacy_group=0;
        bool legacy_has_best=false;
        for (std::size_t j=0;j<samples.size();++j) {
            if (i==j) continue;  // never match the query against itself
            const auto &ref=samples[j];
            const double cos=identity_cosine(probe.vector,ref.vector);
            if (ref.group==probe.group) exact_has_genuine=true;
            // Faithful legacy rule: first strictly larger positive score wins.
            if (cos>legacy_best) {
                legacy_best=cos; legacy_group=ref.group; legacy_has_best=true;
            }
            if (ref.group!=probe.group) {
                unknown[ref.group].push_back(cos);  // all own-person refs excluded
            }
            // Duplicate-aware known fold: exclude same-person exact copies.
            // Cross-person identical vectors remain: these are conflicts.
            if (ref.group!=probe.group || ref.vector!=probe.vector)
                strict_known[ref.group].push_back(cos);
        }
        if (exact_has_genuine) {
            if (!legacy_has_best || legacy_best<=.45) ++report.known_exact_loo_abstain;
            else if (legacy_group==probe.group) ++report.known_exact_loo_correct;
            else ++report.known_exact_loo_wrong;
        }
        const bool known_ok = strict_known.count(probe.group)!=0;
        const bool unknown_ok = !unknown.empty();
        if (known_ok) ++report.known_trials; else ++report.known_skipped;
        if (unknown_ok) {
            ++report.unknown_trials;
            if (unknown.size()==1) ++report.unknown_single_candidate;
        }
        const auto max_known=identity_rank(strict_known,IdentityAggregation::Maximum);
        const auto top_known=identity_rank(strict_known,IdentityAggregation::Top3Mean);
        const auto max_unknown=identity_rank(unknown,IdentityAggregation::Maximum);
        const auto top_unknown=identity_rank(unknown,IdentityAggregation::Top3Mean);
        // Distribution summaries use comparable pairs only.
        if (known_ok && unknown_ok) {
            const auto own_score=[&](const auto &ranked) {
                for (auto candidate:ranked) if (candidate.group==probe.group) return candidate.score;
                throw std::logic_error("Missing genuine candidate");
            };
            const double g=own_score(max_known), g3=own_score(top_known);
            genuine.push_back(g); impostor.push_back(max_unknown[0].score);
            gaps.push_back(g-max_unknown[0].score);
            genuine3.push_back(g3); impostor3.push_back(top_unknown[0].score);
            gaps3.push_back(g3-top_unknown[0].score);
        }
        for (auto &row:report.rows) {
            const auto &known=row.aggregation==IdentityAggregation::Maximum?max_known:top_known;
            const auto &other=row.aggregation==IdentityAggregation::Maximum?max_unknown:top_unknown;
            const auto decide=[&](const auto &ranked) {
                // In the legacy row ties break by input identity order (first
                // appearance; private loader stores entries grouped by person).
                if (row.legacy) return ranked.empty() ?
                    IdentityDecision::NoCandidate : ranked[0].score>row.threshold ?
                    IdentityDecision::Accepted : IdentityDecision::BelowThreshold;
                return identity_decide(ranked,row.threshold,row.margin);
            };
            if (known_ok) {
                const auto decision=decide(known);
                if (decision==IdentityDecision::Accepted) {
                    if (known[0].group==probe.group) ++row.known_correct;
                    else ++row.known_wrong;
                } else {
                    ++row.known_abstain;
                    if (decision==IdentityDecision::Ambiguous) ++row.known_ambiguous;
                    else ++row.known_below;
                }
            }
            if (unknown_ok) {
                if (decide(other)==IdentityDecision::Accepted) ++row.unknown_accepted;
                else ++row.unknown_rejected;
            }
        }
    }
    report.genuine_max=identity_distribution(genuine);
    report.impostor_max=identity_distribution(impostor);
    report.genuine_margin=identity_distribution(gaps);
    report.genuine_top3=identity_distribution(genuine3);
    report.impostor_top3=identity_distribution(impostor3);
    report.genuine_top3_margin=identity_distribution(gaps3);
    return report;
}
}
#endif
