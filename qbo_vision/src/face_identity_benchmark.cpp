#include "face_database.hpp"
#include <iomanip>
#include <iostream>
#include <string>

namespace {
void distribution(const char *label, const qbo_vision::IdentityDistribution &d)
{
    std::cout << label << " | " << d.count;
    if (d.count) std::cout << " | " << d.min << " | " << d.p05 << " | "
        << d.median << " | " << d.p95 << " | " << d.max;
    else std::cout << " | n/a";
    std::cout << '\n';
}
}

int main(int argc, char **argv)
{
    if (argc != 1) {
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << "face_identity_benchmark: read-only audit of the default private database; aggregate results only.\n";
            return 0;
        }
        std::cerr << "Unexpected arguments; use --help.\n";
        return 2;
    }
    try {
        FaceDatabase db;
        const auto path = qbo_private::database_path("");
        if (path.empty() || !db.load(path.string(),rclcpp::get_logger("face_identity_benchmark"))) {
            std::cerr << "Private database unavailable or invalid; audit aborted.\n";
            return 2;
        }
        const auto r = db.auditIdentity();
        std::cout << "=== IDENTITY AUDIT (local, read-only, aggregates only) ===\n"
            << "Persons: " << r.persons << "\nEmbeddings: " << r.samples
            << "\nExact duplicate pairs within identity: " << r.duplicate_same
            << "\nExact duplicate pairs across identities: " << r.duplicate_cross
            << "\nKnown duplicate-aware trials: " << r.known_trials
            << "\nKnown skipped (no distinct genuine sample): " << r.known_skipped
            << "\nPseudo-unknown trials: " << r.unknown_trials
            << "\nPseudo-unknown trials with single candidate: " << r.unknown_single_candidate
            << "\nLegacy exact leave-one-out (correct/wrong/abstain): "
            << r.known_exact_loo_correct << '/' << r.known_exact_loo_wrong << '/'
            << r.known_exact_loo_abstain << '\n';
        std::cout << std::fixed << std::setprecision(4)
            << "\nDistribution | n | min | p05 | median | p95 | max\n";
        distribution("Max genuine",r.genuine_max);
        distribution("Max best impostor",r.impostor_max);
        distribution("Max genuine minus impostor",r.genuine_margin);
        distribution("Top3 genuine",r.genuine_top3);
        distribution("Top3 best impostor",r.impostor_top3);
        distribution("Top3 genuine minus impostor",r.genuine_top3_margin);
        std::cout << "\nPolicy | threshold | margin | known correct/wrong/abstain | "
            << "known ambiguous/below | pseudo-unknown accepted/rejected\n"
            << std::setprecision(2);
        for (const auto &row:r.rows) {
            if (row.known_correct+row.known_wrong+row.known_abstain != r.known_trials ||
                row.known_ambiguous+row.known_below != row.known_abstain ||
                row.unknown_accepted+row.unknown_rejected != r.unknown_trials)
                throw std::logic_error("Inconsistent aggregate counts");
            std::cout << (row.legacy ? "legacy" :
                row.aggregation == qbo_vision::IdentityAggregation::Maximum ? "max" : "top3")
                << " | " << row.threshold << " | " << row.margin << " | "
                << row.known_correct << '/' << row.known_wrong << '/' << row.known_abstain
                << " | " << row.known_ambiguous << '/' << row.known_below
                << " | " << row.unknown_accepted << '/' << row.unknown_rejected << '\n';
        }
        if (r.duplicate_cross) std::cout << "WARNING: cross-identity exact duplicates detected.\n";
        if (r.persons < 2 || !r.known_trials || !r.unknown_trials) {
            std::cout << "INSUFFICIENT: not enough distinct reference samples for comparison.\n";
            return 2;
        }
        std::cout << "COMPLETE: exploratory folds, not an independent accuracy validation.\n"
            << "No production threshold selected or changed.\n";
        return 0;
    } catch (...) {
        // Do not echo exceptions that might contain paths or private content.
        std::cerr << "Identity audit failed; no private details printed.\n";
        return 2;
    }
}
