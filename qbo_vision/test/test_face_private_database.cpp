#include "face_database.hpp"
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <iostream>

int main()
{
    namespace fs = std::filesystem;
    char pattern[] = "/tmp/qbo-db-test-XXXXXX";
    const char *created = mkdtemp(pattern);
    assert(created);
    const fs::path h(created);
    const auto root = h / "qbo_private";
    const auto vision = root / "vision";
    const auto p = vision / "faces";
    for (const auto &d : {root, vision, p}) assert(mkdir(d.c_str(), 0700) == 0);
    FaceDatabase db(h);
    const auto log = rclcpp::get_logger("synthetic_database_test");
    cv::Mat sample = cv::Mat::ones(1, 128, CV_32F);
    const auto path = p.string();
    assert(db.load(path, log) && db.embeddingCount() == 0);
    assert(db.match(sample).first == "unknown");
    assert(!db.savePerson("../escape", {sample}, path, log));
    cv::Mat zero = cv::Mat::zeros(1, 128, CV_32F);
    assert(!db.savePerson("Synthetic", {zero}, path, log));
    assert(!db.savePerson("Synthetic", {sample}, h.string(), log));
    assert(db.savePerson("Synthetic", {sample}, path, log));
    assert(db.savePerson("Synthetic", {sample}, path, log));
    assert(db.embeddingCount() == 2);
    assert(qbo_private::private_file(p / "persons.yaml"));
    for (const auto &entry : fs::directory_iterator(p / "embeddings"))
        assert(qbo_private::private_file(entry.path()));
    assert(db.load(path, log) && db.embeddingCount() == 2);
    assert(db.match(sample).first == "Synthetic");
    const auto manifest_time = fs::last_write_time(p / "persons.yaml");
    const auto audit = db.auditIdentity();
    assert(audit.samples == 2 && audit.persons == 1 && audit.duplicate_same == 1);
    assert(audit.known_trials == 0 && audit.known_exact_loo_correct == 2);
    assert(fs::last_write_time(p / "persons.yaml") == manifest_time);
    assert(db.embeddingCount() == 2 && db.match(sample).first == "Synthetic");
    // Actual production comparison: two samples of one identity are not rivals.
    auto match = db.matchIdentity(sample,.45,.10);
    assert(match.decision == qbo_vision::IdentityDecision::Accepted &&
           match.name == "Synthetic" && !match.has_runner);
    FaceDatabase synthetic(h);
    cv::Mat a = cv::Mat::zeros(1,128,CV_32F), b = a.clone();
    a.at<float>(0,0)=1; b.at<float>(0,1)=1;
    assert(synthetic.addPerson("SyntheticA",a));
    assert(synthetic.addPerson("SyntheticA",a));
    assert(synthetic.addPerson("SyntheticB",b));
    match=synthetic.matchIdentity(a,.45,.10);
    assert(match.name=="SyntheticA" && match.has_runner && match.margin>.99);
    const cv::Mat tie=a+b;
    match=synthetic.matchIdentity(tie,.45,.10);
    assert(match.decision==qbo_vision::IdentityDecision::Ambiguous && match.name.empty());
    const cv::Mat orthogonal=cv::Mat::zeros(1,128,CV_32F);
    assert(synthetic.matchIdentity(orthogonal,.45,.10).decision==
        qbo_vision::IdentityDecision::NoCandidate);
    cv::Mat other=orthogonal.clone(); other.at<float>(0,2)=1;
    assert(synthetic.matchIdentity(other,.45,.10).decision==
        qbo_vision::IdentityDecision::BelowThreshold);
    qbo_vision::IdentityConfirmation confirmation;
    confirmation.begin(1,1);
    for (int i=1; i<=3; ++i) {
        const auto t=static_cast<int64_t>(i)*400000000;
        assert(confirmation.observe(1,1,t,t,synthetic.matchIdentity(a,.45,.10)));
        assert(confirmation.known()==(i==3));
    }
    assert(confirmation.name()=="SyntheticA");
    assert(confirmation.observe(1,1,1600000000,1600000000,
        synthetic.matchIdentity(b,.45,.10)));
    assert(!confirmation.known() && confirmation.score()==0);
    assert(confirmation.observe(1,1,2000000000,2000000000,
        synthetic.matchIdentity(tie,.45,.10)));
    assert(confirmation.count()==0 && confirmation.name()=="unknown");
    assert(chmod((p / "persons.yaml").c_str(), 0644) == 0);
    assert(!db.load(path, log) && db.embeddingCount() == 0);
    assert(!db.savePerson("Synthetic", {sample}, path, log));
    assert(chmod((p / "persons.yaml").c_str(), 0600) == 0);
    assert(db.load(path, log));
    assert(db.removePerson("Synthetic", path, log));
    assert(db.load(path, log) && db.embeddingCount() == 0);
    assert(fs::is_empty(p / "embeddings"));
    std::ofstream(p / "persons.yaml") << "persons: [{name: Synthetic, embeddings: ['../outside.bin']}]";
    assert(!db.load(path, log) && db.embeddingCount() == 0);
    assert(!db.savePerson("Synthetic", {sample}, path, log));
    fs::remove_all(h);
    std::cout << "PASS synthetic private database lifecycle\n";
}
