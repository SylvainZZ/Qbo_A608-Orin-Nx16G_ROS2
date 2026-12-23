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
