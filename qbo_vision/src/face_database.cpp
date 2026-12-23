#include "face_database.hpp"
#include "face_private_storage.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <filesystem>
#include <unordered_set>
#include <stdexcept>
#include <sstream>
#include <cstdlib>
#include <cmath>
#include <algorithm>

namespace {
namespace fs = std::filesystem;
using namespace qbo_private;

struct Loaded {
    YAML::Node manifest;
    std::vector<FaceEntry> entries;
};

void require(bool condition)
{
    if (!condition) throw std::runtime_error("Private database validation failed");
}

fs::path checked_path(const std::string &directory, const fs::path &user_home)
{
    require(!directory.empty());
    const auto p = resolve(directory, user_home, "faces");
    require(database_layout(p));
    return p;
}

bool valid_embedding(const cv::Mat &m)
{
    return m.rows == 1 && m.cols == 128 && m.type() == CV_32F &&
        m.isContinuous() && cv::checkRange(m) && std::isfinite(cv::norm(m)) &&
        cv::norm(m) > 0;
}

Loaded read_database(const fs::path &p)
{
    Loaded data;
    const auto manifest = p / "persons.yaml";
    if (absent(manifest)) {
        data.manifest["persons"] = YAML::Node(YAML::NodeType::Sequence);
        return data;
    }
    require(private_file(manifest));
    data.manifest = YAML::LoadFile(manifest.string());
    const auto persons = data.manifest["persons"];
    require(persons.IsSequence());
    std::unordered_set<std::string> files, names;
    for (const auto &person : persons) {
        const auto name = person["name"].as<std::string>();
        require(identity(name) && names.insert(name).second);
        const auto embeddings = person["embeddings"];
        require(embeddings.IsSequence() && embeddings.size() > 0);
        require(private_dir(p / "embeddings"));
        for (const auto &entry : embeddings) {
            const auto filename = entry.as<std::string>();
            require(component(filename) && fs::path(filename).extension() == ".bin" &&
                    files.insert(filename).second);
            const auto path = p / "embeddings" / filename;
            require(private_file(path) && fs::file_size(path) == 128 * sizeof(float));
            std::ifstream in(path, std::ios::binary);
            cv::Mat m(1, 128, CV_32F);
            require(bool(in.read(reinterpret_cast<char *>(m.data), 128 * sizeof(float))));
            require(valid_embedding(m));
            data.entries.push_back({name, m});
        }
    }
    return data;
}

fs::path write_temp(const fs::path &dir, const std::string &pattern,
                    const char *bytes, size_t count, int suffix)
{
    std::string filename = (dir / pattern).string();
    const int fd = mkstemps(filename.data(), suffix);
    require(fd >= 0);
    bool ok = fchmod(fd, 0600) == 0;
    while (ok && count) {
        const auto n = write(fd, bytes, count);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) { ok = false; break; }
        bytes += n;
        count -= static_cast<size_t>(n);
    }
    if (ok) ok = fsync(fd) == 0;
    if (close(fd) != 0) ok = false;
    if (!ok) {
        unlink(filename.c_str());
        require(false);
    }
    return filename;
}

void write_manifest(const fs::path &p, const YAML::Node &manifest)
{
    std::ostringstream stream;
    stream << manifest;
    const auto contents = stream.str();
    const auto tmp = write_temp(p, ".manifest-XXXXXX", contents.data(), contents.size(), 0);
    try {
        require(database_layout(p));
        fs::rename(tmp, p / "persons.yaml");
    } catch (...) {
        std::error_code ec;
        fs::remove(tmp, ec);
        throw;
    }
}
}

float FaceDatabase::cosineSimilarity(const cv::Mat &a, const cv::Mat &b)
{
    return a.dot(b) / (cv::norm(a) * cv::norm(b));
}

std::pair<std::string,float> FaceDatabase::match(const cv::Mat &embedding)
{
    if (!valid_embedding(embedding)) return {"unknown", 0.0f};
    float best_score = 0.0f;
    std::string best_name = "unknown";
    for (const auto &e : database_) {
        const float score = cosineSimilarity(embedding, e.embedding);
        if (score > best_score) {
            best_score = score;
            best_name = e.name;
        }
    }
    return {best_name, best_score};
}

bool FaceDatabase::addPerson(const std::string &name, const cv::Mat &embedding)
{
    if (!identity(name) || !valid_embedding(embedding)) return false;
    database_.push_back({name, embedding.clone()});
    return true;
}

bool FaceDatabase::load(const std::string &directory, rclcpp::Logger logger)
{
    database_.clear();
    try {
        auto data = read_database(checked_path(directory, user_home_));
        database_ = std::move(data.entries);
        RCLCPP_INFO(logger, "Private database loaded: %zu embeddings", database_.size());
        return true;
    } catch (...) {
        RCLCPP_WARN(logger, "Private database unavailable or invalid");
        return false;
    }
}

bool FaceDatabase::savePerson(const std::string &name, const std::vector<cv::Mat> &embeddings,
                              const std::string &directory, rclcpp::Logger logger)
{
    std::vector<fs::path> created;
    bool committed = false;
    try {
        require(identity(name) && !embeddings.empty());
        for (const auto &m : embeddings) require(valid_embedding(m));
        const auto p = checked_path(directory, user_home_);
        auto data = read_database(p);
        const auto dir = p / "embeddings";
        if (absent(dir)) require(mkdir(dir.c_str(), 0700) == 0);
        require(private_dir(dir));
        auto persons = data.manifest["persons"];
        size_t index = persons.size();
        for (size_t i = 0; i < persons.size(); ++i)
            if (persons[i]["name"].as<std::string>() == name) { index = i; break; }
        if (index == persons.size()) {
            YAML::Node person;
            person["name"] = name;
            person["embeddings"] = YAML::Node(YAML::NodeType::Sequence);
            persons.push_back(person);
        }
        created.reserve(embeddings.size());
        for (const auto &m : embeddings) {
            created.push_back(write_temp(dir, "embedding-XXXXXX.bin",
                              reinterpret_cast<const char *>(m.data), 128 * sizeof(float), 4));
            persons[index]["embeddings"].push_back(created.back().filename().string());
            data.entries.push_back({name, m.clone()});
        }
        write_manifest(p, data.manifest);
        committed = true;
        database_ = std::move(data.entries);
        RCLCPP_INFO(logger, "Private enrollment saved: %zu embeddings", embeddings.size());
        return true;
    } catch (...) {
        if (!committed) for (const auto &file : created) {
            std::error_code ec;
            fs::remove(file, ec);
        }
        RCLCPP_ERROR(logger, "Private enrollment write rejected or failed");
        return false;
    }
}

bool FaceDatabase::removePerson(const std::string &name, const std::string &directory,
                                rclcpp::Logger logger)
{
    try {
        require(identity(name));
        const auto p = checked_path(directory, user_home_);
        auto data = read_database(p);
        YAML::Node remaining(YAML::NodeType::Sequence);
        std::vector<std::string> removed;
        for (const auto &person : data.manifest["persons"]) {
            if (person["name"].as<std::string>() == name)
                for (const auto &file : person["embeddings"])
                    removed.push_back(file.as<std::string>());
            else remaining.push_back(person);
        }
        require(!removed.empty());
        data.manifest["persons"] = remaining;
        auto &entries = data.entries;
        entries.erase(std::remove_if(entries.begin(), entries.end(),
            [&name](const FaceEntry &e) { return e.name == name; }), entries.end());
        write_manifest(p, data.manifest);
        database_ = std::move(entries);
        bool ok = true;
        for (const auto &file : removed) {
            const auto path = p / "embeddings" / file;
            if (!private_file(path) || unlink(path.c_str()) != 0) ok = false;
        }
        if (!ok) RCLCPP_WARN(logger, "Identity removed from index; private file cleanup incomplete");
        return ok;
    } catch (...) {
        RCLCPP_ERROR(logger, "Private identity removal rejected or failed");
        return false;
    }
}

std::vector<std::string> FaceDatabase::getPersonNames() const
{
    std::vector<std::string> names;
    std::unordered_set<std::string> unique;
    for (const auto &entry : database_)
        if (unique.insert(entry.name).second) names.push_back(entry.name);
    return names;
}

qbo_vision::IdentityAuditReport FaceDatabase::auditIdentity() const
{
    if (database_.size() > 512)
        throw std::invalid_argument("Identity audit exceeds 512 samples");
    std::map<std::string,std::size_t> groups;
    std::vector<qbo_vision::IdentitySample> samples;
    samples.reserve(database_.size());
    for (const auto &entry : database_) {
        if (!valid_embedding(entry.embedding))
            throw std::invalid_argument("Invalid embedding in identity audit");
        const auto group = groups.emplace(entry.name,groups.size()).first->second;
        qbo_vision::IdentitySample sample{group,{}};
        std::copy_n(entry.embedding.ptr<float>(),sample.vector.size(),sample.vector.begin());
        samples.push_back(sample);
    }
    return qbo_vision::audit_identity_samples(samples);
}

qbo_vision::IdentityMatch FaceDatabase::matchIdentity(
    const cv::Mat &embedding, double threshold, double margin) const
{
    using namespace qbo_vision;
    IdentityMatch result;
    if (!valid_embedding(embedding)) return result;
    IdentityVector probe{};
    std::copy_n(embedding.ptr<float>(),probe.size(),probe.begin());
    if (!valid_embedding_values(probe.data(),probe.size())) return result;
    std::map<std::string,std::size_t> groups;
    std::vector<std::string> names;
    std::map<std::size_t,std::vector<double>> scores;
    for (const auto &entry:database_) {
        if (!valid_embedding(entry.embedding)) return {};
        IdentityVector reference{};
        std::copy_n(entry.embedding.ptr<float>(),reference.size(),reference.begin());
        if (!valid_embedding_values(reference.data(),reference.size())) return {};
        const auto group=groups.emplace(entry.name,groups.size());
        if (group.second) names.push_back(entry.name);
        scores[group.first->second].push_back(identity_cosine(probe,reference));
    }
    const auto ranked=identity_rank(std::move(scores),IdentityAggregation::Maximum);
    result.decision=identity_decide(ranked,threshold,margin);
    if (!ranked.empty()) {
        result.score=ranked.front().score;
        result.has_runner=ranked.size()>1;
        if (result.has_runner) result.margin=ranked[0].score-ranked[1].score;
        if (result.decision==IdentityDecision::Accepted) result.name=names.at(ranked[0].group);
    }
    return result;
}
