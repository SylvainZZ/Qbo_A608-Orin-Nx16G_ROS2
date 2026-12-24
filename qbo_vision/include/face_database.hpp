#ifndef QBO_FACE_DATABASE_HPP
#define QBO_FACE_DATABASE_HPP

#include <string>
#include "face_private_storage.hpp"
#include "face_identity_state.hpp"
#include <vector>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>

struct FaceEntry
{
    std::string name;
    cv::Mat embedding;
};

class FaceDatabase
{
public:
    explicit FaceDatabase(std::filesystem::path user_home = qbo_private::home())
        : user_home_(std::move(user_home)) {}
    bool load(const std::string & path, rclcpp::Logger logger);

    bool savePerson(
        const std::string & name,
        const std::vector<cv::Mat> & embeddings,
        const std::string & directory,
        rclcpp::Logger logger);

    bool addPerson(
        const std::string & name,
        const cv::Mat & embedding);

    bool removePerson(
        const std::string & name,
        const std::string & directory,
        rclcpp::Logger logger);

    std::pair<std::string,float> match(
        const cv::Mat & embedding);

    std::vector<std::string> getPersonNames() const;
    size_t embeddingCount() const { return database_.size(); }
    qbo_vision::IdentityAuditReport auditIdentity() const;
    qbo_vision::IdentityMatch matchIdentity(const cv::Mat &embedding,
        double threshold, double margin) const;

private:

    std::filesystem::path user_home_;
    std::vector<FaceEntry> database_;

    float cosineSimilarity(
        const cv::Mat & a,
        const cv::Mat & b);
};

#endif
