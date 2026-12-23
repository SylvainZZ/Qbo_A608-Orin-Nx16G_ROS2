#ifndef QBO_FACE_PRIVATE_STORAGE_HPP
#define QBO_FACE_PRIVATE_STORAGE_HPP

#include <filesystem>
#include <cerrno>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <pwd.h>

namespace qbo_private {
namespace fs = std::filesystem;

// Linux: use the effective user's home, rather than a caller-controlled cwd/HOME.
inline fs::path home()
{
    const auto *pw = getpwuid(geteuid());
    if (!pw || !pw->pw_dir || !*pw->pw_dir) return {};
    std::error_code ec;
    return fs::canonical(pw->pw_dir, ec);
}

inline bool private_dir(const fs::path &p)
{
    struct stat s{};
    return lstat(p.c_str(), &s) == 0 && S_ISDIR(s.st_mode) &&
        s.st_uid == geteuid() && (s.st_mode & 07777) == 0700;
}

inline bool private_file(const fs::path &p)
{
    struct stat s{};
    return lstat(p.c_str(), &s) == 0 && S_ISREG(s.st_mode) &&
        s.st_uid == geteuid() && (s.st_mode & 07777) == 0600 && s.st_nlink == 1;
}

inline bool absent(const fs::path &p)
{
    struct stat s{};
    return lstat(p.c_str(), &s) != 0 && errno == ENOENT;
}

inline bool component(const std::string &s)
{
    if (s.empty() || s == "." || s == ".." || s.size() > 200) return false;
    for (unsigned char c : s)
        if (c < 32 || c == 127 || c == '/' || c == '\\') return false;
    return true;
}

inline bool identity(const std::string &s)
{
    return component(s) && s != "unknown" && s.find_first_not_of(' ') != std::string::npos;
}

// Deliberately allow only the dedicated private root. No automatic creation.
inline fs::path resolve(const std::string &configured, const fs::path &user_home,
                        const std::string &leaf)
{
    if (user_home.empty() || !user_home.is_absolute() ||
        (leaf != "faces" && leaf != "learning")) return {};
    const auto root = user_home / "qbo_private";
    const auto vision = root / "vision";
    const auto target = vision / leaf;
    if (!configured.empty() && configured != target.string()) return {};
    if (!private_dir(root) || !private_dir(vision) || !private_dir(target)) return {};
    return target;
}

inline fs::path database_path(const std::string &configured)
{
    return resolve(configured, home(), "faces");
}

inline bool database_layout(const fs::path &p)
{
    return !p.empty() &&
        (absent(p / "persons.yaml") || private_file(p / "persons.yaml")) &&
        (absent(p / "embeddings") || private_dir(p / "embeddings"));
}
}

#endif
