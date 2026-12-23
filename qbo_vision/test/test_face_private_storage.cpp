#include "face_private_storage.hpp"
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <iostream>

int main()
{
    using namespace qbo_private;
    char pattern[] = "/tmp/qbo-storage-test-XXXXXX";
    const char *created = mkdtemp(pattern);
    assert(created);
    const fs::path h(created);
    const auto root = h / "qbo_private";
    const auto v = root / "vision";
    const auto p = v / "faces";
    assert(resolve("", h, "faces").empty());
    for (const auto &d : {root, v, p}) assert(mkdir(d.c_str(), 0700) == 0);
    assert(resolve("", h, "faces") == p);
    assert(resolve(p.string(), h, "faces") == p);
    assert(resolve("faces", h, "faces").empty());
    assert(resolve((h / "workspace").string(), h, "faces").empty());
    assert(resolve((v / ".." / "vision" / "faces").string(), h, "faces").empty());
    assert(!identity("../escape") && !identity("a/b") && !identity("a\\b"));
    assert(!identity("unknown") && !identity(" ") && identity("Synthetic Person"));
    assert(database_layout(p));
    const auto manifest = p / "persons.yaml";
    std::ofstream(manifest) << "persons: []";
    assert(chmod(manifest.c_str(), 0600) == 0);
    assert(database_layout(p));
    assert(chmod(manifest.c_str(), 0644) == 0);
    assert(!database_layout(p));
    fs::remove(manifest);
    fs::create_symlink(h / "not-present", manifest);
    assert(!database_layout(p));
    fs::remove(manifest);
    assert(chmod(p.c_str(), 0755) == 0);
    assert(resolve("", h, "faces").empty());
    assert(chmod(p.c_str(), 0700) == 0);
    fs::remove(p);
    fs::create_directory_symlink(h, p);
    assert(resolve("", h, "faces").empty());
    fs::remove_all(h);
    std::cout << "PASS private storage path and file policy\n";
}
