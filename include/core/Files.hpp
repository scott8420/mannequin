#pragma once
#include "core/Body.hpp"
#include "core/Pose.hpp"
#include "core/Scene.hpp"

#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>

// JSON files: .figure (body params), .pose (rotations by joint name) and
// .mannequin (a whole scene). Each starts with "format" and "version".
//
// Reading is forgiving where it can be: a missing field keeps its default,
// unknown fields and unknown joint names are ignored (so files survive new
// joints, such as v2 fingers), and loaded rotations are clamped to the
// joint limits. A file from a newer version, or that isn't JSON, throws.
namespace mannequin {

constexpr int kFileVersion = 1;

struct FileError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

std::string figure_to_json(const BodyParams& b);
BodyParams figure_from_json(std::string_view text);

// The skeleton supplies the joint names and limits (any body will do: the
// names are the same for every figure).
std::string pose_to_json(const Skeleton& s, const Pose& p);
Pose pose_from_json(const Skeleton& s, std::string_view text);

std::string scene_to_json(const Scene& scene);
Scene scene_from_json(std::string_view text);

// Whole-file helpers. write_text writes beside the target and renames, so a
// crash mid-save never leaves a half-written file (autosave relies on this).
std::string read_text(const std::filesystem::path& path);
void write_text(const std::filesystem::path& path, std::string_view text);

}  // namespace mannequin
