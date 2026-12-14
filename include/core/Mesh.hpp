#pragma once
#include "core/Body.hpp"
#include "core/Skeleton.hpp"

#include <cstdint>
#include <vector>

// Mesh -- the wooden artist's mannequin, generated from the skeleton and the
// body params (SPEC principle 1: no model files). Rigid wooden segments with
// ball joints, so most vertices follow one joint; the format and the shader
// carry two weights so a smooth body (v2) and clothing (v3) slot in.
//
// Positions are the rest pose in the figure's frame, metres. The renderer
// skins them with skinning_matrices() from Pose.hpp.
namespace mannequin {

struct MeshVertex {
    Vec3 position;
    Vec3 normal;
    int joint[2] = {0, 0};
    double weight[2] = {1, 0};
    int pick = 0;  // the joint selected by clicking here (usually joint[0])
};

// One closed part (head, thigh, elbow ball...): a range of the index list.
struct MeshPart {
    J joint;   // the joint it moves with
    J pick;    // the joint a click on it selects: a shoulder ball rides on the clavicle but selects the shoulder
    std::uint32_t first_index, index_count;
    std::uint32_t first_vertex, vertex_count;
};

struct Mesh {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;  // triangles, counter-clockwise seen from outside
    std::vector<MeshPart> parts;
};

Mesh build_mannequin_mesh(const Skeleton& s, const BodyParams& body);

}  // namespace mannequin
