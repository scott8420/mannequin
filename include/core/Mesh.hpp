#pragma once
#include "core/Body.hpp"
#include "core/Skeleton.hpp"

#include <cstdint>
#include <vector>

// Mesh -- the figure, built for the skeleton and the body params. The wooden
// mannequin is generated (rigid segments with ball joints, every vertex on one
// joint). The action figure is the MakeHuman base mesh (CC0), baked into
// FigureData.cpp and fitted to the skeleton here; it is skinned smoothly, up
// to four joints per vertex.
//
// Positions are the rest pose in the figure's frame, metres. The renderer
// skins them with skinning_matrices() from Pose.hpp.
namespace mannequin {

struct MeshVertex {
    Vec3 position;
    Vec3 normal;
    static constexpr int kInfluences = 4;
    int joint[kInfluences] = {0, 0, 0, 0};       // the first carries the largest weight
    double weight[kInfluences] = {1, 0, 0, 0};   // sums to 1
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
Mesh build_action_figure_mesh(const Skeleton& s, const BodyParams& body);   // ActionFigure.cpp

}  // namespace mannequin
