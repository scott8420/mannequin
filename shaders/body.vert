#version 300 es
// The mannequin, skinned on the GPU: each vertex follows up to two joints.
precision highp float;

const int kJoints = 23;
uniform mat4 u_view_proj;
uniform mat4 u_model;              // the figure's placement in the scene
uniform mat4 u_bones[kJoints];     // skinning_matrices() from the core

in vec3 a_pos;
in vec3 a_normal;
in vec2 a_joints;
in vec2 a_weights;
in float a_pick;                  // the joint a click here selects

out vec3 v_world;
out vec3 v_normal;
out float v_pick;

void main() {
    mat4 skin = a_weights.x * u_bones[int(a_joints.x + 0.5)] + a_weights.y * u_bones[int(a_joints.y + 0.5)];
    vec4 world = u_model * skin * vec4(a_pos, 1.0);
    v_world = world.xyz;
    v_pick = a_pick;
    v_normal = mat3(u_model) * mat3(skin) * a_normal;   // rigid transforms: no inverse-transpose needed
    gl_Position = u_view_proj * world;
}
