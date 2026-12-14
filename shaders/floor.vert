#version 300 es
precision highp float;
uniform mat4 u_view_proj;
uniform float u_size;
in vec2 a_xz;
out vec3 v_world;
void main() {
    v_world = vec3(a_xz.x * u_size, 0.0, a_xz.y * u_size);
    gl_Position = u_view_proj * vec4(v_world, 1.0);
}
