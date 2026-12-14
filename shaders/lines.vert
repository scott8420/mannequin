#version 300 es
uniform mat4 u_mvp;
in vec3 a_pos;
in vec3 a_color;
out vec3 v_color;
void main() {
    v_color = a_color;
    gl_Position = u_mvp * vec4(a_pos, 1.0);
    gl_PointSize = 8.0;
}
