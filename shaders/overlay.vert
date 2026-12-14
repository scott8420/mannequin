#version 300 es
// Overlays drawn on top of the scene (rotation rings): vertices arrive
// already projected, in normalised device coordinates.
precision highp float;
in vec2 a_ndc;
in vec4 a_color;
out vec4 v_color;
void main() {
    v_color = a_color;
    gl_Position = vec4(a_ndc, 0.0, 1.0);
}
