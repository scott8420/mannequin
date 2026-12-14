#version 300 es
// Floor: a ground tone with half-metre grid lines (metre lines stronger),
// fading into the background with distance.
precision highp float;
uniform vec3 u_eye;
uniform vec3 u_ground;
uniform vec3 u_line;
uniform vec3 u_background;
in vec3 v_world;
out vec4 o_color;

float grid(vec2 p, float spacing) {
    vec2 q = p / spacing;
    vec2 w = fwidth(q);
    vec2 g = abs(fract(q - 0.5) - 0.5) / max(w, vec2(1e-4));
    return 1.0 - min(min(g.x, g.y), 1.0);
}

void main() {
    vec2 p = v_world.xz;
    float minor = grid(p, 0.5) * 0.5;
    float major = grid(p, 1.0);
    vec3 c = mix(u_ground, u_line, max(minor, major));
    float d = length(v_world - u_eye);
    float fade = smoothstep(8.0, 30.0, d);
    o_color = vec4(pow(mix(c, u_background, fade), vec3(1.0 / 2.2)), 1.0);
}
