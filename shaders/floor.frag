#version 300 es
// Floor: a ground tone with half-metre grid lines (metre lines stronger),
// fading into the background with distance, darkened where the key light's
// shadow falls. Seen from below it is nearly clear, so the figure shows.
precision highp float;
precision highp sampler2DShadow;
uniform vec3 u_eye;
uniform vec3 u_ground;
uniform vec3 u_line;
uniform vec3 u_background;
uniform float u_alpha;          // 1 from above; low from below
uniform int u_shadow_on;
uniform sampler2DShadow u_shadow;
uniform mat4 u_shadow_mat;
uniform float u_shadow_texel;
uniform float u_shadow_soft;
uniform float u_shadow_strength;  // how dark a full shadow is, 0..1
uniform vec3 u_shadow_color;      // linear; black, or a light tint for the blue style
in vec3 v_world;
layout(location = 0) out vec4 o_color;
layout(location = 1) out vec4 o_normal;

float grid(vec2 p, float spacing) {
    vec2 q = p / spacing;
    vec2 w = fwidth(q);
    vec2 g = abs(fract(q - 0.5) - 0.5) / max(w, vec2(1e-4));
    return 1.0 - min(min(g.x, g.y), 1.0);
}

float shadow_at(vec3 world) {
    vec4 p = u_shadow_mat * vec4(world, 1.0);
    if (p.w <= 0.0) return 1.0;
    vec3 q = p.xyz / p.w * 0.5 + 0.5;
    if (q.x <= 0.0 || q.x >= 1.0 || q.y <= 0.0 || q.y >= 1.0 || q.z >= 1.0) return 1.0;
    float r = u_shadow_texel * mix(1.0, 3.5, u_shadow_soft);
    float sum = 0.0;
    for (int y = -2; y <= 2; ++y)
        for (int x = -2; x <= 2; ++x)
            sum += texture(u_shadow, vec3(q.xy + vec2(x, y) * r * 0.5, q.z - 0.0008));
    return sum / 25.0;
}

void main() {
    vec2 p = v_world.xz;
    float minor = grid(p, 0.5) * 0.5;
    float major = grid(p, 1.0);
    vec3 c = mix(u_ground, u_line, max(minor, major));
    if (u_shadow_on == 1) c = mix(c, u_shadow_color, (1.0 - shadow_at(v_world)) * u_shadow_strength);
    float d = length(v_world - u_eye);
    float fade = smoothstep(8.0, 30.0, d);
    o_color = vec4(pow(mix(c, u_background, fade), vec3(1.0 / 2.2)), u_alpha);
    o_normal = vec4(0.5, 1.0, 0.5, 0.0);   // mask 0: not the figure
}
