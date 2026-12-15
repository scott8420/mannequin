#version 300 es
// Wood / clay lit by up to four lights; the key (u_shadow_light) casts the
// shadow. Styles: 0 shaded, 1 ink (paper white), 2 shaded + ink, 3 cel,
// 4 non-photo blue (tints of u_blue on white, mirrors blue_tone in core).
// Output 1 carries the normal and a figure mask for the ink pass.
precision highp float;
precision highp sampler2DShadow;

const int kLights = 4;
uniform vec3 u_eye;
uniform int u_light_count;
uniform vec3 u_light_pos[kLights];
uniform vec3 u_light_color[kLights];   // colour * intensity, 0 when off
uniform float u_light_soft[kLights];   // 0 hard .. 1 soft
uniform int u_shadow_light;            // index, -1 for none
uniform sampler2DShadow u_shadow;
uniform mat4 u_shadow_mat;
uniform float u_shadow_texel;
uniform float u_ambient;
uniform int u_style;
uniform int u_tones;
uniform vec3 u_base;
uniform vec3 u_paper;
uniform float u_selected;     // joint index, -1 for none
uniform vec3 u_accent;
uniform vec3 u_blue;         // sRGB non-photo blue

in vec3 v_world;
in vec3 v_normal;
in float v_pick;
layout(location = 0) out vec4 o_color;
layout(location = 1) out vec4 o_normal;

// Percentage-closer filtering; softer lights blur over a wider footprint.
float shadow_at(vec3 world, vec3 n, vec3 l, float soft) {
    vec4 p = u_shadow_mat * vec4(world + n * 0.004, 1.0);
    vec3 q = p.xyz / p.w * 0.5 + 0.5;
    if (q.x <= 0.0 || q.x >= 1.0 || q.y <= 0.0 || q.y >= 1.0 || q.z >= 1.0) return 1.0;
    float bias = 0.0006 + 0.0015 * (1.0 - max(dot(n, l), 0.0));
    float r = u_shadow_texel * mix(1.0, 3.5, soft);
    float sum = 0.0;
    for (int y = -2; y <= 2; ++y)
        for (int x = -2; x <= 2; ++x)
            sum += texture(u_shadow, vec3(q.xy + vec2(x, y) * r * 0.5, q.z - bias));
    return sum / 25.0;
}

float cel(float x, int tones) {
    float t = float(clamp(tones, 2, 4));
    float k = min(t - 1.0, floor(clamp(x, 0.0, 1.0) * t));
    return 0.25 + 0.75 * (k + 1.0) / t;
}

void main() {
    vec3 n = normalize(v_normal);
    vec3 v = normalize(u_eye - v_world);
    if (dot(n, v) < -0.2) n = -n;     // inside a cut-through part
    vec3 base = abs(v_pick - u_selected) < 0.5 ? mix(u_base, u_accent, 0.55) : u_base;
    o_normal = vec4(n * 0.5 + 0.5, 1.0);

    if (u_style == 1) {               // ink: paper, the lines come from the ink pass
        vec3 paper = abs(v_pick - u_selected) < 0.5 ? mix(u_paper, u_accent, 0.25) : u_paper;
        o_color = vec4(pow(paper, vec3(1.0 / 2.2)), 1.0);
        return;
    }

    float hemi = mix(0.55, 1.0, n.y * 0.5 + 0.5);   // a bit darker facing the floor
    vec3 lit = vec3(u_ambient * hemi);
    vec3 spec = vec3(0.0);
    for (int i = 0; i < kLights; ++i) {
        if (i >= u_light_count) break;
        vec3 l = normalize(u_light_pos[i] - v_world);
        float wrap = mix(0.05, 0.45, u_light_soft[i]);            // softer light, softer terminator
        float d = max((dot(n, l) + wrap) / (1.0 + wrap), 0.0);
        float s = i == u_shadow_light ? shadow_at(v_world, n, l, u_light_soft[i]) : 1.0;
        lit += d * s * u_light_color[i];
        float shine = mix(32.0, 10.0, u_light_soft[i]);
        spec += pow(max(dot(n, normalize(l + v)), 0.0), shine) * 0.12 * s * u_light_color[i];
    }

    if (u_style == 4) {               // non-photo blue: white lit, tinted shade, never past the blue
        float level = dot(lit, vec3(0.2126, 0.7152, 0.0722));
        float t = 0.6 * (1.0 - cel(level, u_tones)) / (1.0 - (0.25 + 0.75 / 4.0));
        vec3 tone = mix(vec3(1.0), u_blue, t);
        if (abs(v_pick - u_selected) < 0.5) tone = mix(tone, u_accent, 0.25);
        o_color = vec4(tone, 1.0);
        return;
    }

    vec3 c;
    if (u_style == 3) {               // cel: the light level in bands, no highlight
        float level = dot(lit, vec3(0.2126, 0.7152, 0.0722));
        vec3 tint = lit / max(level, 1e-4);
        c = base * cel(level, u_tones) * mix(vec3(1.0), tint, 0.5);
    } else {
        c = base * lit + spec;
    }
    o_color = vec4(pow(c, vec3(1.0 / 2.2)), 1.0);
}
