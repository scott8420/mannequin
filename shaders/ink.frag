#version 300 es
// Ink lines from depth and normals (SPEC 8): the figure's outer contour
// (mask edges), inner lines where forms overlap (depth jumps), and creases
// where parts meet (normal breaks). Drawn over the shaded or paper image.
precision highp float;
uniform sampler2D u_color;
uniform sampler2D u_normal;
uniform sampler2D u_depth;
uniform vec2 u_texel;         // 1 / size
uniform float u_weight;       // line width in pixels
uniform vec3 u_line;          // sRGB
uniform float u_near, u_far;
uniform int u_ortho;
uniform int u_on;             // 0: copy only
in vec2 v_uv;
out vec4 o_color;

float lin_depth(vec2 uv) {
    float d = texture(u_depth, uv).r;
    if (u_ortho == 1) return u_near + d * (u_far - u_near);
    float z = d * 2.0 - 1.0;
    return 2.0 * u_near * u_far / (u_far + u_near - z * (u_far - u_near));
}

void main() {
    vec4 base = texture(u_color, v_uv);
    if (u_on == 0) { o_color = base; return; }
    vec4 nc = texture(u_normal, v_uv);
    float dc = lin_depth(v_uv);
    float edge = 0.0;
    float r = max(u_weight * 0.5, 0.5);
    const vec2 dirs[8] = vec2[8](vec2(1, 0), vec2(-1, 0), vec2(0, 1), vec2(0, -1),
                                 vec2(0.7071, 0.7071), vec2(-0.7071, 0.7071), vec2(0.7071, -0.7071), vec2(-0.7071, -0.7071));
    for (int i = 0; i < 8; ++i) {
        vec2 uv = v_uv + dirs[i] * r * u_texel;
        vec4 ns = texture(u_normal, uv);
        float ds = lin_depth(uv);
        if (ns.a > 0.5 || nc.a > 0.5) {
            // Contour: figure against floor or sky; only the nearer side draws,
            // so the line sits on the figure's edge.
            if (abs(ns.a - nc.a) > 0.5) edge = max(edge, nc.a > 0.5 ? 1.0 : (ds < dc ? 1.0 : 0.0));
            else {
                float jump = (ds - dc) / dc;                     // the far side of a jump draws nothing
                if (jump > 0.03) edge = max(edge, smoothstep(0.03, 0.06, jump));
                float crease = 1.0 - dot(nc.xyz * 2.0 - 1.0, ns.xyz * 2.0 - 1.0);
                edge = max(edge, smoothstep(0.6, 0.9, crease) * 0.9);
            }
        }
    }
    vec3 line = u_line;
    o_color = vec4(mix(base.rgb, line, edge), max(base.a, edge));   // transparent exports keep the lines
}
