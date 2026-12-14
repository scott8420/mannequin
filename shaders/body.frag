#version 300 es
// Wood / clay: wrapped diffuse from one light, a soft sky/ground fill, a little sheen.
precision mediump float;

uniform vec3 u_eye;
uniform vec3 u_light_pos;
uniform vec3 u_light_color;   // colour * intensity
uniform float u_ambient;
uniform vec3 u_base;
uniform float u_selected;     // joint index, -1 for none
uniform vec3 u_accent;

in vec3 v_world;
in vec3 v_normal;
in float v_pick;
out vec4 o_color;

void main() {
    vec3 n = normalize(v_normal);
    vec3 l = normalize(u_light_pos - v_world);
    vec3 v = normalize(u_eye - v_world);
    float diffuse = max(dot(n, l) * 0.85 + 0.15, 0.0);          // slight wrap, softer terminator
    float spec = pow(max(dot(n, normalize(l + v)), 0.0), 24.0) * 0.12;
    float hemi = mix(0.55, 1.0, n.y * 0.5 + 0.5);               // a bit darker facing the floor
    vec3 base = abs(v_pick - u_selected) < 0.5 ? mix(u_base, u_accent, 0.55) : u_base;
    vec3 c = base * (u_ambient * hemi + diffuse * u_light_color) + spec * u_light_color;
    o_color = vec4(pow(c, vec3(1.0 / 2.2)), 1.0);
}
