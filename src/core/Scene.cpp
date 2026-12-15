#include "core/Scene.hpp"
#include "core/Lighting.hpp"
#include "core/Skeleton.hpp"

namespace mannequin {

Scene default_scene() {
    Scene s;
    Figure f;
    f.name = "Figure 1";
    f.body = preset(Preset::AdultMale);
    s.figures.push_back(f);

    // A single key light, front left and above head height; it casts the shadow.
    const double stature = build_rest_skeleton(f.body).landmarks.crown;
    const LightRig rig = light_preset(LightPreset::Key, light_center(f, stature), f.placement.heading_deg, stature);
    s.lights = rig.lights;
    s.ambient = rig.ambient;
    return s;
}

}  // namespace mannequin
