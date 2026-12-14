#include "core/Scene.hpp"

namespace mannequin {

Scene default_scene() {
    Scene s;
    Figure f;
    f.name = "Figure 1";
    f.body = preset(Preset::AdultMale);
    s.figures.push_back(f);

    Light key;
    key.position = {1.5, 2.6, 2.2};   // front left, above head height
    key.intensity = 1.0;
    key.casts_shadow = true;
    s.lights.push_back(key);
    return s;
}

}  // namespace mannequin
