#pragma once
// Maps the graphics options from nfsu.ini to the render option structs. The switches act in shared code (City,
// RaceEffects, CarModel) and therefore work the same on Direct3D 9 and the OpenGL backend.
#include "config/graphics_options.h"
#include "fx/race_effects.h"
#include "scene/world_effects.h"

namespace nfsu::app {

inline WorldRenderOptions world_render_options(const GraphicsSettings& g) {
    WorldRenderOptions o;
    o.headlights = g.headlights;
    o.road_reflection = g.road_reflection;
    o.light_glow = g.flares ? 1 : 0;
    o.texture_animation = g.texture_animation ? 1 : 0;
    return o;
}

inline fx::EffectsOptions effects_options(const GraphicsSettings& g) {
    fx::EffectsOptions o;
    o.motion_blur = g.motion_blur;
    o.particles = g.particles;
    o.flares = g.flares;
    o.low_detail = g.low_detail;
    return o;
}

}  // namespace nfsu::app
