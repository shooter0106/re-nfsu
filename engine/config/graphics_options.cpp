#include "config/graphics_options.h"

#include <algorithm>

namespace nfsu {
namespace {

constexpr const char* kPresetNames[kGraphicsPresetCount] = {"low", "medium", "high", "ultra"};
constexpr const char* kRoadReflectionNames[3] = {"off", "world", "world+cars"};

}  // namespace

bool operator==(const GraphicsSettings& a, const GraphicsSettings& b) {
    return a.headlights == b.headlights && a.road_reflection == b.road_reflection &&
           a.car_reflection == b.car_reflection && a.car_shadow == b.car_shadow && a.motion_blur == b.motion_blur &&
           a.particles == b.particles && a.flares == b.flares && a.texture_animation == b.texture_animation &&
           a.low_detail == b.low_detail;
}

GraphicsSettings graphics_preset(int level) {
    level = std::clamp(level, 0, kGraphicsPresetCount - 1);
    GraphicsSettings g;
    g.headlights = level >= 2 ? 1 : 0;
    g.road_reflection = level == 0 ? 0 : level == 1 ? 1 : 2;
    g.car_reflection = level >= 1;
    g.car_shadow = true;         // 0x700e7c is 1 (level 0/1) or 2 (level 2/3), always on
    g.motion_blur = level == 3;  // OPT_MOTIONBLUR only at level 3
    g.particles = level >= 1;    // 0x700ea8 from level 1 on
    g.flares = true;             // 0x700ea0 is 1 at every level
    g.texture_animation = true;  // 0x700ea4 is 1 at every level
    g.low_detail = level < 2;    // 0x700eb0 is 1 (level 0/1) or 3 (level 2/3), low detail below 2
    return g;
}

int graphics_preset_level(const GraphicsSettings& g) {
    for (int level = 0; level < kGraphicsPresetCount; ++level)
        if (g == graphics_preset(level)) return level;
    return -1;
}

const char* graphics_preset_name(int level) {
    return level >= 0 && level < kGraphicsPresetCount ? kPresetNames[level] : nullptr;
}

int parse_graphics_preset(const std::string& name) {
    for (int level = 0; level < kGraphicsPresetCount; ++level)
        if (name == kPresetNames[level]) return level;
    return -1;
}

const char* road_reflection_name(int value) {
    return value >= 0 && value <= 2 ? kRoadReflectionNames[value] : nullptr;
}

int parse_road_reflection(const std::string& name) {
    for (int value = 0; value <= 2; ++value)
        if (name == kRoadReflectionNames[value]) return value;
    return -1;
}

const std::vector<const char*>& graphics_keys() {
    static const std::vector<const char*> keys = {
        "gfx_headlights", "gfx_road_reflection", "gfx_car_reflection", "gfx_car_shadow",
        "gfx_motion_blur", "gfx_particles",      "gfx_flares",         "gfx_texture_animation",
        "gfx_low_detail"};
    return keys;
}

bool is_graphics_key(const std::string& key) {
    for (const char* k : graphics_keys())
        if (key == k) return true;
    return false;
}

std::optional<std::string> graphics_key_value(const GraphicsSettings& g, const std::string& key) {
    if (key == "gfx_headlights") return g.headlights ? "1" : "0";
    if (key == "gfx_road_reflection") return road_reflection_name(std::clamp(g.road_reflection, 0, 2));
    if (key == "gfx_car_reflection") return g.car_reflection ? "1" : "0";
    if (key == "gfx_car_shadow") return g.car_shadow ? "1" : "0";
    if (key == "gfx_motion_blur") return g.motion_blur ? "1" : "0";
    if (key == "gfx_particles") return g.particles ? "1" : "0";
    if (key == "gfx_flares") return g.flares ? "1" : "0";
    if (key == "gfx_texture_animation") return g.texture_animation ? "1" : "0";
    if (key == "gfx_low_detail") return g.low_detail ? "1" : "0";
    return std::nullopt;
}

bool set_graphics_key(GraphicsSettings& g, const std::string& key, const std::string& value) {
    if (key == "gfx_road_reflection") {
        const int v = parse_road_reflection(value);
        if (v < 0) return false;
        g.road_reflection = v;
        return true;
    }
    if (value != "0" && value != "1") return false;
    const bool on = value == "1";
    if (key == "gfx_headlights") {
        g.headlights = on ? 1 : 0;
        return true;
    }
    if (key == "gfx_car_reflection") {
        g.car_reflection = on;
        return true;
    }
    if (key == "gfx_car_shadow") {
        g.car_shadow = on;
        return true;
    }
    if (key == "gfx_motion_blur") {
        g.motion_blur = on;
        return true;
    }
    if (key == "gfx_particles") {
        g.particles = on;
        return true;
    }
    if (key == "gfx_flares") {
        g.flares = on;
        return true;
    }
    if (key == "gfx_texture_animation") {
        g.texture_animation = on;
        return true;
    }
    if (key == "gfx_low_detail") {
        g.low_detail = on;
        return true;
    }
    return false;
}

}  // namespace nfsu
