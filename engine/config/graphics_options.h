#pragma once
// Graphics options for world and car rendering, as in the original: the switch block at 0x700e70.. written by
// GraphicsQuality_Set 0x410ed0 (level 0..3) and Screen_PC_Customize_Graphics__ApplyOptionsToGlobals 0x416a40
// (individual switches). Plain data without Direct3D/OpenGL so presets, ini keys and tests need no device.
#include <optional>
#include <string>
#include <vector>

namespace nfsu {

struct GraphicsSettings {
    int headlights = 1;             // g_HeadlightsOption 0x700e80
    int road_reflection = 2;        // g_RoadReflectionOption 0x700e90: 0 off, 1 world, 2 world and cars
    bool car_reflection = true;     // g_ReflectionQuality 0x700e74 > 0: environment cubemap
    bool car_shadow = true;         // 0x700e7c > 0: shadow under the car
    bool motion_blur = true;        // OPT_MOTIONBLUR 0x700e98
    bool particles = true;          // 0x700ea8
    bool flares = true;             // light glow 0x700ea0
    bool texture_animation = true;  // 0x700ea4
    bool low_detail = false;        // 0x700eb0 < 2: every second particle is dropped
};

bool operator==(const GraphicsSettings& a, const GraphicsSettings& b);
inline bool operator!=(const GraphicsSettings& a, const GraphicsSettings& b) { return !(a == b); }

// GraphicsQuality_Set 0x410ed0: level 0..3 (gGraphicsQualityLevel 0x736334) sets the block.
//   0: everything off, 1: particles and world reflection, 2: headlights and car reflection, 3: motion blur on top.
GraphicsSettings graphics_preset(int level);

// Level 0..3 matching the values, otherwise -1 (custom mix as made on the graphics screen 0x416a40).
int graphics_preset_level(const GraphicsSettings& g);

// Names for ini and menus.
constexpr int kGraphicsPresetCount = 4;
const char* graphics_preset_name(int level);        // low, medium, high, ultra; nullptr outside 0..3
int parse_graphics_preset(const std::string& name); // -1 if unknown
const char* road_reflection_name(int value);        // off, world, world+cars; nullptr outside 0..2
int parse_road_reflection(const std::string& name); // -1 if unknown

// Keys in nfsu.ini (gfx_*): one list for settings and spelling checks.
const std::vector<const char*>& graphics_keys();
bool is_graphics_key(const std::string& key);
// Ini value of a key; nullopt if the key is unknown.
std::optional<std::string> graphics_key_value(const GraphicsSettings& g, const std::string& key);
// Sets a key from its ini value; false if the key is unknown or the value is invalid.
bool set_graphics_key(GraphicsSettings& g, const std::string& key, const std::string& value);

}  // namespace nfsu
