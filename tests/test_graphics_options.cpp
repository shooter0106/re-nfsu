// Graphics options (config/graphics_options): preset from GraphicsQuality_Set 0x410ed0, ini keys and values.
#include <string>

#include "check.h"
#include "config/graphics_options.h"
#include "config/settings.h"

using namespace nfsu;
using nfsu::test::check;

namespace {

struct Expected {
    int level;
    int headlights;
    int road_reflection;
    bool car_reflection;
    bool motion_blur;
    bool particles;
    bool low_detail;
};

}  // namespace

NFSU_TEST(graphics_presets) {
    // Table from GraphicsQuality_Set 0x410ed0 (level stored in gGraphicsQualityLevel 0x736334).
    const Expected table[] = {
        {0, 0, 0, false, false, false, true},
        {1, 0, 1, true, false, true, true},
        {2, 1, 2, true, false, true, false},
        {3, 1, 2, true, true, true, false},
    };
    for (const Expected& e : table) {
        const GraphicsSettings g = graphics_preset(e.level);
        check(g.headlights == e.headlights && g.road_reflection == e.road_reflection &&
                  g.car_reflection == e.car_reflection && g.motion_blur == e.motion_blur &&
                  g.particles == e.particles && g.low_detail == e.low_detail,
              "preset " + std::to_string(e.level));
        check(g.car_shadow && g.flares && g.texture_animation,
              "shadow, light glow and texture animation are on at every level");
        check(graphics_preset_level(g) == e.level, "level read back: " + std::to_string(e.level));
        check(parse_graphics_preset(graphics_preset_name(e.level)) == e.level, "preset name round trip");
    }
    GraphicsSettings custom = graphics_preset(3);
    custom.headlights = 0;
    check(graphics_preset_level(custom) == -1, "custom mix is not a preset");
    check(GraphicsSettings{} == graphics_preset(3), "default is level 3 (everything on)");
    check(parse_graphics_preset("custom") == -1 && graphics_preset_name(-1) == nullptr, "unknown preset");
    check(parse_road_reflection("world+cars") == 2 && std::string(road_reflection_name(2)) == "world+cars",
          "road reflection names");
}

NFSU_TEST(graphics_settings_ini) {
    Settings s;
    check(graphics_key_value(s.graphics, "gfx_headlights").value_or("") == "1" &&
              graphics_key_value(s.graphics, "gfx_low_detail").value_or("") == "0",
          "default values in the ini");
    parse_settings("gfx_headlights = 0\ngfx_road_reflection = off\ngfx_motion_blur = 0\n"
                   "gfx_car_reflection = 0\ngfx_car_shadow = 0\ngfx_particles = 0\n"
                   "gfx_flares = 0\ngfx_texture_animation = 0\ngfx_low_detail = 1\n",
                   s);
    check(s.graphics.headlights == 0 && s.graphics.road_reflection == 0 && !s.graphics.car_reflection &&
              !s.graphics.car_shadow && !s.graphics.motion_blur && !s.graphics.particles && !s.graphics.flares &&
              !s.graphics.texture_animation && s.graphics.low_detail,
          "all gfx keys read");
    Settings invalid;
    parse_settings("gfx_motion_blur = 7\ngfx_road_reflection = nope\n", invalid);
    check(invalid.graphics == GraphicsSettings{}, "invalid values change nothing");

    Settings back;
    parse_settings(format_settings(s), back);
    check(back.graphics == s.graphics, "round trip through format_settings/parse_settings");
}
