#pragma once
#include <cstdint>

namespace nfsu {

// Der Zufallszahlengeber des Originals (globaler Zustand 0x6f227c, z. B. in 0x564a80, 0x46d760, 0x51c569):
// liefert den alten Zustand und schaltet weiter.
inline uint32_t xorshift_next(uint32_t& state) {
    const uint32_t u = state;
    const uint32_t v = u ^ 0x1d872b41u;
    const uint32_t w = (v >> 5) ^ v;
    state = (w << 27) ^ w ^ v;
    return u;
}

// Global generators of the game: 0x6f227c (bRandomFloat 0x564a80) and Race+0x2d0 (0x46d760).
inline uint32_t& global_random_state() {
    static uint32_t state = 0x12345678u;
    return state;
}

inline uint32_t& shift_random_state() {
    static uint32_t state = 0x2d0u;
    return state;
}

inline float random_float(float range) {
    const uint32_t u = xorshift_next(global_random_state());
    return static_cast<float>(u % 0x7fffffffu) * 4.65661e-10f * range;
}

inline float shift_random_range(float lo, float hi) {
    const uint32_t u = xorshift_next(shift_random_state());
    return static_cast<float>(u % 0x7fffffffu) * 4.65661e-10f * (hi - lo) + lo;
}

inline void seed_shift_rng_from_global() {
    shift_random_state() = xorshift_next(global_random_state()) % 0x7fffffffu;
}

inline void reset_random_state(uint32_t global = 0x12345678u, uint32_t shift = 0x2d0u) {
    global_random_state() = global;
    shift_random_state() = shift;
}

}  // namespace nfsu
