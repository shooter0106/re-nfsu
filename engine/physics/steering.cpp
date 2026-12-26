#include "physics/steering.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "physics/dynamics_tables.h"

namespace nfsu {
namespace {

constexpr float kRadToDeg = 57.2958f;         // 0x6cc9f4
constexpr float kSteerThrottleMix = 0.8f;     // 0x6b7384
constexpr float kCounterOnDeg = 7.0f;         // 0x70013c
constexpr float kCounterOffDeg = 5.0f;        // 0x700140
constexpr float kCounterOnSpeed = 13.4108f;   // 0x700148
constexpr float kCounterOffSpeed = 17.8811f;  // 0x70014c
constexpr float kLimitHoldInput = 0.5f;       // 0x6b7388
constexpr float kSteerMaxDeg = 45.0f;         // 0x6cc948
constexpr float kSteerRateBase = 110.0f;      // 0x6b7380
constexpr float kSteerDeadDeg = 1.0f;         // 0x6b7390
constexpr float kSteerCollisionTime = 1.0f;   // 0x6b7394
constexpr float kSteerTopSpeedShare = 0.7f;   // 0x6cca04
constexpr float kCounterCollisionMix = 0.6666667f;  // 0x6ccc98

// Own replacements for the executable steering tables forbidden by the table policy (docs/physics/spec.md):
// direct steering 0x705f5c and the collision factor 0x705fe0.
constexpr float kDirectSteerFloorDeg = 7.0f;
constexpr float kDirectSteerSqrt = 0.3687f;
constexpr float kDirectSteerLinear = 0.02507f;
constexpr float kCollisionSteerRamp = 0.7f;
constexpr float kCollisionSteerMin = 0.2f;
constexpr float kCollisionSteerSpan = 0.8f;

float direct_steer_limit(float speed) {
    const float v = std::max(0.0f, speed);
    return std::max(kDirectSteerFloorDeg,
                    kSteerMaxDeg / (1.0f + kDirectSteerSqrt * std::sqrt(v) + kDirectSteerLinear * v));
}

float collision_steer_factor(float elapsed) {
    const float x = std::clamp(elapsed / kCollisionSteerRamp, 0.0f, 1.0f);
    return kCollisionSteerMin + kCollisionSteerSpan * (x * x * (3.0f - 2.0f * x));
}

}  // namespace

// 0x460a80: angle limit from speed, pedals and the averaged input.
float Steering::base_limit_deg(const SteeringFrame& f, float average) const {
    const float v = f.forward_speed;
    const float pedals = 1.0f - ((f.throttle + 1.0f) - (f.handbrake + f.brake) * 0.5f) * 0.5f;
    return dyn::kSteerInput(std::fabs(average)) *
           ((pedals * dyn::kSteerSpeed(v) * kSteerThrottleMix + 1.0f) * dyn::kSteerMax(v));
}

void Steering::update(const SteeringFrame& f, float ratio) {
    const float input = std::clamp(f.input, -1.0f, 1.0f);
    const float average = input_.add(input, f.now);

    // Direct mode [0x736514] bypasses the table limit and the rate history.
    float limit = f.direct_steer ? direct_steer_limit(f.forward_speed) : base_limit_deg(f, average);

    // Collision stamp [[car+0x3c]+0x14c]: 0x460a80 scales the limit for 1 s after a body contact, relative to
    // 0.7 of the theoretical top speed. Uses the smooth ramp instead of table 0x705fe0.
    float collision_factor = 0.0f;
    if (!f.direct_steer && f.collision_age >= 0.0f && f.collision_age < kSteerCollisionTime) {
        const float ratio_to_top = f.forward_speed / (f.top_speed * kSteerTopSpeedShare);
        const float speed_factor = ratio_to_top <= 1.0f ? ratio_to_top : 1.0f;
        collision_factor = collision_steer_factor(f.collision_age);
        limit = ((1.0f - collision_factor) * (1.0f - speed_factor) + collision_factor) * limit;
    }

    const float slip_deg = std::fabs(f.slip_angle * kRadToDeg);
    if (!countersteer_) {
        if (slip_deg > kCounterOnDeg && f.speed >= kCounterOnSpeed) countersteer_ = true;
    } else if (slip_deg < kCounterOffDeg || f.speed < kCounterOffSpeed) {
        countersteer_ = false;
    }
    if (f.input * f.slip_angle < 0) {
        // Counter steering: the limit follows the slip angle (drift 0x705f34, else 0x705f20).
        if (countersteer_ || slip_deg > limit) {
            const float k = f.direct_steer ? 1.0f
                                           : (f.drift ? dyn::kCounterSteer : dyn::kCounterSteerStreet)(
                                                 std::fabs(f.input));
            limit = (collision_factor * kCounterCollisionMix + 1.0f) * k * slip_deg;
            if (k * kSteerMaxDeg < limit) limit = k * kSteerMaxDeg;
        }
    } else if (!f.direct_steer) {
        // 0x460d74: while the key is held the limit does not drop (decay 0x6b738c = 0 degrees/s).
        if (std::fabs(average) >= kLimitHoldInput && limit <= limit_prev_) limit = limit_prev_;
    }
    if (limit >= kSteerMaxDeg) limit = kSteerMaxDeg;
    limit_prev_ = limit;

    // 0x460970: target = limit * input * phys+0x270, capped at 45 on the upper side.
    float target = limit * input * ratio;
    if (target >= kSteerMaxDeg) target = kSteerMaxDeg;

    float next;
    if (!f.direct_steer) {
        // 0x460de0: steering rate in degrees/s.
        const float in_rate = f.dt > 0 ? std::fabs((input - input_prev_) / f.dt) : 0.0f;
        const float rate = dyn::kSteerRateInput(std::fabs(average)) *
                           input_rate_.add(dyn::kSteerRate(in_rate), f.now) *
                           dyn::kSteerSpeed(f.forward_speed) * kSteerRateBase;
        const float step = rate * f.dt;
        next = std::max(std::min(target, degrees_ + step), degrees_ - step);
        if (std::fabs(next) < kSteerDeadDeg) next = 0;
    } else {
        next = target;
    }
    input_prev_ = input;
    // Driver+0x70 is a short (65536 = 360 degrees).
    const int units = static_cast<int>(next * 65536.0f) / 360;
    degrees_ = static_cast<float>(static_cast<int16_t>(units)) * (360.0f / 65536.0f);
}

}  // namespace nfsu
