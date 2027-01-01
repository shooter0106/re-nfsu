// Low-speed rest handling of PhysicsMover::ApplyBottomOut 0x47ac00 with the test 0x47aa40:
// when the car is nearly stopped, upright, off the throttle and not in reset grace, the original either damps the
// remaining motion (state 1, factor 0x6b716c) or zeroes it and turns gravity off (state 2). The same routine is called
// from the simple physics (0x474ca0).
#include <cmath>
#include "physics/vehicle.h"

namespace nfsu {
namespace {

constexpr float kRestThrottle = 0.3f;     // 0x6cc7b4: throttle at or below this enters the check
constexpr float kRestMaxSpeed = 0.7f;     // 0x6b7170
constexpr float kRestMaxSpin = 0.7f;      // 0x6b7174
constexpr float kRestMaxTilt = 0.15f;     // 0x6b7178: |forward.z| and |left.z|
constexpr float kRestStopSpeed = 0.25f;   // 0x6b7180
constexpr float kRestStopSpin = 0.25f;    // 0x6b7184
constexpr float kRestDamp = 0.95f;        // 0x6b716c
constexpr float kRestSlow = 0.8f;         // 0x6cc95c: above this clears the reset timer
constexpr float kRestFlipZ = 0.1f;        // 0x6cc7b8? threshold for up.z in the flipped timer
constexpr int64_t kRestFlipTicks = 4000;  // 1.0 s, 0x6b7188

}  // namespace

// 0x47aa40: returns 0, 1 or 2; stores the state for the next call.
int Vehicle::rest_test() {
    const float throttle = throttle_;
    // MellowMover does not maintain wheels_on_ground_ during its substeps; its CarState count is not this state.
    const bool grounded = mover_ == Mover::Full && wheels_on_ground_ > 0 && body_.axis[2].z > 0.7f;
    // 0x47aa40: throttle wakes the rest state only in gear (CarState+0x398 != 1) and with a wheel down.
    const bool wheels_down = wheels_on_ground_ > 0;
    if (throttle > kRestThrottle && car_gear_ != 1 && wheels_down) {
        rest_state_ = 0;
        return 0;
    }
    const float speed = rigid::length(body_.vel);
    const float spin = rigid::length(body_.omega);
    if (speed > kRestMaxSpeed || spin > kRestMaxSpin) {
        rest_state_ = 0;
        return 0;
    }
    const bool upright = std::fabs(body_.axis[0].z) <= kRestMaxTilt && std::fabs(body_.axis[1].z) <= kRestMaxTilt &&
                         std::fabs(body_.axis[2].z) > 0.7f;
    if (!upright && grounded) {
        rest_state_ = 0;
        return 0;
    }
    if (reset_grace_active()) {
        rest_state_ = 0;
        return 0;
    }
    // 0x42aa70: wheels on the ground count as supported; without wheels a flat collision surface is needed.
    const bool supported = grounded || (mover_ == Mover::Full && reset_state_ == 2);
    if (!supported) {
        rest_state_ = 0;
        return 0;
    }
    if (speed <= kRestStopSpeed && spin <= kRestStopSpin) {
        rest_state_ = 2;
        return 2;
    }
    rest_state_ = 1;
    return 1;
}

// 0x47ac00: apply the rest state and return true when the caller must recompute auxiliaries without bump stops.
bool Vehicle::rest_stabilize() {
    const int state = rest_test();
    body_active_ = state != 2;  // [car+0x3c]+0x1d: 0x47ac00 clears it in state 2 only
    if (state == 0) {
        if (rigid::length(body_.vel) > kRestSlow) rest_timer_ = 0;
        body_.gravity = true;
        return false;
    }
    if (state == 1) {
        body_.momentum = body_.momentum * kRestDamp;
        body_.ang_momentum = body_.ang_momentum * kRestDamp;
        if (mover_ == Mover::Full)
            for (Wheel& w : w_) w.omega *= kRestDamp;
        if (rigid::length(body_.vel) > kRestSlow) rest_timer_ = 0;
        body_.gravity = true;
        return true;
    }
    body_.momentum = body_.ang_momentum = {};
    if (mover_ == Mover::Full && wheels_on_ground_ > 0)
        for (Wheel& w : w_) w.omega = 0;
    if (body_.axis[2].z < kRestFlipZ) {
        if (rest_timer_ == 0) rest_timer_ = ticks();
        // The original requests a reset after 1 s on the side or roof through 0x428080.
        if (ticks() - rest_timer_ > kRestFlipTicks) {
            rest_reset_ = true;
            rest_timer_ = ticks();
        }
    } else {
        rest_timer_ = 0;
    }
    body_.gravity = false;
    return true;
}

}  // namespace nfsu
