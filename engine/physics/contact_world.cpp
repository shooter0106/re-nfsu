#include "physics/contact_world.h"

#include <algorithm>
#include <cmath>

#include "physics/vehicle.h"

namespace nfsu {

ContactWorld::Pair& ContactWorld::find_or_add(Vehicle* a, Vehicle* b) {
    for (Pair& p : pairs_)
        if ((p.a == a && p.b == b) || (p.a == b && p.b == a)) return p;
    pairs_.push_back({a, b, false, false, -1.0e9});
    return pairs_.back();
}

const ContactWorld::Pair* ContactWorld::find(const Vehicle& a, const Vehicle& b) const {
    for (const Pair& p : pairs_)
        if ((p.a == &a && p.b == &b) || (p.a == &b && p.b == &a)) return &p;
    return nullptr;
}

bool ContactWorld::touching(const Vehicle& a, const Vehicle& b) const {
    const Pair* p = find(a, b);
    return p && p->touching;
}

bool ContactWorld::collide(Vehicle& a, Vehicle& b, float* impulse) {
    Pair& p = find_or_add(&a, &b);
    const double now = double(std::max(a.time_, b.time_));
    const bool hit = Vehicle::collide(a, b, impulse);
    if (hit) {
        p.touching = true;
        p.last_touch = now;
        p.crash_mark = a.crash_partner_ == &b || b.crash_partner_ == &a;
    } else {
        if (now - p.last_touch > 0.3) p.touching = false;
        if (a.crash_partner_ != &b && b.crash_partner_ != &a) p.crash_mark = false;
    }
    return hit;
}

void ContactWorld::end_frame(double now) {
    for (Pair& p : pairs_) {
        if (p.touching && now - p.last_touch > 0.3) p.touching = false;
        if (!p.touching && now - p.last_touch > 1.0) p.crash_mark = false;
    }
    pairs_.erase(std::remove_if(pairs_.begin(), pairs_.end(),
                                [now](const Pair& p) { return !p.touching && now - p.last_touch > 30.0; }),
                 pairs_.end());
}

void ContactWorld::clear() {
    pairs_.clear();
}

}  // namespace nfsu
