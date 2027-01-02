#include "physics/contact_world.h"

#include <algorithm>
#include <cmath>

#include "physics/prop_body.h"
#include "physics/vehicle.h"

namespace nfsu {

ContactBodyKey ContactWorld::vehicle_key(const Vehicle& v) { return {ContactBodyKind::Vehicle, &v, 0}; }
ContactBodyKey ContactWorld::prop_key(const PropBody& p) { return {ContactBodyKind::Prop, &p, 0}; }
ContactBodyKey ContactWorld::polygon_key(uint32_t index) { return {ContactBodyKind::TrackPolygon, nullptr, index}; }
ContactBodyKey ContactWorld::train_key(const Train& t, uint32_t part) { return {ContactBodyKind::Train, &t, part}; }

ContactWorld::Pair& ContactWorld::find_or_add(const ContactBodyKey& a, const ContactBodyKey& b) {
    for (Pair& p : pairs_)
        if ((p.a == a && p.b == b) || (p.a == b && p.b == a)) return p;
    pairs_.push_back({a, b, false, false, -1.0e9});
    return pairs_.back();
}

const ContactWorld::Pair* ContactWorld::find(const ContactBodyKey& a, const ContactBodyKey& b) const {
    for (const Pair& p : pairs_)
        if ((p.a == a && p.b == b) || (p.a == b && p.b == a)) return &p;
    return nullptr;
}

const ContactWorld::Pair* ContactWorld::find(const Vehicle& a, const Vehicle& b) const {
    return find(vehicle_key(a), vehicle_key(b));
}

bool ContactWorld::touching(const Vehicle& a, const Vehicle& b) const {
    const Pair* p = find(a, b);
    return p && p->touching;
}

void ContactWorld::mark_touch(const ContactBodyKey& a, const ContactBodyKey& b, bool crash) {
    Pair& p = find_or_add(a, b);
    p.touching = true;
    p.last_touch = now_;
    if (crash) p.crash_mark = true;
}

void ContactWorld::forget(const ContactBodyKey& body) {
    pairs_.erase(std::remove_if(pairs_.begin(), pairs_.end(),
                                [&](const Pair& p) { return p.a == body || p.b == body; }),
                 pairs_.end());
}

void ContactWorld::mark_vehicle_touch(const Vehicle& v, const ContactBodyKey& other, bool crash) {
    Pair& p = find_or_add(vehicle_key(v), other);
    p.touching = true;
    p.last_touch = double(v.time_);
    if (crash) p.crash_mark = true;
}

bool ContactWorld::collide(Vehicle& a, Vehicle& b, float* impulse) {
    const ContactBodyKey ka = vehicle_key(a), kb = vehicle_key(b);
    if (!can_contact()) return false;
    Pair& p = find_or_add(ka, kb);
    const double now = double(std::max(a.time_, b.time_));
    const bool hit = Vehicle::collide(a, b, impulse);
    if (hit) {
        take_contact();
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
