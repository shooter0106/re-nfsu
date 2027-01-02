#pragma once
// Persistent list of collision body pairs (Speed.exe 1.4: CollisionBodyWitness list 0x779be0, created by
// DynamicCollisionBody::MaybeCreateWitness 0x469770, expired by 0x467300, contact counts by 0x467220/0x4672a0).
// A pair stays while the two bodies touch or within the contact hold, and remembers its crash mark.
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "core/math.h"

namespace nfsu {

class Vehicle;
class PropBody;
class Train;
class TrackCollision;

enum class ContactBodyKind : uint8_t { Vehicle, Prop, TrackPolygon, Train };

struct ContactBodyKey {
    ContactBodyKind kind = ContactBodyKind::Vehicle;
    const void* pointer = nullptr;
    uint32_t index = 0;  // polygon index for TrackPolygon; 0 otherwise
    bool operator==(const ContactBodyKey& o) const {
        return kind == o.kind && pointer == o.pointer && index == o.index;
    }
};

class ContactWorld {
public:
    struct Pair {
        ContactBodyKey a;
        ContactBodyKey b;
        bool touching = false;      // BeginCollision is active
        bool crash_mark = false;    // witness +0x10: short crash arm until the bodies part
        double last_touch = -1.0e9; // seconds
    };

    static ContactBodyKey vehicle_key(const Vehicle& v);
    static ContactBodyKey prop_key(const PropBody& p);
    static ContactBodyKey polygon_key(uint32_t index);
    static ContactBodyKey train_key(const Train& t);

    // Tests one car pair, creates or updates its witness and resolves the contact with Vehicle::collide.
    bool collide(Vehicle& a, Vehicle& b, float* impulse = nullptr);
    // One global pass over the stepped racers: road/ceilings/walls and car-car contacts are taken earliest first
    // with the shared contact budget. on_car_hit reports a resolved car pair.
    void resolve_track_and_cars(const TrackCollision& collision, const std::vector<Vehicle*>& cars,
                                const std::function<void(Vehicle&, Vehicle&, float)>& on_car_hit);
    // Marks a touch of any two bodies in the current frame.
    void mark_touch(const ContactBodyKey& a, const ContactBodyKey& b, bool crash = false);
    void mark_vehicle_touch(const Vehicle& v, const ContactBodyKey& other, bool crash = false);
    // Global contact budget of one frame: at most 20 contacts (0x700e5c), shared by track, cars, props and train.
    [[nodiscard]] bool can_contact() const { return contacts_left_ > 0; }
    bool take_contact() {
        if (contacts_left_ <= 0) return false;
        --contacts_left_;
        return true;
    }
    // Ages active contacts: turned off after 0.3 s without a new one (0x7000d8), drops long-dead witnesses.
    void begin_frame(double now) {
        now_ = now;
        contacts_left_ = kContactsPerFrame;
    }
    void end_frame(double now);
    // Expires a witness outright (test / simulation reset).
    void clear();

    [[nodiscard]] const Pair* find(const Vehicle& a, const Vehicle& b) const;
    [[nodiscard]] const Pair* find(const ContactBodyKey& a, const ContactBodyKey& b) const;
    [[nodiscard]] bool touching(const Vehicle& a, const Vehicle& b) const;
    [[nodiscard]] size_t size() const { return pairs_.size(); }
    [[nodiscard]] const std::vector<Pair>& pairs() const { return pairs_; }

private:
    Pair& find_or_add(const ContactBodyKey& a, const ContactBodyKey& b);
    static constexpr int kContactsPerFrame = 20;  // 0x700e5c
    std::vector<Pair> pairs_;
    double now_ = 0;
    int contacts_left_ = kContactsPerFrame;
};

}  // namespace nfsu
