#pragma once
// Persistent list of collision body pairs (Speed.exe 1.4: CollisionBodyWitness list 0x779be0, created by
// DynamicCollisionBody::MaybeCreateWitness 0x469770, expired by 0x467300, contact counts by 0x467220/0x4672a0).
// A pair stays while the two bodies touch or within the contact hold, and remembers its crash mark.
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "core/math.h"
#include "physics/body_contact.h"
#include "physics/convex_hull.h"
#include "physics/road_contacts.h"

namespace nfsu {

class Vehicle;
class PropBody;
class Train;
class TrackCollision;

// One train part in the global queue: its hull and the way from the previous to the current frame.
struct TrainPartPath {
    const ConvexHull* hull = nullptr;
    BodyPath path;
};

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
    static ContactBodyKey train_key(const Train& t, uint32_t part = 0);

    // Tests one car pair, creates or updates its witness and resolves the contact with Vehicle::collide.
    bool collide(Vehicle& a, Vehicle& b, float* impulse = nullptr);
    using TrainPartPath = nfsu::TrainPartPath;
    // Results of the global earliest-first contact pass. The physics of each contact is already applied.
    struct ContactCallbacks {
        std::function<void(Vehicle&, Vehicle&, float)> car_hit;
        std::function<void(Vehicle&, PropBody&, const PropContact&, bool was_standing, float car_speed)>
            car_prop_hit;
        std::function<void(PropBody&, PropBody&)> prop_hit;
        std::function<void(Vehicle&, float)> train_hit;
    };
    // One global pass over all bodies that moved this frame: road/ceilings/walls, car-car, car-prop, prop-prop,
    // prop-track and car-train contacts are taken earliest first with the shared contact budget (20, 2 per pair).
    void resolve_contacts(const TrackCollision& collision, const std::vector<Vehicle*>& cars,
                          const std::vector<PropBody*>& props, const std::vector<TrainPartPath>& train_parts,
                          float dt, const Train* train, const ContactCallbacks& callbacks);
    // Marks a touch of any two bodies in the current frame.
    void mark_touch(const ContactBodyKey& a, const ContactBodyKey& b, bool crash = false);
    // Forgets every pair of a body that is gone (a prop put back or removed).
    void forget(const ContactBodyKey& body);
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
