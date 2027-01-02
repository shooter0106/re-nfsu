#pragma once
// Persistent list of collision body pairs (Speed.exe 1.4: CollisionBodyWitness list 0x779be0, created by
// DynamicCollisionBody::MaybeCreateWitness 0x469770, expired by 0x467300, contact counts by 0x467220/0x4672a0).
// A pair stays while the two bodies touch or within the contact hold, and remembers its crash mark.
#include <cstddef>
#include <vector>

namespace nfsu {

class Vehicle;

class ContactWorld {
public:
    struct Pair {
        Vehicle* a = nullptr;
        Vehicle* b = nullptr;
        bool touching = false;      // BeginCollision is active
        bool crash_mark = false;    // witness +0x10: short crash arm until the bodies part
        double last_touch = -1.0e9; // seconds
    };

    // Tests one car pair, creates or updates its witness and resolves the contact with Vehicle::collide.
    bool collide(Vehicle& a, Vehicle& b, float* impulse = nullptr);
    // Ages active contacts: turned off after 0.3 s without a new one (0x7000d8), drops long-dead witnesses.
    void end_frame(double now);
    // Expires a witness outright (test / simulation reset).
    void clear();

    [[nodiscard]] const Pair* find(const Vehicle& a, const Vehicle& b) const;
    [[nodiscard]] bool touching(const Vehicle& a, const Vehicle& b) const;
    [[nodiscard]] size_t size() const { return pairs_.size(); }
    [[nodiscard]] const std::vector<Pair>& pairs() const { return pairs_; }

private:
    Pair& find_or_add(Vehicle* a, Vehicle* b);
    std::vector<Pair> pairs_;
};

}  // namespace nfsu
