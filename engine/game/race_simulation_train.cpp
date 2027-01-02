// The train in the race (game/train.h): every car can hit it, traffic too, only a player starts it (0x428401).
#include <algorithm>

#include "game/race_simulation.h"

namespace nfsu {

void RaceSimulation::step_train(Train& train, bool running) {
    for (size_t p = 0; running && p < humans_; ++p) train.watch(*racers_[p].vehicle);
    train.step(step_);
    if (traffic_) traffic_->collide(train);
    for (size_t i = 0; i < racers_.size(); ++i) {
        if (out_of_race(i)) continue;
        if (!contact_world_.can_contact()) break;
        const float hit = train.collide(*racers_[i].vehicle);
        if (hit <= 0) continue;
        contact_world_.take_contact();
        contact_world_.mark_vehicle_touch(*racers_[i].vehicle, ContactWorld::train_key(train), false);
        if (drag_ && running && can_crash(i)) drag_->impact(i, hit, CrashInto::Train);
        if (!human(i)) continue;
        player_impact_[i] = (std::max)(player_impact_[i], hit);
        if (hit > step_impact_[i]) step_impact_[i] = hit, step_wall_[i] = false;
    }
}

}  // namespace nfsu
