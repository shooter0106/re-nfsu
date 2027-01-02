// The train in the race (game/train.h): every car can hit it, traffic too, only a player starts it (0x428401).
#include <algorithm>

#include "game/race_simulation.h"

namespace nfsu {

void RaceSimulation::step_train(Train& train, bool running) {
    for (size_t p = 0; running && p < humans_; ++p) train.watch(*racers_[p].vehicle);
    train.step(step_);
}

}  // namespace nfsu
