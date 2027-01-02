// One physics step of the race: the controls of every racer, its step, the walls and car against car.
#include <algorithm>
#include <vector>

#include "game/race_simulation.h"

namespace nfsu {
namespace {

// AI commands to the driving physics: the same steering direction (both positive = heading grows = left, y left).
// Reverse: with the automatic Vehicle puts in reverse gear at a standstill with the brake and then swaps throttle
// and brake (vehicle.cpp update_gearbox), so the wish for throttle goes on the brake.
VehicleControls to_vehicle(const DriveControls& d) {
    VehicleControls v;
    v.steer = std::clamp(d.steer, -1.0f, 1.0f);
    v.wheel_angle = d.wheel_angle;
    v.reverse_gear = d.reverse_gear;
    if (d.reverse) {
        v.brake = d.throttle;
    } else {
        v.throttle = d.throttle;
        v.brake = d.brake;
    }
    v.automatic = true;
    return v;
}

}  // namespace

// 0x44b378: the players (also those of another game), drag races and cars that are out of the race use the full
// physics, the opponents the simple one. They start with the full one, because until the start its time never runs down
// (0x44b372).
void RaceSimulation::choose_mover(size_t i, bool running) {
    SimRacer& r = racers_[i];
    if (!running) r.mover.full_for_a_while();
    const bool full = human(i) || r.remote || drag_ || race_->racer(i).finished || out_of_race(i);
    r.mover.update(*r.vehicle, full ? Mover::Full : Mover::Mellow, static_cast<float>(step_));
}

void RaceSimulation::physics_step(bool running) {
    const auto step = static_cast<float>(step_);
    update_slipstream();
    update_catch_up();
    if (traffic_) traffic_->obstacles(obstacles_);
    forecasts_.clear();
    if (traffic_ && drag_) traffic_->forecast(forecasts_);
    if (train_ && drag_) train_->forecast(forecasts_);
    update_rivals();
    contact_world_.begin_frame(double(clock_) + step);
    std::vector<size_t> stepped;
    std::vector<Vehicle*> stepped_vehicles;
    for (size_t i = 0; i < racers_.size(); ++i)
        if (step_racer(i, running, step)) {
            stepped.push_back(i);
            if (!out_of_race(i)) stepped_vehicles.push_back(racers_[i].vehicle.get());
        }
    if (traffic_) traffic_->step(step, racer_view(), running, true);
    if (traffic_)
        for (size_t k = 0; k < traffic_->size(); ++k)
            if (traffic_->visible(k)) stepped_vehicles.push_back(traffic_->car(k).vehicle.get());
    if (train_) step_train(*train_, running);
    std::vector<ContactWorld::TrainPartPath> train_parts;
    if (train_) train_->contact_parts(step, train_parts);
    if (props_) props_->prepare(stepped_vehicles, step);
    const std::vector<PropBody*> prop_bodies = props_ ? props_->awake_bodies() : std::vector<PropBody*>{};
    for (RoadRacer& r : rivals_) r.touches.clear();
    const auto traffic_index = [&](Vehicle* v) -> size_t {
        if (!traffic_) return size_t(-1);
        for (size_t k = 0; k < traffic_->size(); ++k)
            if (traffic_->visible(k) && traffic_->car(k).vehicle.get() == v) return k;
        return size_t(-1);
    };
    const auto car_number = [&](Vehicle* v) -> size_t {
        for (const size_t i : stepped)
            if (racers_[i].vehicle.get() == v) return i;
        const size_t k = traffic_index(v);
        return k == size_t(-1) ? 0 : racers_.size() + k;
    };
    if (collision_) {
        ContactWorld::ContactCallbacks callbacks;
        callbacks.car_hit = [&](Vehicle& a, Vehicle& b, float j) {
            size_t ia = racers_.size(), ib = racers_.size();
            for (const size_t i : stepped) {
                if (racers_[i].vehicle.get() == &a) ia = i;
                if (racers_[i].vehicle.get() == &b) ib = i;
            }
            const size_t ta = traffic_index(&a), tb = traffic_index(&b);
            if (ia != racers_.size() && ib != racers_.size()) {
                if (out_of_race(ia) || out_of_race(ib)) return;
                car_contact(ia, ib, j, running);
                return;
            }
            if (ia != racers_.size() || ib != racers_.size()) {
                const size_t ir = ia != racers_.size() ? ia : ib;
                const size_t kt = ta != size_t(-1) ? ta : tb;
                if (kt == size_t(-1) || out_of_race(ir)) return;
                ++traffic_contacts_;
                if (drag_ && running && can_crash(ir)) drag_->impact(ir, j, CrashInto::Car);
                if (human(ir)) {
                    player_impact_[ir] = (std::max)(player_impact_[ir], j);
                    if (ir == 0) step_traffic_hit_ = (std::max)(step_traffic_hit_, j);
                    if (j > step_impact_[ir]) step_impact_[ir] = j, step_wall_[ir] = false;
                }
                traffic_->hit_car(kt, human(ir));
                return;
            }
            if (ta != size_t(-1) && tb != size_t(-1) && ta != tb) {
                if (traffic_->car(ta).state == TrafficState::Hit)
                    traffic_->mutable_car(tb).struck();
                else if (traffic_->car(tb).state == TrafficState::Hit)
                    traffic_->mutable_car(ta).struck();
            }
        };
        callbacks.car_prop_hit = [&](Vehicle& v, PropBody& body, const PropContact& contact, bool was_standing,
                                     float car_speed) {
            PropHit hit;
            if (props_ && props_->record_car_touch(body, contact, was_standing, car_number(&v), hit)) {
                hit.car_speed = car_speed;
                if (prop_hits_.size() < kKeptContacts) prop_hits_.push_back(hit);
            }
        };
        callbacks.prop_hit = [&](PropBody&, PropBody&) {};
        callbacks.train_hit = [&](Vehicle& v, float hit) {
            const size_t kt = traffic_index(&v);
            if (kt != size_t(-1)) {
                traffic_->hit_car(kt, false);
                return;
            }
            for (const size_t ir : stepped)
                if (racers_[ir].vehicle.get() == &v) {
                    if (drag_ && running && can_crash(ir)) drag_->impact(ir, hit, CrashInto::Train);
                    if (human(ir)) {
                        player_impact_[ir] = (std::max)(player_impact_[ir], hit);
                        if (hit > step_impact_[ir]) step_impact_[ir] = hit, step_wall_[ir] = false;
                    }
                    return;
                }
        };
        contact_world_.resolve_contacts(*collision_, stepped_vehicles, prop_bodies, train_parts, step,
                                        train_ ? &*train_ : nullptr, callbacks);
    }
    for (const size_t i : stepped) {
        SimRacer& r = racers_[i];
        wall_contacts_ += r.vehicle->wall_contacts();
        const float wall = r.vehicle->wall_impulse();
        if (human(i) && wall > step_impact_[i]) step_impact_[i] = wall, step_wall_[i] = true;
        if (drag_) {
            const bool racing = running && can_crash(i);
            if (racing) drag_->impact(i, (std::max)(wall, r.vehicle->road_impulse()), CrashInto::Wall);
            drag_->after_step(i, racing && !race_->racer(i).finished);
        }
    }
    if (plane_) step_plane(*plane_);
    if (props_) {
        std::vector<Vec3> viewers;
        viewers.reserve(humans_);
        for (size_t p = 0; p < humans_; ++p) viewers.push_back(racers_[p].vehicle->position());
        props_->finish(step, viewers);
    }
    contact_world_.end_frame(double(clock_) + step);
    collect_body_contacts();
    for (SimRacer& r : racers_) {
        const EndTouches touched = r.vehicle->take_end_touches();
        r.front_touch.update(touched.front, step_);
        r.rear_touch.update(touched.rear, step_);
    }
    clock_ += step;
    for (size_t p = 0; p < humans_; ++p)
        if (drift_[p]) update_drift(p);
    update_style();
    step_impact_ = {};
}

bool RaceSimulation::step_racer(size_t i, bool running, float step) {
    SimRacer& r = racers_[i];
    if (out_of_race(i)) {
        r.knocked_for += step;
        if (r.knocked_for >= kKnockoutFade) return false;  // gone: no driving physics any more
    }
    if (r.remote) r.remote->before_step(*r.vehicle, step);
    // Before the start PhysicsMover 0x477e09 holds every car by its impulse (Vehicle::set_pre_race); the player can
    // give gas meanwhile, the drive turns freely. Set before the drivers: the check driver plans with a copy.
    r.vehicle->set_pre_race(!running);
    // Race::SetRaceStage 0x434b50 enables the start line for every race mode before the start.
    r.vehicle->set_start_line(!running);
    VehicleControls c = racer_controls(i, running, step);
    r.last_controls = c;
    if (running && r.ai && !human(i)) update_rubber_band(i);
    if (running && r.ai) add_ai_nitrous(r, c, step);
    choose_mover(i, running);
    r.vehicle->step(c, step);
    if (i == 0 && running) player_meters_ += state_of(0).speed() * step;
    return true;
}

// What racer i drives with in this step: the other game, the drag rules, the AI, the check driver or the player.
VehicleControls RaceSimulation::racer_controls(size_t i, bool running, float step) {
    const SimRacer& r = racers_[i];
    VehicleControls c;
    VehicleControls& held = player_controls_[human(i) ? i : 0];
    if (r.remote) {
        c = r.remote->controls();
    } else if (drag_) {
        c = drag_->controls(i, held, running, race_->racer(i).finished, step);
        if (human(i)) held.shift = 0, held.nitrous = false;
    } else if (r.ai) {
        c = to_vehicle(r.ai->update(state_of(i), step, running));
    } else if (r.pilot) {
        if (running) c = r.pilot->drive(*r.vehicle);
    } else {
        c = held;
        held.shift = 0;
        held.nitrous = false;
    }
    if (running) return c;
    if (i == 0 && c.nitrous) step_purge_ = true;
    c.shift = 0;
    c.nitrous = false;
    if (r.ai || r.pilot) {
        // Own rule for the AI and the check driver: stand on the handbrake in the countdown. The brake alone would put
        // in reverse gear at a standstill (0x461a60) and roll backwards within what 0x477e09 lets through.
        c.throttle = 0;
        c.brake = 0;
        c.handbrake = 1;
    }
    return c;
}

// Nitrous of the AI (0x44cac0 with the waiting time 0x462b30): all four wheels on the ground (+0x3cc == 4), at least
// second gear ([0x700784] on the street), the waiting time of the skill is over. Not rebuilt: the look for a wall per
// contact (0x466500), 0x44cb90 and 0x44cca0 (not read) and the release on the last straight. While it passes somebody
// only the waiting time counts (0x44f6c0).
void RaceSimulation::add_ai_nitrous(SimRacer& r, VehicleControls& c, float step) {
    r.nitro_wait += step;
    const Vehicle& v = *r.vehicle;
    const bool ready = v.wheels_on_ground() == 4 && v.gear() >= 2;
    if (v.nitrous_on())
        c.nitrous = true;  // held while burning (0x431c0f)
    else if (v.nitrous_left() > 0 && (ready || r.ai->wants_nitrous()) &&
             r.nitro_wait >= ai_tuning_.nitro_wait(r.skill)) {
        c.nitrous = true;
        r.nitro_wait = 0;
    }
}

// Car against car after all steps (Vehicle::collide), every pair once.
void RaceSimulation::collide_cars(bool running) {
    for (RoadRacer& r : rivals_) r.touches.clear();
    for (size_t i = 0; i < racers_.size(); ++i)
        for (size_t k = i + 1; k < racers_.size(); ++k) {
            // Opponents out of the race touch nobody any more (a guess, they are only a blinking picture then).
            float j = 0;
            if (out_of_race(i) || out_of_race(k) ||
                !contact_world_.collide(*racers_[i].vehicle, *racers_[k].vehicle, &j))
                continue;
            car_contact(i, k, j, running);
        }
}

// Cars i and k touched with impulse j.
void RaceSimulation::car_contact(size_t i, size_t k, float j, bool running) {
    ++car_contacts_;
    rivals_[i].touches.push_back(k);
    rivals_[k].touches.push_back(i);
    if (drag_ && running) {
        if (can_crash(i)) drag_->impact(i, j, CrashInto::Car);
        if (can_crash(k)) drag_->impact(k, j, CrashInto::Car);
    }
    if (i == 0 && racers_[k].remote) racers_[k].remote->bumped(j);
    if (human(i)) racers_[k].mover.full_for_a_while();
    for (const size_t p : {i, k}) {
        if (!human(p)) continue;
        player_impact_[p] = (std::max)(player_impact_[p], j);
        if (p == 0) step_car_hit_ = (std::max)(step_car_hit_, j);
        if (j > step_impact_[p]) step_impact_[p] = j, step_wall_[p] = false;
    }
}

}  // namespace nfsu
