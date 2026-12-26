# Physics additions on top of upstream/master

Status 2026-12-26. The branch `physics/implementation` is rebased on `upstream/master`
(`19792c5`, "Drift: steering aid 0x42a860 as in the original"). The upstream vehicle
dynamics, steering (`physics/steering`), driving aids (`physics/assists`), body contacts
(`physics/body_contact`), start-line handling and autopilot tuning stay in place and are
extended only where the added behaviour comes from the Speed.exe 1.4 machine code.

This document lists every difference from `upstream/master` and its source. References
are addresses of the Speed.exe 1.4 image; the extracted tables are in `analysis/data/physics`
of the reverse-engineering repository.

## Changes relative to upstream/master

| Change | Upstream before | Evidence and reason | Tests |
|---|---|---|---|
| Global RNG states in `engine/core/xorshift.h`, seeding in `Race::Race` (`engine/game/race.cpp`), use in `Vehicle` (`random_offsets`, pre-race release) | `Vehicle` seeded a private xorshift from the car name; each car had its own shift sequence | The original has global state `0x6f227c` (`bRandomFloat` `0x564a80`) and `Race+0x2d0` (`0x46d760`). `Race::Race` pulls the shift seed once from `0x6f227c`; shift offsets and pre-race release draw from these states. Tests reset both states explicitly (`reset_random_state`) | `dynamics_deterministic`, `dynamics_pre_race_hold`, `race_same_everywhere` |
| Negative heat torque factor (`engine/physics/drag_shift.cpp`) | Factor was clamped at 0 | `0x46cff0` computes `(1 - (heat - 0.7) / 0.3) / 1.1`; at full damage `heat = 1.5` the factor is negative, not 0. Matches the original formula | `drag_shift_rules` |
| Surface table base `0x6ef2d0` and exact f32 drift-yaw points (`surface_table.*`, `dynamics_tables.h`) | Base comment said `0x6ef2f0`; drift-yaw literals were rounded | Extracted data gives base `0x6ef2d0` (grip/slide/rolling at +0x24/+0x28/+0x2c) and the five drift-yaw angles as exact f32 literals from the built table | `surface_table`, `dynamics_*` |
| Road surface noise (`physics/surface_noise.*`, `aux_suspension`) | Suspension used `hit.height` directly | The original adds `Noise2D` `0x441d80` from the surface row's +0x18/+0x1c fields. To keep the table policy (no new executable tables), the implementation uses its own deterministic value noise and a coarse surface-family classification. This is an intentional approximation, not a copy of the original noise columns/lattice | `surface_table`, `surface_physics` |
| Direct steering mode (`[0x736514]`) and collision stamp (`[[car+0x3c]+0x14c]`) in `physics/steering.*` and `VehicleControls`/`Vehicle` | `Steering` had the normal histories and tables, but ignored both flags | `0x460a80` bypasses the table limit and rate history in direct mode and scales the steering limit for 1 s after a contact relative to `0.7 * top_speed`; counter steering adds `0x6ccc98`. `Vehicle` records the last contact in `resolve_contact`/`collide`. Direct limit and collision factor use formulas instead of tables `0x705f5c`/`0x705fe0` (table policy) | `steering_like_original`, `dynamics_steering_history` |
| Pre-race hold condition (`Vehicle::pre_race_hold`) | Held when throttle > 0.5, released after releasing | `0x477e54..0x477e65` compares throttle with 0.5: <= 0.5 holds and arms the release, > 0.5 releases when `+0x69` and `+0x6c` allow it. Release duration still uses `bRandomFloat` from the global state | `dynamics_pre_race_hold`, `race_sim_countdown_hold` |
| Reset state (`car+0x38`) and collision contact counter (`[car+0x3c]+0x1c`) in `Vehicle` | No reset state machine | `Car::UpdateResetState 0x42a530`: 0 normal, 1 impact (impulse >= 30, `0x6b72bc`/`0x465d00`), 2 active contact; states end with four grounded wheels and no contact, impact additionally after 0.1 s (`0x6b7c00`). State 1 disables body damping `+0x130/+0x134/+0x138` and aero `PhysicsMover+0x50+0x30`; air-spin damping `0x4791f0` is off in states 1/2. `reset()` also restores wheel grip/slide scales to 1 | `dynamics_reset_state`, `dynamics_rest_damping_switch` |
| Value-copy safe wheels (`Wheel::axle` instead of `TireInfo*`/`SuspensionInfo*`) | A copied `Vehicle` kept pointers into the original's `CarInfo` | Planners copy `Vehicle` by value; the original C++ representation caused dangling pointers when the source was destroyed. Indexing the copied `CarInfo` by axle keeps the same data without pointers | `vehicle_copy_semantics` |
| Alternative drift yaw damping B (`Vehicle::set_yaw_damping_b`) | Third drift type was omitted | `0x479510` uses fixed damping -25 (`0x6b7130`) and mix 0.275 (`0x6b7134`). The activation switch is unknown, so the setter is off by default | no test; switch unknown, default off |
| Test data and RNG reset (`tests/test_race_same_everywhere.cpp`, `tests/test_style.cpp`, `tests/test_vehicle.cpp`, `tests/test_dynamics.cpp`) | Race hashes assumed per-car RNG and old physics; no copy/reset/direct tests | Updated for the additions above; expected hashes are recomputed and reset the global RNG before each race | listed below |

## Upstream behaviour kept and not duplicated

The branch uses upstream `physics/steering` (histories, tables, counter steering), `physics/assists`
(`0x42a860` and `0x479c30`), `physics/body_contact`, `RaceSimulation` start-line hold for all modes,
the drift steering-aid retune in `race_pilot.cpp`, and the upstream tests `steering_like_original`,
`steer_assist_like_original`, `front_drive_torque_like_original`, `race_sim_countdown_hold` and
`vehicle_rear_kick_original`. The earlier duplicate start-line commit and the non-physics OpenGL
commits are not part of this branch.

## Deliberate deviations and table policy

- No new executable tables. `surface_table` remains 29x3 rows.
- Collision steering uses `0.2 + 0.8 * smoothstep(clamp(t / 0.7, 0, 1))` instead of table
  `0x705fe0`.
- Direct steering uses `max(7, 45 / (1 + 0.3687 * sqrt(v) + 0.02507 * v))` degrees instead of
  table `0x705f5c`.
- Road surface noise uses own deterministic value noise and a coarse surface-family rule instead
  of the executable's noise columns/lattice.
- Values with a source address are named constants in the touched files; no `std::` trigonometry
  was added to simulation code.

## Checks

Linux GCC release build and Clang build complete without warnings. Targeted checks pass:

```
dynamics
steering
steer_assist_like_original
front_drive_torque_like_original
surface_table / surface_physics
drag_shift_rules
vehicle_* (including vehicle_rear_kick_original and vehicle_copy_semantics)
race_sim_countdown_hold
race_same_everywhere
```

`style_race_sim` still reports 0 clean sections on Linux x86_64, the known non-Windows track 1102
divergence documented in `docs/linux.md`; it is not caused by this branch.

`race_same_everywhere` hashes after the additions:

| Race | Hash | Resets | Style |
|---|---|---|---|
| `1102-traffic0` | `0x7effc523` | 3 | 350 |
| `1102r-traffic0` | `0xc4bce63c` | 4 | 700 |
| `1102-traffic1` | `0x2cb27af1` | 5 | 320 |
| `1001-traffic1` | `0xe15377ee` | 0 | 1094 |

Reproduce:

```
cmake -S . -B .local/build-linux -DCMAKE_BUILD_TYPE=Release
cmake --build .local/build-linux --parallel
SDL_AUDIODRIVER=dummy NFSU_BACKGROUND=1 NFSU_TEST_MEM_MB=4096 \
  .local/build-linux/tests/nfsu_test <game-dir> <filter>
python3 tools/sauber.py --gate --only text
```
