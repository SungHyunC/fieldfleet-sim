# FieldFleet Simulator

FieldFleet Simulator is a C++17 library for advancing a fleet of simulated land-survey drones on a local Cartesian grid. In the five-tick example, drone 0 turns in place at `(2, 0, 2)` before heading north. Drone 1 halves its eastward speed for ticks 2 and 3, recovers on tick 4, and holds `(6, 4, 2)` from its scheduled crash on tick 5.

Watch the simulator advance each vehicle through climb, translation, and landing, and hold drone 1 at its recorded position after the failure.

![Animated 3D replay of the seed-42 FieldFleet survey: drone 1 fails at 10 seconds, drone 0 takes over three tasks, and both survivors land at 33 seconds with nine of nine cells surveyed.](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.webp)

**[Watch the full 1080p replay (MP4)](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.mp4)**

```text
 y north                   Top view of the example, z = 2 m throughout
 6 m          A5
              ^
 4 m  B0 ---> B1/A4 --> B2 --> B3 ---------> B4/B5
              ^                               frozen at tick 5
 2 m          A3
              ^
 0 m  A0 ---> A1/A2
      0       2        3      4            6 m  x east
```

`A` is drone 0 and `B` is drone 1. The number is the tick. At `A2`, the drone changes yaw while keeping the same position.

## Quick start

Use CMake 3.16 or newer and a C++17 compiler. The build and tests run offline after cloning. The standalone build enables the example and tests by default.

Use the following commands with a single-config generator such as Unix Makefiles or Ninja.

```sh
git clone https://github.com/SungHyunC/fieldfleet-sim.git
cd fieldfleet-sim
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
cd build
ctest --output-on-failure
./fieldfleet_sim_example
```

For Visual Studio 2022, run this sequence in PowerShell.

```powershell
git clone https://github.com/SungHyunC/fieldfleet-sim.git
Set-Location fieldfleet-sim
cmake -S . -B build -G 'Visual Studio 17 2022' -A x64
cmake --build build --config Release --parallel
Set-Location build
ctest -C Release --output-on-failure
.\Release\fieldfleet_sim_example.exe
```

CTest reports eight passing tests. The output below shows the coordinates in metres and the tick when each event takes effect. [Survey example](examples/survey.cpp)

```text
tick 1 (1.0 s)  drone 0 (2.0, 0.0, 2.0)  drone 1 (2.0, 4.0, 2.0)
tick 2 (2.0 s)  drone 0 (2.0, 0.0, 2.0)  drone 1 (3.0, 4.0, 2.0)  [drone 1 degraded]
tick 3 (3.0 s)  drone 0 (2.0, 2.0, 2.0)  drone 1 (4.0, 4.0, 2.0)
tick 4 (4.0 s)  drone 0 (2.0, 4.0, 2.0)  drone 1 (6.0, 4.0, 2.0)  [drone 1 recovered]
tick 5 (5.0 s)  drone 0 (2.0, 6.0, 2.0)  drone 1 (6.0, 4.0, 2.0)  [drone 1 crashed]
```

## Embed in a CMake project

```cmake
add_subdirectory(external/fieldfleet-sim)
target_link_libraries(my_scenario PRIVATE fieldfleet::sim)
```

`fieldfleet::sim` is the alias for the static `fieldfleet_sim` library. The library uses position-independent code for consumers that link it into shared libraries. In an embedded build, `FIELDFLEET_SIM_BUILD_EXAMPLE` and `FIELDFLEET_SIM_BUILD_TESTS` default to `OFF`. If the parent enables the simulator tests, call `enable_testing()` in the parent so CTest can discover them from the top-level build directory. CI builds a [separate consumer](tests/consumer/CMakeLists.txt) to check the default embedded build and public linkage.

```cpp
#include <fieldfleet/sim.hpp>

namespace sim = fieldfleet::sim;

int main() {
    sim::Simulator fleet({1.0, {2.0, sim::pi / 2.0, 1.0}, 0.0},
                         {{{0.0, 0.0, 2.0}, 0.0}, {{0.0, 4.0, 2.0}, 0.0}},
                         {sim::ScheduledFault::degradation(1, 1, 2, 0.5)});
    fleet.step({{0.0, sim::pi / 2.0, 0.0}, {2.0, 0.0, 0.0}});
    return fleet.tick() == 1 && fleet.states()[1].position.x == 1.0 &&
                   fleet.events().size() == 1
               ? 0 : 1;
}
```

## Units and step order

- Positions use a local east, north, up frame in metres. Speed is in metres per second, time is in seconds, and yaw is in radians counterclockwise from east. Convert degrees to radians with `degrees * sim::pi / 180.0`. If an input uses clockwise degrees from north, use `(90.0 - degrees) * sim::pi / 180.0`. For a synthetic grid with columns increasing east and rows increasing north, multiply column and row offsets by the cell size in metres. Negate the row offset for a row axis that increases south.
- The constructor assigns stable drone IDs `0` through `N-1` in start order. If the caller tracks survey task IDs, keep those zero-based IDs in the caller and map assignments to drone IDs before producing commands. The simulator advances one command per drone in ID order on each successful `step()`. Supply a default `Command{}` for hover with current yaw, including as a placeholder for a crashed drone.
- Tick `0` is the initial snapshot. Each step advances to its destination tick, applies that tick's faults, updates yaw, and translates using the resulting yaw. The motion uses `speed * step_seconds` for horizontal travel and clamps altitude at `ground_z_m`. `elapsed_seconds()` is the destination tick multiplied by the configured step duration.
- A heading request follows the shortest signed turn across the wrap boundary. Yaw is normalized to `[-pi, pi)`, and an exact half-turn takes the clockwise direction. Use zero horizontal speed while turning at a corner. A missing heading retains yaw, and negative vertical speed requests descent.
- `states()` reports position, yaw, mode, the current limit scale, and the applied horizontal and vertical speeds. The reported descent speed accounts for a ground-clipped step. `events()` contains the transitions for the last successful step. Copy any states or events needed after the next successful step.

## Faults and replay

An explicit `ScheduledFault::degradation(tick, drone_id, duration_ticks, scale)` scales the speed, turn-rate, and vertical-speed limits by `scale` in `(0, 1)`. It applies on `[tick, tick + duration_ticks)` and emits a recovery before motion at the exclusive end. Adjacent degradation intervals on the same drone emit recovery before the next degradation starts. Events for different drones are ordered by ascending drone ID. A crash takes priority over recovery or degradation on its tick, freezes the last position and yaw, sets both speeds to zero, and suppresses later faults and commands for that drone.

`make_seeded_degradations` prepares an inspectable schedule before simulation starts. For example, `sim::make_seeded_degradations({42, 3, 3, 5, 6, 2, 0.5})` creates six two-tick degradations. It selects one start tick and one of the three drones per successive five-tick window, starting with the window `[3, 8)`. Each degradation fits fully inside its window, including a recovery that can occur at the next window boundary. The helper uses a specified random engine and integer sampling, so the same settings reproduce the same schedule. Omit the schedule for a noise-free run.

Invalid configurations, starts, schedules, or commands throw `std::invalid_argument`. Examples include negative horizontal requests, nonfinite inputs, an unknown drone ID, and overlapping degradation intervals on a single drone. Oversized finite speed requests are clamped. A time or position overflow throws `std::overflow_error`. A rejected step preserves the tick, state, events, and scheduled fault processing for a retry.

## Verification and scope

The [Release test suite](tests/sim_tests.cpp) covers multi-drone motion, turn limits across the yaw wrap, the half-turn tie, the ground floor, exact fault boundaries, crash precedence and isolation, invalid input, overflow rollback, and seeded replay. [GitHub Actions](https://github.com/SungHyunC/fieldfleet-sim/actions/workflows/ci.yml) runs the suite and both builds on pushes and pull requests.

The model applies instantaneous speed commands and uses a turn-then-translate step. Large timesteps can make turning paths coarse. Matching seeds reproduce the fault schedule, and matching inputs reproduce the state on the same build. Floating-point trajectories can differ in their last bits across math libraries. The model uses a flat ground plane and treats drones as independent kinematic points. Terrain, collision handling, aerodynamics, sensing, planning, and vehicle I/O are outside this library's scope.

See the [integrated FieldFleet scenarios](https://github.com/SungHyunC/fieldfleet-scenarios) for the larger simulation and ROS 2 integration.
