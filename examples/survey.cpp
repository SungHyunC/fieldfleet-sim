#include <fieldfleet/sim.hpp>

#include <iomanip>
#include <iostream>
#include <vector>

namespace sim = fieldfleet::sim;

const char* event_name(sim::EventKind kind) {
    switch (kind) {
    case sim::EventKind::crashed:
        return "crashed";
    case sim::EventKind::degradation_started:
        return "degraded";
    case sim::EventKind::recovered:
        return "recovered";
    }
    return "unknown";
}

int main() {
    const sim::Config config{1.0, {2.0, sim::pi / 2.0, 1.0}, 0.0};
    sim::Simulator fleet(config, {{{0.0, 0.0, 2.0}, 0.0}, {{0.0, 4.0, 2.0}, 0.0}},
                         {sim::ScheduledFault::degradation(2, 1, 2, 0.5),
                          sim::ScheduledFault::crash(5, 1)});

    std::cout << std::fixed << std::setprecision(1);
    for (sim::Tick tick = 1; tick <= 5; ++tick) {
        const sim::Command survey_corner{tick == 2 ? 0.0 : 2.0,
                                         tick == 1 ? 0.0 : sim::pi / 2.0, 0.0};
        fleet.step({survey_corner, {2.0, 0.0, 0.0}});

        std::cout << "tick " << fleet.tick() << " (" << fleet.elapsed_seconds() << " s)";
        for (const auto& drone : fleet.states()) {
            const auto& position = drone.position;
            std::cout << "  drone " << drone.id << " (" << position.x << ", " << position.y
                      << ", " << position.z << ')';
        }
        for (const auto& event : fleet.events()) {
            std::cout << "  [drone " << event.drone_id << ' ' << event_name(event.kind) << ']';
        }
        std::cout << '\n';
    }
}
