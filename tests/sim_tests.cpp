#include <fieldfleet/sim.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace sim = fieldfleet::sim;

// These checks remain active with NDEBUG in Release builds.
#define CHECK(expression)                                                                          \
    do {                                                                                           \
        if (!(expression)) {                                                                       \
            throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #expression);        \
        }                                                                                          \
    } while (false)

bool near(double first, double second) {
    return std::abs(first - second) <= 1e-12;
}

template <typename Exception, typename Function>
void expect_exception(Function function) {
    try {
        function();
    } catch (const Exception&) {
        return;
    }
    throw std::runtime_error("expected exception was not thrown");
}

void motion() {
    sim::Simulator fleet({0.5, {4.0, 1.0, 3.0}, 0.0},
                         {{{2.0, 3.0, 4.0}, 0.0}, {{7.0, 8.0, 4.0}, sim::pi / 2.0}});
    CHECK(fleet.tick() == 0);
    CHECK(fleet.elapsed_seconds() == 0.0);
    CHECK(fleet.events().empty());
    CHECK(fleet.states().size() == 2);
    CHECK(fleet.states()[0].id == 0 && fleet.states()[1].id == 1);
    CHECK(fleet.states()[0].horizontal_speed_mps == 0.0);

    fleet.step({{12.0, sim::pi / 2.0, 0.0}, {1.0, {}, 0.0}});
    const auto& first = fleet.states()[0];
    const auto& second = fleet.states()[1];
    CHECK(fleet.tick() == 1 && fleet.elapsed_seconds() == 0.5);
    CHECK(first.horizontal_speed_mps == 4.0);
    CHECK(near(first.yaw_rad, 0.5));
    CHECK(near(first.position.x, 2.0 + 2.0 * std::cos(0.5)));
    CHECK(near(first.position.y, 3.0 + 2.0 * std::sin(0.5)));
    CHECK(near(second.yaw_rad, sim::pi / 2.0));
    CHECK(near(second.position.x, 7.0) && near(second.position.y, 8.5));

    const auto position_before_turn = first.position;
    fleet.step({{0.0, 0.7, 0.0}, {}});
    CHECK(near(fleet.states()[0].yaw_rad, 0.7));
    CHECK(fleet.states()[0].position.x == position_before_turn.x);
    CHECK(fleet.states()[0].position.y == position_before_turn.y);
    CHECK(fleet.states()[0].horizontal_speed_mps == 0.0);
    CHECK(fleet.states()[1].position.y == 8.5);
}

void wrap() {
    sim::Simulator fleet({1.0, {1.0, 0.15, 1.0}, 0.0},
                         {{{}, sim::pi - 0.1}, {{}, -sim::pi + 0.1}, {{}, 0.0}, {{}, 5.0 * sim::pi}});
    CHECK(near(fleet.states()[3].yaw_rad, -sim::pi));

    const std::vector<sim::Command> commands{{0.0, -sim::pi + 0.1, 0.0},
                                             {0.0, sim::pi - 0.1, 0.0},
                                             {0.0, sim::pi, 0.0},
                                             {}};
    fleet.step(commands);
    CHECK(near(fleet.states()[0].yaw_rad, -sim::pi + 0.05));
    CHECK(near(fleet.states()[1].yaw_rad, sim::pi - 0.05));
    CHECK(near(fleet.states()[2].yaw_rad, -0.15));

    fleet.step(commands);
    CHECK(near(fleet.states()[0].yaw_rad, -sim::pi + 0.1));
    CHECK(near(fleet.states()[1].yaw_rad, sim::pi - 0.1));
    CHECK(near(fleet.states()[2].yaw_rad, -0.30));
}

void altitude() {
    sim::Simulator fleet({0.5, {1.0, 1.0, 3.0}, -2.0}, {{{0.0, 0.0, -1.0}, 0.0}});
    const std::vector<sim::Command> descent{{0.0, {}, -99.0}};
    fleet.step(descent);
    CHECK(fleet.states()[0].position.z == -2.0);
    CHECK(fleet.states()[0].vertical_speed_mps == -2.0);
    fleet.step(descent);
    CHECK(fleet.states()[0].position.z == -2.0);
    CHECK(fleet.states()[0].vertical_speed_mps == 0.0);
    fleet.step({{0.0, {}, 99.0}});
    CHECK(fleet.states()[0].position.z == -0.5);
    CHECK(fleet.states()[0].vertical_speed_mps == 3.0);
    fleet.step(descent);
    CHECK(fleet.states()[0].position.z == -2.0);
    CHECK(fleet.states()[0].vertical_speed_mps == -3.0);
}

void check_event(const sim::Event& event, sim::Tick tick, sim::DroneId id, sim::EventKind kind,
                 double scale) {
    CHECK(event.tick == tick);
    CHECK(event.drone_id == id);
    CHECK(event.kind == kind);
    CHECK(event.limit_scale == scale);
}

void faults() {
    sim::Simulator fleet({1.0, {4.0, 1.0, 2.0}, 0.0}, {{}},
                         {sim::ScheduledFault::degradation(4, 0, 1, 0.25),
                          sim::ScheduledFault::degradation(2, 0, 2, 0.5)});
    const std::vector<sim::Command> commands{{9.0, sim::pi / 2.0, 9.0}};
    fleet.step(commands);
    CHECK(fleet.events().empty());
    CHECK(fleet.states()[0].horizontal_speed_mps == 4.0);
    CHECK(fleet.states()[0].vertical_speed_mps == 2.0);
    CHECK(near(fleet.states()[0].yaw_rad, 1.0));

    fleet.step(commands);
    CHECK(fleet.states()[0].mode == sim::DroneMode::degraded);
    CHECK(fleet.states()[0].limit_scale == 0.5);
    CHECK(fleet.states()[0].horizontal_speed_mps == 2.0);
    CHECK(fleet.states()[0].vertical_speed_mps == 1.0);
    CHECK(near(fleet.states()[0].yaw_rad, 1.5));
    CHECK(fleet.events().size() == 1);
    check_event(fleet.events()[0], 2, 0, sim::EventKind::degradation_started, 0.5);

    fleet.step(commands);
    CHECK(fleet.events().empty());
    CHECK(fleet.states()[0].limit_scale == 0.5);

    fleet.step(commands);
    CHECK(fleet.events().size() == 2);
    check_event(fleet.events()[0], 4, 0, sim::EventKind::recovered, 1.0);
    check_event(fleet.events()[1], 4, 0, sim::EventKind::degradation_started, 0.25);
    CHECK(fleet.states()[0].horizontal_speed_mps == 1.0);

    fleet.step(commands);
    CHECK(fleet.events().size() == 1);
    check_event(fleet.events()[0], 5, 0, sim::EventKind::recovered, 1.0);
    CHECK(fleet.states()[0].mode == sim::DroneMode::operational);
    CHECK(fleet.states()[0].horizontal_speed_mps == 4.0);
    CHECK(near(fleet.states()[0].position.z, 6.5));
}

void isolation() {
    sim::Simulator fleet({1.0, {2.0, 1.0, 2.0}, 0.0},
                         {{{0.0, 0.0, 5.0}, 0.0}, {{0.0, 10.0, 5.0}, 0.0}, {{0.0, 20.0, 5.0}, 0.0}},
                         {sim::ScheduledFault::degradation(2, 1, 2, 0.5),
                          sim::ScheduledFault::crash(2, 0),
                          sim::ScheduledFault::degradation(3, 0, 1, 0.5),
                          sim::ScheduledFault::crash(4, 1),
                          sim::ScheduledFault::degradation(1, 0, 1, 0.5),
                          sim::ScheduledFault::degradation(2, 0, 1, 0.5),
                          sim::ScheduledFault::crash(5, 0)});

    fleet.step(std::vector<sim::Command>(3, {2.0, 0.0, -2.0}));
    const auto frozen = fleet.states()[0];
    const std::vector<sim::Command> commands(3, {2.0, sim::pi / 2.0, 2.0});
    fleet.step(commands);
    CHECK(fleet.events().size() == 2);
    check_event(fleet.events()[0], 2, 0, sim::EventKind::crashed, 0.0);
    check_event(fleet.events()[1], 2, 1, sim::EventKind::degradation_started, 0.5);
    CHECK(fleet.states()[1].position.z == 4.0);
    CHECK(fleet.states()[2].position.z == 5.0);

    fleet.step(commands);
    CHECK(fleet.events().empty());
    fleet.step(commands);
    CHECK(fleet.events().size() == 1);
    check_event(fleet.events()[0], 4, 1, sim::EventKind::crashed, 0.0);
    fleet.step(commands);
    CHECK(fleet.events().empty());
    const auto& crashed = fleet.states()[0];
    CHECK(crashed.mode == sim::DroneMode::crashed && crashed.limit_scale == 0.0);
    CHECK(crashed.position.x == frozen.position.x && crashed.position.y == frozen.position.y);
    CHECK(crashed.position.z == frozen.position.z && crashed.yaw_rad == frozen.yaw_rad);
    CHECK(crashed.horizontal_speed_mps == 0.0 && crashed.vertical_speed_mps == 0.0);
    CHECK(fleet.states()[1].mode == sim::DroneMode::crashed);
    CHECK(fleet.states()[2].mode == sim::DroneMode::operational);
    CHECK(fleet.states()[2].position.z == 11.0);
}

void invalid() {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double infinity = std::numeric_limits<double>::infinity();
    const std::vector<sim::DroneStart> starts{{}};
    expect_exception<std::invalid_argument>([] { sim::Simulator({}, {}); });
    expect_exception<std::invalid_argument>([&] { sim::Simulator({0.0}, starts); });
    expect_exception<std::invalid_argument>([&] { sim::Simulator({infinity}, starts); });
    expect_exception<std::invalid_argument>([&] { sim::Simulator({1.0, {-1.0}}, starts); });
    expect_exception<std::invalid_argument>([&] { sim::Simulator({1.0, {}, nan}, starts); });
    expect_exception<std::invalid_argument>([] { sim::Simulator({}, {{{0.0, 0.0, -1.0}, 0.0}}); });
    expect_exception<std::invalid_argument>([&] { sim::Simulator({}, {{{nan, 0.0, 0.0}, 0.0}}); });
    expect_exception<std::invalid_argument>([&] { sim::Simulator({}, {{{}, infinity}}); });

    for (const auto& bad_fault : {sim::ScheduledFault::crash(0, 0), sim::ScheduledFault::crash(1, 1),
                                  sim::ScheduledFault::degradation(1, 0, 0, 0.5),
                                  sim::ScheduledFault::degradation(1, 0, 1, 1.0),
                                  sim::ScheduledFault::degradation(1, 0, 1, nan),
                                  sim::ScheduledFault::degradation(std::numeric_limits<sim::Tick>::max(),
                                                                   0, 1, 0.5)}) {
        expect_exception<std::invalid_argument>([&] { sim::Simulator({}, starts, {bad_fault}); });
    }
    expect_exception<std::invalid_argument>([&] {
        sim::Simulator({}, starts, {sim::ScheduledFault::crash(1, 0), sim::ScheduledFault::crash(1, 0)});
    });
    expect_exception<std::invalid_argument>([&] {
        sim::Simulator({}, starts, {sim::ScheduledFault::degradation(1, 0, 4, 0.5),
                                    sim::ScheduledFault::degradation(4, 0, 1, 0.5)});
    });
    sim::SeededDegradationConfig bad_seed{123, 1, 1, 1, 1, 2, 0.5};
    expect_exception<std::invalid_argument>([&] { sim::make_seeded_degradations(bad_seed); });
    bad_seed.window_ticks = 2;
    bad_seed.first_tick = std::numeric_limits<sim::Tick>::max() - 1;
    expect_exception<std::invalid_argument>([&] { sim::make_seeded_degradations(bad_seed); });

    sim::Simulator fleet({}, starts, {sim::ScheduledFault::degradation(1, 0, 1, 0.5)});
    expect_exception<std::invalid_argument>([&] { fleet.step({}); });
    expect_exception<std::invalid_argument>([&] { fleet.step({{}, {}}); });
    expect_exception<std::invalid_argument>([&] { fleet.step({{-1.0, {}, 0.0}}); });
    expect_exception<std::invalid_argument>([&] { fleet.step({{0.0, nan, 0.0}}); });
    expect_exception<std::invalid_argument>([&] { fleet.step({{0.0, {}, infinity}}); });
    CHECK(fleet.tick() == 0 && fleet.events().empty());
    CHECK(fleet.states()[0].mode == sim::DroneMode::operational);
    fleet.step({{}});
    CHECK(fleet.events().size() == 1);
    check_event(fleet.events()[0], 1, 0, sim::EventKind::degradation_started, 0.5);
    expect_exception<std::invalid_argument>([&] { fleet.step({{nan, {}, 0.0}}); });
    CHECK(fleet.tick() == 1 && fleet.events().size() == 1);
    CHECK(fleet.states()[0].mode == sim::DroneMode::degraded);
}

void overflow() {
    const double largest = std::numeric_limits<double>::max();
    sim::Simulator fleet({1.0, {largest, 1.0, 1.0}, 0.0}, {{{}, 0.0}, {{largest, 0.0, 0.0}, 0.0}},
                         {sim::ScheduledFault::crash(1, 0)});
    expect_exception<std::overflow_error>([&] { fleet.step({{}, {largest, {}, 0.0}}); });
    CHECK(fleet.tick() == 0 && fleet.events().empty());
    CHECK(fleet.states()[0].mode == sim::DroneMode::operational);
    CHECK(fleet.states()[1].position.x == largest);
    fleet.step({{}, {}});
    CHECK(fleet.events().size() == 1);
    check_event(fleet.events()[0], 1, 0, sim::EventKind::crashed, 0.0);

    sim::Simulator clock({largest, {0.0, 0.0, 0.0}, 0.0}, {{}});
    clock.step({{}});
    CHECK(clock.elapsed_seconds() == largest);
    expect_exception<std::overflow_error>([&] { clock.step({{}}); });
    CHECK(clock.tick() == 1 && clock.elapsed_seconds() == largest);
}

void replay() {
    const std::vector<sim::DroneStart> starts(3);
    sim::SeededDegradationConfig settings{42, starts.size(), 3, 5, 6, 2, 0.5};
    const auto schedule = sim::make_seeded_degradations(settings);
    const auto repeat = sim::make_seeded_degradations(settings);
    ++settings.seed;
    const auto different = sim::make_seeded_degradations(settings);
    CHECK(schedule.size() == settings.event_count);
    CHECK(repeat.size() == schedule.size() && different.size() == schedule.size());
    bool seed_changed_schedule = false;
    for (std::size_t index = 0; index < schedule.size(); ++index) {
        const auto& fault = schedule[index];
        CHECK(fault.tick == repeat[index].tick && fault.drone_id == repeat[index].drone_id);
        CHECK(fault.duration_ticks == repeat[index].duration_ticks && fault.limit_scale == repeat[index].limit_scale);
        const auto window_begin = settings.first_tick + index * settings.window_ticks;
        CHECK(fault.tick >= window_begin && fault.tick + fault.duration_ticks <= window_begin + settings.window_ticks);
        CHECK(fault.drone_id < starts.size() && fault.kind == sim::FaultKind::degradation);
        seed_changed_schedule |= fault.tick != different[index].tick || fault.drone_id != different[index].drone_id;
    }
    CHECK(seed_changed_schedule);
    CHECK(schedule[0].tick == 5 && schedule[0].drone_id == 2);

    sim::Simulator first({}, starts, schedule);
    sim::Simulator second({}, starts, repeat);
    sim::Simulator noise_free({}, starts);
    const std::vector<sim::Command> commands(starts.size(), {10.0, sim::pi / 7.0, 2.5});
    std::size_t events_seen = 0;
    for (sim::Tick tick = 1; tick <= 33; ++tick) {
        first.step(commands);
        second.step(commands);
        noise_free.step(commands);
        CHECK(noise_free.events().empty());
        CHECK(first.tick() == second.tick() && first.tick() == tick);
        CHECK(first.events().size() == second.events().size());
        for (std::size_t index = 0; index < first.events().size(); ++index) {
            const auto& event = first.events()[index];
            check_event(second.events()[index], event.tick, event.drone_id, event.kind, event.limit_scale);
            ++events_seen;
        }
        for (const auto& left : first.states()) {
            const auto& right = second.states()[left.id];
            CHECK(left.id == right.id && left.mode == right.mode && left.limit_scale == right.limit_scale);
            CHECK(left.yaw_rad == right.yaw_rad && left.position.z == right.position.z);
            CHECK(left.position.x == right.position.x && left.position.y == right.position.y);
            CHECK(left.horizontal_speed_mps == right.horizontal_speed_mps);
            CHECK(left.vertical_speed_mps == right.vertical_speed_mps);
            CHECK(noise_free.states()[left.id].mode == sim::DroneMode::operational);
        }
    }
    CHECK(events_seen == 2 * settings.event_count);
    CHECK(std::any_of(first.states().begin(), first.states().end(), [&](const auto& state) {
        return state.position.x < noise_free.states()[state.id].position.x;
    }));
    settings.event_count = 0;
    CHECK(sim::make_seeded_degradations(settings).empty());
}

int main(int argc, char* argv[]) {
    const struct Test {
        std::string_view name;
        void (*run)();
    } tests[]{{"motion", motion}, {"wrap", wrap}, {"altitude", altitude}, {"faults", faults},
              {"isolation", isolation}, {"invalid", invalid}, {"overflow", overflow}, {"replay", replay}};

    for (const auto& test : tests) {
        if (argc == 2 && argv[1] == test.name) {
            try {
                test.run();
                return 0;
            } catch (const std::exception& error) {
                std::cerr << test.name << ": " << error.what() << '\n';
                return 1;
            }
        }
    }
    std::cerr << "expected one known test name\n";
    return 2;
}
