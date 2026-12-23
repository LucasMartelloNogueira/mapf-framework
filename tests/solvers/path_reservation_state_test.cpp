#include "local_path_repair_solver_common.hpp"
#include "solver_utils.hpp"
#include "mapf/pathfinding/a_star_sipp.hpp"
#include "mapf/solvers/local_path_repair_iterative_solver.hpp"
#include "mapf/solvers/local_path_repair_parallel_solver.hpp"
#include "mapf/utils.hpp"
#include "test_support.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <new>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace allocation_test {
    thread_local int remaining = -1;
}

void* operator new(std::size_t size) {
    if (allocation_test::remaining == 0) throw std::bad_alloc();
    if (allocation_test::remaining > 0) --allocation_test::remaining;
    if (void* memory = std::malloc(size == 0 ? 1 : size)) return memory;
    throw std::bad_alloc();
}
void* operator new[](std::size_t size) { return ::operator new(size); }
void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete[](void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete[](void* memory, std::size_t) noexcept { std::free(memory); }

namespace {
    using namespace mapf;
    using namespace mapf::solver_utils;
    using Paths = std::vector<std::list<Cell*>>;

    Agent agent(int id, Cell* start, Cell* goal) {
        return {.id = id, .currentPosition = start->position,
            .startPosition = start->position, .goalPosition = goal->position};
    }

    bool sameIntervals(const std::vector<Interval>& first, const std::vector<Interval>& second) {
        return first.size() == second.size() && std::equal(first.begin(), first.end(), second.begin(),
            [](const Interval& a, const Interval& b) { return a.start == b.start && a.end == b.end; });
    }

    void requireIntervals(const PathReservationState& state, Cell* cell,
        std::initializer_list<Interval> expected) {
        const auto found = state.safeIntervalTable.safeIntervalsByCell.find(cell);
        const std::vector<Interval> unrestricted {{0, SAFE_INTERVAL_INFINITY}};
        requireTest(sameIntervals(found == state.safeIntervalTable.safeIntervalsByCell.end()
            ? unrestricted : found->second, expected),
            "Unexpected safe interval endpoints.");
    }

    void requireSameState(const PathReservationState& actual, const PathReservationState& expected) {
        requireTest(actual.vertex_agents == expected.vertex_agents, "Explicit temporal owners differ.");
        requireTest(actual.goal_reservations.size() == expected.goal_reservations.size(), "Goal count differs.");
        for (const auto& [cell, goal] : expected.goal_reservations) {
            const auto& value = actual.goal_reservations.at(cell);
            requireTest(value.agentId == goal.agentId && value.arrivalTime == goal.arrivalTime,
                "Goal owner or arrival differs.");
        }
        const auto& table = actual.safeIntervalTable;
        const auto& reference = expected.safeIntervalTable;
        requireTest(table.blockedEdgeArrivals == reference.blockedEdgeArrivals, "Edge reservations differ.");
        requireTest(table.safeIntervalsByCell.size() == reference.safeIntervalsByCell.size(), "Safe cell count differs.");
        for (const auto& [cell, intervals] : reference.safeIntervalsByCell) {
            requireTest(sameIntervals(table.safeIntervalsByCell.at(cell), intervals), "Safe intervals differ.");
        }
    }

    template<class Exception, class Function>
    void requireThrows(Function function) {
        bool threw = false;
        try {
            function();
        } catch (const Exception&) {
            threw = true;
        }
        requireTest(threw, "Expected reservation contract error was not reported.");
    }

    // Independent bounded time-space oracle: directly follow each path and park
    // at its last cell, without using the builder or interval merging routines.
    void requireOccupancyMatchesPaths(Grid& grid, const PathReservationState& state, const Paths& paths) {
        std::vector<std::vector<Cell*>> indexed;
        std::size_t horizon = 0;
        for (const auto& path : paths) {
            indexed.emplace_back(path.begin(), path.end());
            horizon = std::max(horizon, path.size());
        }
        for (Cell& cell : grid.getCells()) {
            const auto found = state.safeIntervalTable.safeIntervalsByCell.find(&cell);
            const std::vector<Interval> unrestricted {{0, SAFE_INTERVAL_INFINITY}};
            const auto& intervals = found == state.safeIntervalTable.safeIntervalsByCell.end()
                ? unrestricted : found->second;
            for (std::size_t t = 0; t <= horizon + 1; ++t) {
                bool occupied = false;
                for (const auto& path : indexed) {
                    if (!path.empty() && path[std::min(t, path.size() - 1)] == &cell) {
                        occupied = true;
                    }
                }
                const bool safe = std::any_of(intervals.begin(), intervals.end(), [t](const Interval& interval) {
                    return interval.start <= static_cast<int>(t) && static_cast<int>(t) <= interval.end;
                });
                requireTest(safe != occupied, "Time-space oracle disagrees with the safe table.");
            }
        }
        for (const auto& [edge, arrivals] : state.safeIntervalTable.blockedEdgeArrivals) {
            requireTest(!arrivals.empty() && edge.from != edge.to, "Empty edge entry or wait edge remains.");
            for (int t : arrivals) {
                requireTest(std::any_of(indexed.begin(), indexed.end(), [&](const auto& path) {
                    return t > 0 && static_cast<std::size_t>(t) < path.size() &&
                        path[t - 1] == edge.to && path[t] == edge.from;
                }), "A blocked edge has no actual contributing move.");
            }
        }
        for (const auto& path : indexed) {
            for (std::size_t t = 1; t < path.size(); ++t) {
                if (path[t - 1] != path[t]) {
                    requireTest(state.safeIntervalTable.blockedEdgeArrivals.at({path[t], path[t - 1]})
                        .contains(static_cast<int>(t)), "An actual move lost its reverse-edge reservation.");
                }
            }
        }
    }

    std::list<Cell*> randomPath(Grid& grid, Cell* start, Cell* goal, std::mt19937& random) {
        std::list<Cell*> path {start};
        const int steps = static_cast<int>(random() % 18);
        for (int i = 0; i < steps; ++i) {
            const auto neighbors = grid.getNeighbors(path.back());
            std::vector<Cell*> choices(neighbors.begin(), neighbors.end());
            choices.push_back(path.back()); // Explicit waits, including revisits.
            path.push_back(choices[random() % choices.size()]);
        }
        while (path.back() != goal) {
            auto p = path.back()->position;
            if (p.x != goal->position.x) {
                p.x += p.x < goal->position.x ? 1 : -1;
            } else {
                p.y += p.y < goal->position.y ? 1 : -1;
            }
            path.push_back(grid.getCellPtr(p.x, p.y));
        }
        return path;
    }

    // Check that differences contain complete old/new versions and no unchanged keys.
    template<class Map>
    void requireEventChanges(Map before, const Map& removed, const Map& added, const Map& after) {
        for (const auto& [key, event] : removed) {
            requireTest(before.at(key) == event, "Incorrect removed event.");
            requireTest(!added.contains(key) || added.at(key) != event, "Unchanged event in changes.");
            before.erase(key);
        }
        for (const auto& [key, event] : added) {
            requireTest(before.emplace(key, event).second, "Missing removal for a replaced event.");
        }
        requireTest(before == after, "Applying global changes differs from getCollision.");
    }

    // Compare the read-only prediction and the committed index to independent full rebuilds.
    ConflictsDiffs checkReplacement(Grid& grid, int width, Paths paths, int id,
        const std::list<Cell*>& replacement, int anchor = 0
    ) {
        using local_path_repair_detail::hashEvents;
        std::vector<Agent> agents;
        for (const auto& path : paths) {
            agents.push_back(agent(static_cast<int>(agents.size()), path.front(), path.back()));
        }
        auto state = buildReservationState(grid, agents, paths, id);
        auto before = getCollision(paths);
        const std::vector<Cell*> old(paths[id].begin(), paths[id].end());
        const std::list<Cell*> suffix(std::next(replacement.begin(), anchor), replacement.end());
        const auto local = getConflictsDiffs(state.vertex_agents, state.goal_reservations,
            suffix, id, anchor, before.byAgent[id]);
        const auto diff = getConflictsDiffs(state.vertex_agents, state.goal_reservations,
            suffix, id, anchor, before, id, old);
        requireTest(!local.global && diff.global && local.balance == diff.balance &&
            local.appearedConflicts.size() == diff.appearedConflicts.size() &&
            local.disappearedConflicts.size() == diff.disappearedConflicts.size(),
            "Global query changed the local contract.");
        requireSameState(state, buildReservationState(grid, agents, paths, id));
        paths[id] = replacement;
        const auto after = getCollision(paths);
        const auto& [removed, added] = *diff.global;
        requireEventChanges(before.vertexEvents, removed.vertexEvents, added.vertexEvents, after.vertexEvents);
        requireEventChanges(before.edgeEvents, removed.edgeEvents, added.edgeEvents, after.edgeEvents);
        const auto predicted = hashEvents(before, width) ^ hashEvents(removed, width) ^ hashEvents(added, width);
        requireTest(predicted == hashEvents(after, width), "Incremental conflict hash differs from rebuild.");

        updateReservationState(state, replacement, id);
        UpdateSolutionConflictsV2(replacement, state, before, id, anchor);
        requireSameState(state, buildReservationState(grid, agents, paths));
        requireTest(before.vertexEvents == after.vertexEvents && before.edgeEvents == after.edgeEvents &&
            hashEvents(before, width) == predicted, "Committed events differ from the prediction.");
        for (std::size_t i = 0; i < paths.size(); ++i) {
            const auto& actual = before.byAgent[i];
            const auto& expected = after.byAgent[i];
            requireTest(std::equal(actual.begin(), actual.end(), expected.begin(), expected.end(),
                [](const auto& a, const auto& b) {
                    return !conflictRecordComesBefore(a, b) && !conflictRecordComesBefore(b, a);
                }), "Committed agent records differ from rebuild.");
        }
        return diff;
    }

    void checkVertexChanges() {
        Grid grid(3, 3);
        auto* left = grid.getCellPtr(0, 1);
        auto* center = grid.getCellPtr(1, 1);
        auto* right = grid.getCellPtr(2, 1);
        auto* top = grid.getCellPtr(1, 0);
        auto* bottom = grid.getCellPtr(1, 2);
        const Paths triple{{left, center, right}, {top, center, bottom}, {right, center, top}};
        auto pair = triple;
        pair[0].push_front(left);
        const auto leaving = checkReplacement(grid, 3, triple, 0, pair[0]);
        const auto joining = checkReplacement(grid, 3, pair, 0, triple[0]);
        const CellTime key{center, 1};
        requireTest(leaving.balance == -1 && joining.balance == 1 &&
            leaving.global->removed.vertexEvents.at(key).participants == std::unordered_set<int>{0, 1, 2} &&
            leaving.global->added.vertexEvents.at(key).participants == std::unordered_set<int>{1, 2},
            "Partial repair must replace the triple collision with a pair.");
        LocalPathRepairResult result;
        result.paths = triple;
        result.remainingConflicts = getCollision(triple);
        local_path_repair_detail::RepairHistory history(result, 3);
        requireTest(history.evaluate(pair[0], 0, leaving, 0, result).has_value(),
            "A partial repair with fewer participants was rejected.");

        const Paths early{{left, center}, {top, top, center, bottom}};
        const Paths late{{left, left, left, center}, early[1]};
        const auto delayed = checkReplacement(grid, 3, early, 0, late[0]);
        const auto unchanged = checkReplacement(grid, 3, early, 0, early[0]);
        const auto advanced = checkReplacement(grid, 3, late, 0, early[0]);
        requireTest(delayed.balance == 0 && delayed.global->removed.vertexEvents.contains({center, 2}) &&
            unchanged.balance == 1 && unchanged.global->removed.vertexEvents.empty() &&
            unchanged.global->added.vertexEvents.empty() && advanced.global->added.vertexEvents.contains({center, 2}),
            "Parked owner changes must be independent of local balance.");
    }

    void checkGlobalQueryValidation() {
        Grid grid(1, 2);
        auto* a = grid.getCellPtr(0, 0);
        auto* b = grid.getCellPtr(1, 0);
        const auto current = getCollision({{a, b}});
        const auto invalid = [&](std::list<Cell*> replacement, int id, int t, std::size_t index) {
            requireThrows<std::invalid_argument>([&] {
                getConflictsDiffs({}, {}, replacement, id, t, current, index, {a, b});
            });
        };
        invalid({a, b}, 1, 0, 1);
        invalid({a, b}, 1, 0, 0);
        invalid({a, b}, 0, -1, 0);
        invalid({a, b}, 0, 2, 0);
        invalid({a, b}, 0, 1, 0);
        invalid({a, nullptr, b}, 0, 0, 0);
        invalid({a}, 0, 0, 0);
        invalid({}, 0, 0, 0);
        requireThrows<std::invalid_argument>([&] {
            getConflictsDiffs({}, {}, {a, b}, 0, 0, current, 0, {});
        });
    }

    void checkEdgeChanges() {
        Grid grid(3, 4);
        auto* left = grid.getCellPtr(0, 1);
        auto* u = grid.getCellPtr(1, 1);
        auto* v = grid.getCellPtr(2, 1);
        auto* right = grid.getCellPtr(3, 1);
        auto* start = grid.getCellPtr(1, 0);
        auto* goal = grid.getCellPtr(2, 2);
        const Paths paths{{start, u, u, v, v, goal}, {left, u, u, v, right}, {right, v, v, u, left}};
        const auto key = makeEdgeTime(u, v, 3);
        const auto flipped = checkReplacement(grid, 4, paths, 0, {start, grid.getCellPtr(2, 0), v, u, v, goal});
        requireTest(flipped.global->removed.edgeEvents.at(key).forward.contains(0) &&
            flipped.global->added.edgeEvents.at(key).reverse.contains(0),
            "Retained swap lost the active agent's change of direction.");
        const auto removed = checkReplacement(grid, 4, paths, 2, {right, v, v, v, u, left}, 2);
        requireTest(removed.global->removed.edgeEvents.contains(key) && removed.global->added.edgeEvents.empty(),
            "A wait incorrectly preserved a swap with no reverse movements.");
        const auto prefix = checkReplacement(grid, 4, paths, 0, {start, u, u, v, goal}, 3);
        requireTest(prefix.global->removed.edgeEvents.empty() && prefix.global->added.edgeEvents.empty(),
            "Movement arriving at the anchor was reconsidered.");
    }

    void checkConflictIdentity() {
        using local_path_repair_detail::hashEvents;
        Grid first(2, 3), second(2, 3);
        ConflictEvents a, b;
        a.vertexEvents[{first.getCellPtr(1, 0), 2}] = {{0, 1, 2}};
        a.vertexEvents[{first.getCellPtr(0, 1), 3}] = {{0, 2}};
        const auto edge = makeEdgeTime(first.getCellPtr(0, 0), first.getCellPtr(1, 0), 4);
        a.edgeEvents[edge] = {{0, 2}, {1}};
        b.vertexEvents[{second.getCellPtr(0, 1), 3}] = {{2, 0}};
        b.vertexEvents[{second.getCellPtr(1, 0), 2}] = {{1, 2, 0}};
        b.edgeEvents[makeEdgeTime(second.getCellPtr(1, 0), second.getCellPtr(0, 0), 4)] = {{2, 0}, {1}};
        const auto original = hashEvents(a, 3);
        requireTest(original == hashEvents(b, 3), "Hash depended on grid address or insertion order.");
        a.edgeEvents[edge] = {{1}, {0, 2}};
        requireTest(original != hashEvents(a, 3), "Hash lost canonical direction groups.");
        const auto vertexHash = [&](int x, int t, std::unordered_set<int> ids) {
            ConflictEvents events;
            events.vertexEvents[{first.getCellPtr(x, 0), t}] = {std::move(ids)};
            return hashEvents(events, 3);
        };
        const auto vertex = vertexHash(1, 4, {0, 1, 2});
        requireTest(vertex != vertexHash(1, 4, {0, 1, 3}) && vertex != vertexHash(0, 4, {0, 1, 2}) &&
            vertex != vertexHash(1, 5, {0, 1, 2}), "Hash lost participant identity, cell or time.");
        a.vertexEvents.clear();
        requireTest(vertex != hashEvents(a, 3), "Vertex and edge events were indistinguishable.");
    }

    // Synthetic differences isolate each history, including path-only hits.
    void checkHistoryDecisions() {
        Grid grid(1, 3);
        auto* left = grid.getCellPtr(0, 0);
        auto* center = grid.getCellPtr(1, 0);
        auto* right = grid.getCellPtr(2, 0);
        LocalPathRepairResult result;
        result.paths = {{left, center, right}, {right, center, left}};
        result.remainingConflicts = getCollision(result.paths);
        local_path_repair_detail::RepairHistory history(result, 3);
        const std::list<Cell*> replacement{left, left, center, right};
        ConflictsDiffs repeated;
        repeated.global.emplace();
        auto changed = repeated;
        changed.global->removed.vertexEvents = result.remainingConflicts.vertexEvents;
        for (bool exceeds : {false, true}) {
            for (bool sameConflicts : {false, true}) {
                for (bool samePaths : {false, true}) {
                    auto diff = sameConflicts ? repeated : changed;
                    diff.balance = exceeds ? 1 : 0;
                    result.sameConfigCounter = 0;
                    result.sameConflictHashCounter = 0;
                    const auto candidate = history.evaluate(
                        samePaths ? result.paths[0] : replacement, 0, diff, 0, result);
                    requireTest(candidate.has_value() == (!exceeds && !sameConflicts && !samePaths) &&
                        result.sameConflictHashCounter == sameConflicts &&
                        result.sameConfigCounter == (!exceeds && samePaths),
                        "Candidate decision or counter ordering is incorrect.");
                }
            }
        }
        result.sameConfigCounter = result.sameConflictHashCounter = 0;
        const auto fresh = history.evaluate(replacement, 0, changed, 0, result);
        requireTest(fresh.has_value(), "An unconfirmed attempt polluted a history.");
        history.confirm(0, *fresh);
        std::swap(changed.global->removed, changed.global->added);
        requireTest(!history.evaluate(result.paths[0], 0, changed, 0, result) &&
            result.sameConfigCounter == 1 && result.sameConflictHashCounter == 1,
            "A return to the initial configuration escaped the histories.");
    }

    void checkAnchorRetries(LocalRepairStrategy strategy) {
        std::vector<std::vector<int>> freeCells(3, std::vector<int>(4, 1));
        Grid coords(3, 4);
        Instance instance(&freeCells, 3, 4, {
            agent(0, coords.getCellPtr(0, 1), coords.getCellPtr(3, 1)),
            agent(1, coords.getCellPtr(2, 0), coords.getCellPtr(2, 2))});
        Grid& grid = instance.getGrid();
        auto* s = grid.getCellPtr(0, 1);
        auto* p = grid.getCellPtr(1, 1);
        auto* c = grid.getCellPtr(2, 1);
        auto* g = grid.getCellPtr(3, 1);
        auto* top = grid.getCellPtr(2, 0);
        auto* bottom = grid.getCellPtr(2, 2);
        Paths initial{{s, p, c, p, c, g}, {top, top, c, bottom}};
        // With a leading wait, the third anchor reaches c early and avoids fallback.
        for (bool leadingWait : {false, true}) {
            if (leadingWait) {
                initial[0].push_front(s);
                initial[1].push_front(top);
            }
            const auto result = local_path_repair_detail::repairInitialPaths(instance, initial,
                std::chrono::steady_clock::now(), strategy, 0);
            const std::list<Cell*> expected = leadingWait
                ? std::list<Cell*>{s, p, c, g} : std::list<Cell*>{s, p, p, c, g};
            requireTest(result.metrics.success && result.remainingConflicts.empty() &&
                result.paths[0] == expected && result.paths[1] == initial[1] &&
                result.agentAnchorsIndex[0] == (leadingWait ? 2 : AGENT_FULL_REPLAN),
                "Repeating anchors did not advance to the right repair.");
            requireTest(result.sameConflictHashCounter == 2 && result.sameConfigCounter == 0,
                "Rejected paths should count repeated conflicts only.");
            requireSameState(result.reservations, buildReservationState(grid, instance.getAgents(), result.paths));
        }
    }
}

int main() {
    using namespace mapf;
    using namespace mapf::solver_utils;
    using mapf::local_path_repair_detail::repairInitialPaths;
    constexpr int infinity = SAFE_INTERVAL_INFINITY;
    checkVertexChanges();
    checkGlobalQueryValidation();
    checkEdgeChanges();
    checkConflictIdentity();
    checkHistoryDecisions();
    checkAnchorRetries(LocalRepairStrategy::RESOLVE_BY_AGENT);
    checkAnchorRetries(LocalRepairStrategy::RESOLVE_BY_TIME);

    // Random suffix replacements with a fixed seed, including anchors at the goal.
    {
        Grid grid(4, 4);
        std::mt19937 random(11017);
        Paths paths;
        for (int i = 0; i < 4; ++i) {
            paths.push_back(randomPath(grid, grid.getCellPtr(i, 0), grid.getCellPtr(3 - i, 3), random));
        }
        for (int i = 0; i < 150; ++i) {
            const int id = i % 4;
            const int anchor = static_cast<int>(random() % paths[id].size());
            const auto start = std::next(paths[id].begin(), anchor);
            auto replacement = randomPath(grid, *start, paths[id].back(), random);
            replacement.insert(replacement.begin(), paths[id].begin(), start);
            checkReplacement(grid, 4, paths, id, replacement, anchor);
            paths[id] = std::move(replacement);
        }
    }

    // Candidate validation counts vertex events once per cell/time, edge swaps,
    // parked goal owners and visits after the candidate reaches its permanent
    // destination. A suffix uses its absolute anchor time and the query does
    // not allocate.
    {
        Grid grid(2, 6);
        auto cell = [&](int x, int y = 0) { return grid.getCellPtr(x, y); };
        const VertexOccupants occupants {
            {cell(1), {{4, {42, 99}}}},
            // Agent 42 moves 3,0 -> 2,0 from t=4 to t=5, opposite to
            // the candidate's 2,0 -> 3,0 movement.
            {cell(3), {{4, {42}}}},
            {cell(2), {{5, {42}}}},
            // A later visit conflicts with permanent occupation of cell 5.
            {cell(5), {{9, {99}}}},
            {cell(4, 1), {{7, {10}}}}
        };
        const std::unordered_map<Cell*, GoalReservation> goals {
            {cell(4), {77, 6}}
        };
        const std::list<Cell*> suffix {cell(0), cell(1), cell(0)};
        const auto original = occupants;

        requireTest(!canAcceptNewPath(occupants, goals, suffix, 10, 3, 0),
            "The absolute suffix time did not detect its vertex conflict.");
        requireTest(canAcceptNewPath(occupants, goals, suffix, 10, 0, 1),
            "The suffix was incorrectly evaluated from a different absolute time.");

        const std::list<Cell*> edgePath {cell(2), cell(3)};
        requireTest(!canAcceptNewPath(occupants, {}, edgePath, 10, 4, 0),
            "An opposite-direction edge swap was accepted.");
        requireTest(canAcceptNewPath(occupants, {}, {cell(0), cell(0)}, 10, 4, 1),
            "A wait was treated as an edge swap.");

        requireTest(!canAcceptNewPath({}, goals, {cell(4)}, 10, 6, 0),
            "A parked goal owner was ignored.");
        requireTest(!canAcceptNewPath(occupants, {}, {cell(5)}, 10, 8, 0),
            "A visit after permanent goal arrival was ignored.");
        requireTest(canAcceptNewPath(occupants, {}, {cell(4, 1)}, 10, 7, 1),
            "The active agent's own reservation counted as a conflict.");

        const std::list<Cell*> allocationFreePath {cell(0), cell(1)};
        allocation_test::remaining = 0;
        const bool accepted = canAcceptNewPath(occupants, goals, allocationFreePath, 10, 3, 2);
        allocation_test::remaining = -1;
        requireTest(accepted, "The conflict limit or allocation-free query is incorrect.");
        requireTest(canAcceptNewPath({}, {}, {}, 10, 0, 1), "An empty suffix reported a conflict.");
        requireTest(canAcceptNewPath({}, {}, {}, 10, 0, 0),
            "A conflict-free candidate exceeded the zero conflict limit.");
        requireThrows<std::invalid_argument>([&] {
            canAcceptNewPath({}, {}, suffix, 10, -1, 1);
        });
        requireTest(occupants == original, "Conflict counting changed reservations.");
    }

    // Conflict differences compare only the affected suffix, retain equivalent
    // records, canonicalize swaps and account for permanent final occupation.
    {
        Grid grid(2, 8);
        auto cell = [&](int x, int y = 0) { return grid.getCellPtr(x, y); };
        Cell* start = cell(0);
        Cell* crossing = cell(1);
        Cell* edgeEnd = cell(2);
        Cell* finalCell = cell(3);
        Cell* obsolete = cell(4);
        const VertexOccupants occupants {
            {crossing, {{4, {42, 99}}, {5, {42}}}},
            {edgeEnd, {{4, {42}}}},
            {finalCell, {{8, {10, 99}}}}
        };
        const std::unordered_map<Cell*, GoalReservation> goals {
            {crossing, {77, 4}}
        };
        const std::list<Cell*> suffix {start, crossing, edgeEnd, finalCell};
        const EdgeTime crossingEdge = makeEdgeTime(crossing, edgeEnd, 5);
        const std::vector<std::variant<CellConflict, EdgeConflict>> oldConflicts {
            CellConflict{start, 2},
            EdgeConflict{start, crossing, 3},
            CellConflict{crossing, 4},
            EdgeConflict{crossingEdge.first, crossingEdge.second, 5},
            CellConflict{obsolete, 6}
        };
        const auto originalOccupants = occupants;
        const auto originalGoals = goals;
        const auto originalConflicts = oldConflicts;

        const ConflictsDiffs differences = getConflictsDiffs(
            occupants, goals, suffix, 10, 3, oldConflicts);
        const std::variant<CellConflict, EdgeConflict> laterVisit =
            CellConflict{finalCell, 8};
        const std::variant<CellConflict, EdgeConflict> removed =
            CellConflict{obsolete, 6};
        requireTest(differences.appearedConflicts.size() == 1 &&
            differences.appearedConflicts.contains(laterVisit),
            "A later permanent-goal conflict was not reported as appeared.");
        requireTest(differences.disappearedConflicts.size() == 1 &&
            differences.disappearedConflicts.contains(removed),
            "An obsolete suffix conflict was not reported as disappeared.");
        requireTest(differences.balance == 0,
            "One appeared and one disappeared conflict must have zero balance.");
        const auto sameConflict = [](const auto& first, const auto& second) {
            return !ConflictRecordLess{}(first, second) &&
                !ConflictRecordLess{}(second, first);
        };
        requireTest(occupants == originalOccupants && goals.size() == originalGoals.size() &&
            goals.at(crossing).agentId == originalGoals.at(crossing).agentId &&
            goals.at(crossing).arrivalTime == originalGoals.at(crossing).arrivalTime &&
            oldConflicts.size() == originalConflicts.size() &&
            std::equal(oldConflicts.begin(), oldConflicts.end(),
                originalConflicts.begin(), sameConflict),
            "Conflict difference inputs changed unexpectedly.");

        const VertexOccupants edgeOccupants {
            {edgeEnd, {{4, {42}}}},
            {crossing, {{5, {42}}}}
        };
        const std::list<Cell*> edgePath {crossing, edgeEnd};
        const ConflictsDiffs appearedEdge = getConflictsDiffs(
            edgeOccupants, {}, edgePath, 10, 4, {});
        const std::variant<CellConflict, EdgeConflict> canonicalEdge =
            EdgeConflict{crossingEdge.first, crossingEdge.second, 5};
        requireTest(appearedEdge.appearedConflicts.contains(canonicalEdge) &&
            appearedEdge.balance == 1,
            "A new reverse swap was not reported with canonical endpoints.");
        const ConflictsDiffs retainedEdge = getConflictsDiffs(
            edgeOccupants, {}, edgePath, 10, 4, {canonicalEdge});
        requireTest(retainedEdge.appearedConflicts.empty() &&
            retainedEdge.disappearedConflicts.empty() && retainedEdge.balance == 0,
            "A retained reverse swap was reported as changed.");
        const ConflictsDiffs removedEdge = getConflictsDiffs(
            edgeOccupants, {}, {start, start}, 10, 4, {canonicalEdge});
        requireTest(removedEdge.appearedConflicts.empty() &&
            removedEdge.disappearedConflicts.contains(canonicalEdge) &&
            removedEdge.balance == -1,
            "Replacing a swap with a wait did not remove the edge conflict.");

        const ConflictsDiffs emptyCandidate = getConflictsDiffs(
            {}, {}, {}, 10, 3, oldConflicts);
        requireTest(emptyCandidate.appearedConflicts.empty() &&
            emptyCandidate.disappearedConflicts.size() == 3 &&
            emptyCandidate.balance == -3,
            "An empty candidate did not remove every affected old record.");
        requireThrows<std::invalid_argument>([&] {
            getConflictsDiffs({}, {}, suffix, 10, -1, {});
        });
        requireThrows<std::invalid_argument>([&] {
            getConflictsDiffs({}, {}, {start, nullptr}, 10, 0, {});
        });
        requireThrows<std::invalid_argument>([&] {
            getConflictsDiffs({}, {}, {start, finalCell}, 10,
                std::numeric_limits<int>::max(), {});
        });
    }

    // Transactions preserve unrelated occupants in a shared cell/time without
    // copying their containers, and restore nested nodes after group replacement.
    {
        Grid grid(3, 4);
        auto cell = [&](int x, int y) { return grid.getCellPtr(x, y); };
        auto* a = cell(1, 1);
        auto* b = cell(2, 1);
        const Paths paths {{cell(0, 1), a, b, cell(3, 1)},
            {cell(1, 0), a, b, cell(2, 2)}};
        const Paths replacements {{cell(0, 1), cell(0, 1), a, b, cell(3, 1)},
            {cell(1, 0), cell(1, 0), a, b, cell(2, 2)}};
        const std::vector<Agent> agents {
            agent(10, paths[0].front(), paths[0].back()),
            agent(42, paths[1].front(), paths[1].back())};
        const auto original = buildReservationState(grid, agents, paths);
        auto state = original;
        const auto* shared = &state.vertex_agents.at(a).at(1);
        const int* outsider = &*shared->find(42);
        {
            ReservationTransaction transaction(state);
            transaction.removePath(paths[0], 10);
            requireTest(&state.vertex_agents.at(a).at(1) == shared &&
                &*state.vertex_agents.at(a).at(1).find(42) == outsider,
                "Transaction copied an unrelated occupant or its time entry.");
            requireSameState(state, buildReservationState(grid, agents, paths, 0));
            transaction.insertPath(replacements[0], 10);
            requireTest(&state.vertex_agents.at(a).at(1) == shared,
                "Insertion copied other times of the same cell.");
        }
        requireSameState(state, original);

        // Fail each allocation in turn. Rollback runs while allocations remain
        // disabled, so a hidden allocation during unwinding also fails the test.
        bool completed = false;
        for (int failure = 0; failure < 2000; ++failure) {
            state = original;
            allocation_test::remaining = failure;
            try {
                ReservationTransaction transaction(state);
                transaction.removePath(paths[0], 10);
                transaction.removePath(paths[1], 42);
                transaction.insertPath(replacements[0], 10);
                transaction.insertPath(replacements[1], 42);
                completed = true;
            } catch (const std::bad_alloc&) {
            }
            allocation_test::remaining = -1;
            requireSameState(state, original);
            if (completed) break;
        }
        requireTest(completed, "Allocation-failure sweep never completed the transaction.");
        {
            ReservationTransaction transaction(state);
            transaction.removePath(paths[0], 10);
            transaction.removePath(paths[1], 42);
            transaction.insertPath(replacements[0], 10);
            transaction.insertPath(replacements[1], 42);
            transaction.commit();
        }
        requireSameState(state, buildReservationState(grid, agents, replacements));
        requireOccupancyMatchesPaths(grid, state, replacements);
    }

    // Shared vertices/movements survive one removal; reverse direction is independent.
    {
        Grid grid(3, 4);
        auto* left = grid.getCellPtr(0, 1);
        auto* a = grid.getCellPtr(1, 1);
        auto* b = grid.getCellPtr(2, 1);
        auto* right = grid.getCellPtr(3, 1);
        auto* top = grid.getCellPtr(1, 0);
        auto* bottom = grid.getCellPtr(2, 2);
        Paths paths {{left, a, b, right}, {top, a, b, bottom}, {bottom, b, a, left}};
        std::vector<Agent> agents {agent(10, left, right), agent(42, top, bottom), agent(-7, bottom, left)};
        const auto committed = buildReservationState(grid, agents, paths);
        auto state = committed;
        auto* untouched = grid.getCellPtr(0, 2);
        requireTest(!state.safeIntervalTable.safeIntervalsByCell.contains(untouched), "Unused cell was materialized.");
        repairSafeIntervalTable(state, paths[0], 10);
        requireSameState(state, buildReservationState(grid, agents, paths, 0));
        requireTest(state.vertex_agents.at(a).at(1) == std::unordered_set<int>{42}, "Removed the remaining occupant.");
        requireTest(state.safeIntervalTable.blockedEdgeArrivals.at({b, a}).contains(2), "Shared movement was freed.");
        repairSafeIntervalTable(state, paths[1], 42);
        auto excluded = paths;
        excluded[0].clear();
        excluded[1].clear();
        requireSameState(state, buildReservationState(grid, agents, excluded));
        requireTest(!state.safeIntervalTable.blockedEdgeArrivals.contains({b, a}), "Last edge contribution remains.");
        requireTest(state.safeIntervalTable.blockedEdgeArrivals.at({a, b}).contains(2), "Opposite direction was erased.");
        requireIntervals(state, b, {{0, 0}, {2, infinity}});
        updateReservationState(state, paths[0], 10);
        updateReservationState(state, paths[1], 42);
        requireSameState(state, committed);
        requireTest(!state.safeIntervalTable.safeIntervalsByCell.contains(untouched), "Unused cell was materialized by an update.");
        requireOccupancyMatchesPaths(grid, state, paths);

        // A full-repair group excludes both old paths, then inserts replacements
        // with shifted visits/goals while preserving the outsider's opposite move.
        for (std::size_t i : {0U, 1U}) {
            repairSafeIntervalTable(state, paths[i], agents[i].id);
        }
        requireSameState(state, buildReservationState(grid, agents, excluded));
        requireOccupancyMatchesPaths(grid, state, excluded);
        const Paths replacements {{left, left, a, b, right}, {top, top, top, a, b, bottom}};
        for (std::size_t i : {0U, 1U}) {
            updateReservationState(state, replacements[i], agents[i].id);
            excluded[i] = replacements[i];
            requireSameState(state, buildReservationState(grid, agents, excluded));
            requireOccupancyMatchesPaths(grid, state, excluded);
        }
        requireTest(state.vertex_agents.at(a).at(2) == std::unordered_set<int>({10, -7}),
            "Replacement removed the outsider's shared visit.");
        requireTest(!state.vertex_agents.at(a).contains(1), "Obsolete group occupancy survived.");
        requireTest(state.safeIntervalTable.blockedEdgeArrivals.at({a, b}).contains(2),
            "Group insertion lost the outsider's opposite movement.");
        requireTest(state.goal_reservations.at(right).arrivalTime == 4 &&
            state.goal_reservations.at(bottom).arrivalTime == 5, "Group arrival times were not shifted.");
        requireSameState(committed, buildReservationState(grid, agents, paths));
    }

    // Removing a permanent owner reveals a later visitor; removing the visitor
    // instead never clears the owner's implicit permanent occupancy.
    {
        Grid grid(2, 3);
        auto* start = grid.getCellPtr(0, 0);
        auto* a = grid.getCellPtr(1, 0);
        auto* b = grid.getCellPtr(2, 0);
        auto* y = grid.getCellPtr(2, 1);
        Paths paths {{start, start, start, start, a}, {y, y, y, y, y, y, b, a, b}};
        std::vector<Agent> agents {agent(10, start, a), agent(42, y, b)};
        const auto committed = buildReservationState(grid, agents, paths);
        requireIntervals(committed, a, {{0, 3}});
        auto state = committed;
        repairSafeIntervalTable(state, paths[0], 10);
        requireIntervals(state, a, {{0, 6}, {8, infinity}});
        requireSameState(state, buildReservationState(grid, agents, paths, 0));
        paths[0] = {start, start, a};
        updateReservationState(state, paths[0], 10);
        requireIntervals(state, a, {{0, 1}});
        requireSameState(state, buildReservationState(grid, agents, paths));
        repairSafeIntervalTable(state, paths[1], 42);
        requireIntervals(state, a, {{0, 1}});
        requireTest(!state.vertex_agents.at(a).contains(7), "Removed visitor remains explicit.");
        requireTest(state.goal_reservations.at(a).agentId == 10, "Visitor removal lost the parked owner.");
    }

    // An interior deletion creates a singleton; further deletions join intervals.
    {
        Grid grid(3, 3);
        auto* left = grid.getCellPtr(0, 1);
        auto* a = grid.getCellPtr(1, 1);
        auto* right = grid.getCellPtr(2, 1);
        auto* top = grid.getCellPtr(1, 0);
        auto* bottom = grid.getCellPtr(1, 2);
        Paths paths {{left, left, left, left, left, a, left, a, right},
            {top, top, top, top, top, top, a, bottom}};
        std::vector<Agent> agents {agent(10, left, right), agent(42, top, bottom)};
        auto state = buildReservationState(grid, agents, paths);
        requireIntervals(state, a, {{0, 4}, {8, infinity}});
        repairSafeIntervalTable(state, paths[1], 42);
        requireIntervals(state, a, {{0, 4}, {6, 6}, {8, infinity}});
        updateReservationState(state, paths[1], 42);
        repairSafeIntervalTable(state, paths[0], 10);
        requireIntervals(state, a, {{0, 5}, {7, infinity}});
        repairSafeIntervalTable(state, paths[1], 42);
        requireIntervals(state, a, {{0, infinity}});
        requireSameState(state, buildReservationState(grid, {}, {}));
    }

    // Contract failures are discovered before mutation. Empty paths are no-ops.
    {
        Grid grid(1, 3);
        auto* a = grid.getCellPtr(0, 0);
        auto* b = grid.getCellPtr(1, 0);
        auto* c = grid.getCellPtr(2, 0);
        Paths paths {{a, b, c}, {}};
        std::vector<Agent> agents {agent(42, a, c), agent(10, b, a)};
        const auto committed = buildReservationState(grid, agents, paths);
        auto state = committed;
        requireThrows<std::logic_error>([&] { repairSafeIntervalTable(state, paths[0], 0); });
        requireThrows<std::logic_error>([&] { repairSafeIntervalTable(state, {a, a, c}, 42); });
        requireThrows<std::logic_error>([&] { repairSafeIntervalTable(state, {b, c}, 42); });
        requireThrows<std::logic_error>([&] { updateReservationState(state, {b, c}, 10); });
        requireThrows<std::logic_error>([&] { updateReservationState(state, {a}, 42); });
        requireThrows<std::invalid_argument>([&] { repairSafeIntervalTable(state, {nullptr}, 42); });
        requireThrows<std::invalid_argument>([&] { updateReservationState(state, {a, nullptr}, 10); });
        repairSafeIntervalTable(state, {}, 42);
        updateReservationState(state, {}, 42);
        requireSameState(state, committed);
        requireSameState(state, buildReservationState(grid, agents, paths, 1));
        repairSafeIntervalTable(state, paths[0], 42);
        const auto empty = state;
        requireThrows<std::logic_error>([&] { repairSafeIntervalTable(state, paths[0], 42); });
        requireSameState(state, empty);
        updateReservationState(state, {a}, 42);
        requireIntervals(state, a, {});
        requireTest(state.goal_reservations.at(a).arrivalTime == 0 &&
            state.vertex_agents.at(a).at(0).contains(42), "A unit path lost its explicit or permanent ownership.");
        requireTest(state.safeIntervalTable.blockedEdgeArrivals.empty(), "A unit path registered an edge.");
    }

    // A synthetic far-future owner exercises sentinel arithmetic without a huge list.
    {
        Grid grid(1, 3);
        auto* a = grid.getCellPtr(1, 0);
        std::list<Cell*> path {grid.getCellPtr(0, 0), a, grid.getCellPtr(2, 0)};
        auto state = buildReservationState(grid, {}, {});
        state.vertex_agents[a][infinity - 1].insert(10);
        state.goal_reservations[a] = {10, infinity - 1};
        updateReservationState(state, path, 42);
        requireIntervals(state, a, {{0, 0}, {2, infinity - 2}});
        repairSafeIntervalTable(state, path, 42);
        requireIntervals(state, a, {{0, infinity - 2}});
    }

    // Repeated, reproducible replacement sequences catch stale shifted tails,
    // cross-agent multiplicity, waits, revisits and empty slots.
    {
        Grid grid(6, 6);
        std::mt19937 random(8042);
        const std::vector<int> ids {10, 42, -7, 91, 305};
        std::vector<Agent> agents;
        Paths paths;
        for (std::size_t i = 0; i < ids.size(); ++i) {
            auto* start = grid.getCellPtr(static_cast<int>(i), 0);
            auto* goal = grid.getCellPtr(5 - static_cast<int>(i), 5);
            agents.push_back(agent(ids[i], start, goal));
            paths.push_back(randomPath(grid, start, goal, random));
        }
        auto state = buildReservationState(grid, agents, paths);
        for (int iteration = 0; iteration < 100; ++iteration) {
            const auto i = static_cast<std::size_t>(iteration) % ids.size();
            repairSafeIntervalTable(state, paths[i], ids[i]);
            requireSameState(state, buildReservationState(grid, agents, paths, i));
            const auto& a = agents[i];
            paths[i] = iteration % 13 == 0 ? std::list<Cell*>{} : randomPath(grid,
                grid.getCellPtr(a.startPosition.x, a.startPosition.y),
                grid.getCellPtr(a.goalPosition.x, a.goalPosition.y), random);
            updateReservationState(state, paths[i], ids[i]);
            requireSameState(state, buildReservationState(grid, agents, paths));
            requireOccupancyMatchesPaths(grid, state, paths);
        }
    }

    // An impossible component precedes a repairable crossing. Both adapters must
    // preserve reservations on failure.
    for (auto strategy : {LocalRepairStrategy::RESOLVE_BY_AGENT, LocalRepairStrategy::RESOLVE_BY_TIME}) {
        std::vector<std::vector<int>> freeCells {{0, 0, 0, 1, 1, 1}, {1, 1, 0, 1, 1, 1}, {0, 0, 0, 1, 1, 1}};
        Grid coordinates(3, 6);
        std::vector<Agent> agents {
            agent(10, coordinates.getCellPtr(0, 1), coordinates.getCellPtr(1, 1)),
            agent(42, coordinates.getCellPtr(1, 1), coordinates.getCellPtr(0, 1)),
            agent(91, coordinates.getCellPtr(3, 1), coordinates.getCellPtr(5, 1)),
            agent(305, coordinates.getCellPtr(4, 0), coordinates.getCellPtr(4, 2))
        };
        Instance instance(&freeCells, 3, 6, agents);
        Grid& grid = const_cast<Grid&>(instance.getGrid());
        const auto iterative = LocalPathRepairIterativeSolver(instance, strategy).solve();
        const auto parallel = LocalPathRepairParallelSolver(instance, 3, strategy).solve();
        requireTest(!iterative.metrics.success && !parallel.metrics.success, "An impossible component succeeded.");
        requireTest(iterative.paths == parallel.paths, "Adapters differ after rejection.");
        requireSameState(iterative.reservations, parallel.reservations);
        requireSameState(iterative.reservations, buildReservationState(grid, instance.getAgents(), iterative.paths));
        if (strategy == LocalRepairStrategy::RESOLVE_BY_AGENT) {
            requireTest(iterative.paths == iterative.initialPaths, "Rejection partially committed a path.");
        } else {
            requireTest(iterative.remainingConflicts.vertexEvents.empty(), "The crossing was not repaired.");
        }
    }

    // The nearest anchor contains a conflict, but also removes an affected old
    // conflict. Total-count validation rejects it while the net-zero policy
    // accepts it; the shared repair engine must remain transactionally valid.
    for (auto strategy : {LocalRepairStrategy::RESOLVE_BY_AGENT, LocalRepairStrategy::RESOLVE_BY_TIME}) {
        std::vector<std::vector<int>> freeCells(3, std::vector<int>(6, 1));
        Grid coordinates(3, 6);
        const std::vector<Agent> agents {
            agent(10, coordinates.getCellPtr(0, 1), coordinates.getCellPtr(5, 1)),
            agent(42, coordinates.getCellPtr(2, 0), coordinates.getCellPtr(2, 2)),
            agent(91, coordinates.getCellPtr(4, 0), coordinates.getCellPtr(4, 2))
        };
        Instance instance(&freeCells, 3, 6, agents);
        Grid& grid = instance.getGrid();
        auto cell = [&](int x, int y) { return grid.getCellPtr(x, y); };
        const Paths initialPaths {
            {cell(0, 1), cell(0, 1), cell(1, 1), cell(1, 1), cell(2, 1), cell(3, 1), cell(4, 1), cell(5, 1)},
            {cell(2, 0), cell(2, 0), cell(2, 0), cell(2, 0), cell(2, 1), cell(2, 2)},
            {cell(4, 0), cell(4, 0), cell(4, 0), cell(4, 0), cell(4, 0), cell(4, 0), cell(4, 0), cell(4, 1), cell(4, 2)}
        };
        const auto others = buildReservationState(grid, instance.getAgents(), initialPaths, 0);
        AStarSippSolver sipp;
        std::list<Cell*> nearest {cell(0, 1), cell(0, 1), cell(1, 1)};
        const auto bridge = sipp.solve(grid, cell(1, 1), cell(3, 1),
            others.safeIntervalTable, 3, AStarSippSolver::GoalOccupation::Transient);
        requireTest(!bridge.empty(), "Nearest-anchor fixture has no bridge.");
        nearest.insert(nearest.end(), bridge.begin(), bridge.end());
        nearest.insert(nearest.end(), {cell(4, 1), cell(5, 1)});
        requireTest(!canAcceptNewPath(others.vertex_agents, others.goal_reservations,
            nearest, instance.getAgents()[0].id, 0, 0),
            "Nearest-anchor fixture must shift the suffix into a conflict.");
        const SolutionConflicts initialConflicts = getCollision(initialPaths);
        const std::list<Cell*> nearestSuffix(
            std::next(nearest.cbegin(), 3), nearest.cend());
        const ConflictsDiffs nearestDiffs = getConflictsDiffs(
            others.vertex_agents, others.goal_reservations, nearestSuffix,
            instance.getAgents()[0].id, 3, initialConflicts.byAgent[0]);
        requireTest(nearestDiffs.balance <= 0 &&
            !nearestDiffs.disappearedConflicts.empty(),
            "The conflicting nearest anchor did not offset an old conflict.");
        const auto result = repairInitialPaths(instance, initialPaths,
            std::chrono::steady_clock::now(), strategy);
        requireTest(result.metrics.success && validateSolution(result.paths),
            "Net-balance repair did not finish with a valid solution.");
        requireTest(result.initialPaths == initialPaths, "Anchor retries changed the initial paths.");
        requireSameState(result.reservations, buildReservationState(grid, instance.getAgents(), result.paths));
    }

    // These local anchors contain a candidate conflict, but net comparison may
    // accept them after accounting for the old conflicts they remove.
    for (auto strategy : {LocalRepairStrategy::RESOLVE_BY_AGENT, LocalRepairStrategy::RESOLVE_BY_TIME}) {
        std::vector<std::vector<int>> freeCells(3, std::vector<int>(6, 1));
        Grid coordinates(3, 6);
        const std::vector<Agent> agents {
            agent(10, coordinates.getCellPtr(0, 1), coordinates.getCellPtr(5, 1)),
            agent(42, coordinates.getCellPtr(2, 0), coordinates.getCellPtr(2, 2)),
            agent(91, coordinates.getCellPtr(4, 2), coordinates.getCellPtr(3, 0))
        };
        Instance instance(&freeCells, 3, 6, agents);
        Grid& grid = instance.getGrid();
        auto cell = [&](int x, int y) { return grid.getCellPtr(x, y); };
        const Paths initialPaths {
            {cell(0, 1), cell(1, 1), cell(2, 1), cell(3, 1), cell(4, 1), cell(4, 0), cell(5, 0), cell(5, 1)},
            {cell(2, 0), cell(2, 0), cell(2, 1), cell(2, 2)},
            {cell(4, 2), cell(4, 2), cell(4, 2), cell(4, 2), cell(4, 2), cell(4, 1), cell(3, 1), cell(3, 0)}
        };
        const auto others = buildReservationState(grid, instance.getAgents(), initialPaths, 0);
        const SolutionConflicts initialConflicts = getCollision(initialPaths);
        AStarSippSolver sipp;
        for (int anchor : {1, 0}) {
            std::list<Cell*> candidate;
            if (anchor == 1) candidate.push_back(cell(0, 1));
            const auto bridge = sipp.solve(grid, cell(anchor, 1), cell(3, 1),
                others.safeIntervalTable, anchor, AStarSippSolver::GoalOccupation::Transient);
            requireTest(!bridge.empty(), "Fallback fixture has no local bridge.");
            candidate.insert(candidate.end(), bridge.begin(), bridge.end());
            candidate.insert(candidate.end(), {cell(4, 1), cell(4, 0), cell(5, 0), cell(5, 1)});
            requireTest(!canAcceptNewPath(others.vertex_agents, others.goal_reservations,
                candidate, instance.getAgents()[0].id, 0, 0),
                "Every net-balance fixture anchor must produce a vertex conflict.");
            const std::list<Cell*> candidateSuffix(
                std::next(candidate.cbegin(), anchor), candidate.cend());
            const ConflictsDiffs differences = getConflictsDiffs(
                others.vertex_agents, others.goal_reservations, candidateSuffix,
                instance.getAgents()[0].id, anchor, initialConflicts.byAgent[0]);
            requireTest(differences.balance <= 0,
                "Removed old conflicts did not offset the candidate conflict.");
        }
        const auto result = repairInitialPaths(instance, initialPaths,
            std::chrono::steady_clock::now(), strategy);
        requireTest(result.metrics.success && validateSolution(result.paths),
            "Net-balance candidates did not lead to a valid solution.");
        requireTest(result.initialPaths == initialPaths, "Repair changed the initial paths.");
        requireSameState(result.reservations, buildReservationState(grid, instance.getAgents(), result.paths));
    }

    // A collision at the first agent's goal remains repairable under the net
    // policy, whether the engine selects a local bridge or complete fallback.
    for (auto strategy : {LocalRepairStrategy::RESOLVE_BY_AGENT, LocalRepairStrategy::RESOLVE_BY_TIME}) {
        std::vector<std::vector<int>> freeCells(2, std::vector<int>(2, 1));
        Grid coordinates(2, 2);
        std::vector<Agent> agents {
            agent(10, coordinates.getCellPtr(0, 0), coordinates.getCellPtr(1, 0)),
            agent(42, coordinates.getCellPtr(1, 1), coordinates.getCellPtr(0, 0))
        };
        Instance instance(&freeCells, 2, 2, agents);
        Grid& grid = instance.getGrid();
        const Paths initialPaths {
            {grid.getCellPtr(0, 0), grid.getCellPtr(1, 0)},
            {grid.getCellPtr(1, 1), grid.getCellPtr(1, 0), grid.getCellPtr(0, 0)}
        };
        Paths fullDetour = initialPaths;
        fullDetour[0] = {grid.getCellPtr(0, 0), grid.getCellPtr(0, 1),
            grid.getCellPtr(1, 1), grid.getCellPtr(1, 0)};
        requireTest(validateSolution(fullDetour), "The full-detour fixture is not solvable.");

        const auto result = repairInitialPaths(instance, initialPaths,
            std::chrono::steady_clock::now(), strategy);
        requireTest(result.metrics.success && validateSolution(result.paths),
            "Net-balance repair did not repair the goal conflict.");
        requireSameState(result.reservations, buildReservationState(grid, instance.getAgents(), result.paths));
    }
    return 0;
}
