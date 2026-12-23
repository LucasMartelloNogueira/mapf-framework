#include "local_path_repair_solver_common.hpp"
#include "solver_utils.hpp"

#include "mapf/pathfinding/a_star_sipp.hpp"
#include "mapf/utils.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace mapf::local_path_repair_detail {

    namespace {
        struct SelectedConflict {
            std::size_t pathIndex;
            std::variant<CellConflict, EdgeConflict> conflict;
        };

        std::uint64_t avalanche64(std::uint64_t value) {
            value ^= value >> 30;
            value *= UINT64_C(0xbf58476d1ce4e5b9);
            value ^= value >> 27;
            value *= UINT64_C(0x94d049bb133111eb);
            value ^= value >> 31;
            return value;
        }

        Hash128 mix128(
            std::uint64_t first,
            std::uint64_t second,
            std::uint64_t domain
        ) {
            const std::uint64_t low = avalanche64(
                first ^ std::rotl(second, 17) ^ domain
            );
            const std::uint64_t high = avalanche64(
                second ^ std::rotl(first, 41) ^ ~domain ^ low
            );
            return {low, high};
        }

        // Cell identity must be stable across grids at different addresses.
        std::uint64_t cellId(const Cell* cell, int width) {
            return static_cast<std::uint64_t>(cell->position.y) * static_cast<std::uint64_t>(width)
                + static_cast<std::uint64_t>(cell->position.x);
        }

        Hash128 hashPath(const std::list<Cell*>& path, int gridWidth) {
            constexpr std::uint64_t PATH_STEP_DOMAIN = UINT64_C(0x6f52f24f9b3d4a71);
            constexpr std::uint64_t PATH_LENGTH_DOMAIN = UINT64_C(0xb8a7d6c519e2430f);

            Hash128 hash;
            std::uint64_t time = 0;
            for (const Cell* cell : path) {
                hash ^= mix128(time, cellId(cell, gridWidth), PATH_STEP_DOMAIN);
                ++time;
            }
            hash ^= mix128(
                static_cast<std::uint64_t>(path.size()),
                0,
                PATH_LENGTH_DOMAIN
            );
            return hash;
        }

        Hash128 agentContribution(std::size_t agentIndex, const Hash128& pathHash) {
            constexpr std::uint64_t AGENT_DOMAIN = UINT64_C(0xd37c8e9a41b5620f);
            const Hash128 indexedLow = mix128(
                static_cast<std::uint64_t>(agentIndex),
                pathHash.low,
                AGENT_DOMAIN
            );
            const Hash128 indexedHigh = mix128(
                static_cast<std::uint64_t>(agentIndex),
                pathHash.high,
                ~AGENT_DOMAIN
            );
            return indexedLow ^ indexedHigh;
        }

        // Bind each sorted group to its event before combining events with XOR.
        Hash128 mixParticipants(Hash128 event, const std::unordered_set<int>& ids,
            std::uint64_t groupDomain
        ) {
            constexpr std::uint64_t MEMBER_DOMAIN = UINT64_C(0x9c86f1e337483ba5);
            std::vector<int> ordered(ids.begin(), ids.end());
            std::sort(ordered.begin(), ordered.end());
            event = mix128(event.low, event.high ^ ordered.size(), groupDomain);
            for (int id : ordered) {
                event = mix128(event.low, event.high ^ static_cast<std::uint64_t>(id), MEMBER_DOMAIN);
            }
            return event;
        }

        // Full snapshots and differences use exactly the same event contributions.
        template<class Events>
        Hash128 hashEventMaps(const Events& events, int width) {
            constexpr std::uint64_t VERTEX_DOMAIN = UINT64_C(0x25172c774f2c5b81);
            constexpr std::uint64_t EDGE_DOMAIN = UINT64_C(0x8da53c96ad219f37);
            constexpr std::uint64_t ARRIVAL_DOMAIN = UINT64_C(0x576f32059c358f63);
            constexpr std::uint64_t OCCUPANTS_DOMAIN = UINT64_C(0xf263724e53e16d4b);
            constexpr std::uint64_t FORWARD_DOMAIN = UINT64_C(0x7184b98ce23aa1d7);
            constexpr std::uint64_t REVERSE_DOMAIN = UINT64_C(0x30ca69f18df3be25);

            Hash128 hash;
            for (const auto& [key, event] : events.vertexEvents) {
                const auto vertex = mix128(cellId(key.cell, width), key.time, VERTEX_DOMAIN);
                hash ^= mixParticipants(vertex, event.participants, OCCUPANTS_DOMAIN);
            }
            for (const auto& [key, event] : events.edgeEvents) {
                // Both maps store the canonical makeEdgeTime orientation.
                auto edge = mix128(cellId(key.first, width), cellId(key.second, width), EDGE_DOMAIN);
                edge = mix128(edge.low, edge.high ^ key.time, ARRIVAL_DOMAIN);
                edge = mixParticipants(edge, event.forward, FORWARD_DOMAIN);
                hash ^= mixParticipants(edge, event.reverse, REVERSE_DOMAIN);
            }
            return hash;
        }

        bool isValidStep(Cell* from, Cell* to) {
            if (from == nullptr || to == nullptr) {
                return false;
            }

            if (from == to) {
                return true;
            }

            const int distance =
                std::abs(from->position.x - to->position.x) +
                std::abs(from->position.y - to->position.y);
            return distance == 1;
        }

        bool structurallyValid(const std::list<Cell*>& path, Cell* start, Cell* goal) {
            if (path.empty() || path.size() > static_cast<std::size_t>(SAFE_INTERVAL_INFINITY) ||
                path.front() != start || path.back() != goal) {
                return false;
            }
            Cell* previous = nullptr;
            for (Cell* cell : path) {
                if (cell == nullptr || !cell->isFree ||
                    (previous != nullptr && !isValidStep(previous, cell))) {
                    return false;
                }
                previous = cell;
            }
            return true;
        }

        std::optional<SelectedConflict> selectByAgent(const SolutionConflicts& conflicts) {
            for (std::size_t i = 0; i < conflicts.byAgent.size(); ++i) {
                if (!conflicts.byAgent[i].empty()) {
                    return SelectedConflict{i, conflicts.byAgent[i].front()};
                }
            }
            return std::nullopt;
        }

        std::optional<SelectedConflict> selectByTime(const SolutionConflicts& conflicts) {
            std::optional<SelectedConflict> earliest;
            for (std::size_t i = 0; i < conflicts.byAgent.size(); ++i) {
                const auto& records = conflicts.byAgent[i];
                // Iteration order breaks identical-record ties by path index.
                if (!records.empty() && (!earliest ||
                    conflictRecordComesBefore(records.front(), earliest->conflict))) {
                    earliest = SelectedConflict{i, records.front()};
                }
            }
            return earliest;
        }

        std::vector<std::size_t> adaptiveAnchors(std::size_t initialAnchor) {
            std::vector<std::size_t> anchors;
            std::unordered_set<std::size_t> seen;
            std::size_t anchor = initialAnchor;

            while (seen.insert(anchor).second) {
                anchors.push_back(anchor);
                if (anchor == 0) {
                    break;
                }

                anchor /= 2;
            }

            return anchors;
        }

        // Keep the path, the hashes evaluated for it and its repair metadata together.
        struct AcceptedRepair {
            std::list<Cell*> path;
            CandidateHashes hashes;
            int start;
            int outcome;
        };

        // All attempts for one selected conflict see the same excluded-agent reservations.
        struct RepairSearch {
            LocalPathRepairResult& result;
            const RepairHistory& history;
            int maxNewConflicts;
            std::size_t activeIndex;
            int agentId;
            const std::vector<Cell*> oldPath;

            // Check the complete path, but only scan conflicts from the anchor onward.
            std::optional<AcceptedRepair> evaluate(std::list<Cell*> path, int start, int outcome) const {
                if (!structurallyValid(path, oldPath.front(), oldPath.back())) return std::nullopt;
                std::list<Cell*> suffix;
                if (start > 0) suffix.assign(std::next(path.cbegin(), start), path.cend());
                const auto differences = solver_utils::getConflictsDiffs(
                    result.reservations.vertex_agents, result.reservations.goal_reservations,
                    start == 0 ? path : suffix, agentId, start, result.remainingConflicts,
                    activeIndex, oldPath);
                const auto hashes = history.evaluate(path, activeIndex, differences, maxNewConflicts, result);
                if (!hashes) return std::nullopt;
                return AcceptedRepair{std::move(path), *hashes, start, outcome};
            }

            // Try each anchor in order, then apply the same evaluation to a full replan.
            std::optional<AcceptedRepair> find(Grid& grid, AStarSippSolver& sipp,
                const std::variant<CellConflict, EdgeConflict>& conflict
            ) const {
                if (oldPath.empty()) return std::nullopt;
                const int time = conflictTime(conflict);
                const std::size_t reconnect = static_cast<std::size_t>(time)
                    + (std::holds_alternative<CellConflict>(conflict) ? 1 : 0);
                const auto& table = result.reservations.safeIntervalTable;
                if (time > 0 && reconnect < oldPath.size()) {
                    const auto occupation = reconnect + 1 == oldPath.size()
                        ? AStarSippSolver::GoalOccupation::Permanent
                        : AStarSippSolver::GoalOccupation::Transient;
                    const auto anchors = adaptiveAnchors(static_cast<std::size_t>(time - 1));
                    for (std::size_t ordinal = 0; ordinal < anchors.size(); ++ordinal) {
                        const auto anchor = anchors[ordinal];
                        auto path = sipp.solve(grid, oldPath[anchor], oldPath[reconnect], table,
                            static_cast<int>(anchor), occupation);
                        if (!structurallyValid(path, oldPath[anchor], oldPath[reconnect])) continue;
                        const std::size_t tail = oldPath.size() - reconnect - 1;
                        const std::size_t limit = SAFE_INTERVAL_INFINITY;
                        if (anchor > limit || path.size() > limit - anchor ||
                            tail > limit - anchor - path.size()) continue;

                        // Reuse the bridge nodes without duplicating its endpoints.
                        path.insert(path.begin(), oldPath.begin(), std::next(oldPath.begin(), anchor));
                        path.insert(path.end(), std::next(oldPath.begin(), reconnect + 1), oldPath.end());
                        auto accepted = evaluate(std::move(path), static_cast<int>(anchor), static_cast<int>(ordinal));
                        if (accepted) return accepted;
                    }
                }
                return evaluate(sipp.solve(grid, oldPath.front(), oldPath.back(), table, 0,
                    AStarSippSolver::GoalOccupation::Permanent), 0, AGENT_FULL_REPLAN);
            }
        };

        // Publish an approved replacement only once all allocating operations succeed.
        bool repairSelected(Grid& grid, AStarSippSolver& sipp, const SelectedConflict& selected,
            int agentId, LocalPathRepairResult& result, RepairHistory& history, int maxNewConflicts
        ) {
            auto& path = result.paths[selected.pathIndex];
            const RepairSearch search{result, history, maxNewConflicts, selected.pathIndex, agentId,
                {path.begin(), path.end()}};
            solver_utils::ReservationTransaction repair(result.reservations);
            repair.removePath(path, agentId);
            auto accepted = search.find(grid, sipp, selected.conflict);
            if (!accepted) {
                repair.rollback();
                result.agentAnchorsIndex[agentId] = AGENT_REPAIR_FAILED;
                return false;
            }

            repair.insertPath(accepted->path, agentId);
            UpdateSolutionConflictsV2(accepted->path, result.reservations, result.remainingConflicts,
                static_cast<int>(selected.pathIndex), accepted->start);
            history.confirm(selected.pathIndex, accepted->hashes);
            static_assert(std::is_nothrow_move_assignable_v<std::list<Cell*>>);
            path = std::move(accepted->path);
            repair.commit();
            result.agentAnchorsIndex[agentId] = accepted->outcome;
            return true;
        }
    }

    std::size_t Hash128Hasher::operator()(const Hash128& hash) const {
        return static_cast<std::size_t>(avalanche64(hash.low ^ std::rotl(hash.high, 29)));
    }

    Hash128 hashEvents(const SolutionConflicts& events, int width) {
        return hashEventMaps(events, width);
    }

    Hash128 hashEvents(const solver_utils::ConflictEvents& events, int width) {
        return hashEventMaps(events, width);
    }

    RepairHistory::RepairHistory(const LocalPathRepairResult& initial, int width)
        : width(width), conflictHash(hashEvents(initial.remainingConflicts, width)) {
        pathHashes.reserve(initial.paths.size());
        for (std::size_t i = 0; i < initial.paths.size(); ++i) {
            pathHashes.push_back(hashPath(initial.paths[i], width));
            configHash ^= agentContribution(i, pathHashes.back());
        }
        visitedConfigurations.insert(configHash);
        conflictHashSet.insert(conflictHash);
    }

    std::optional<CandidateHashes> RepairHistory::evaluate(
        const std::list<Cell*>& path, std::size_t activeIndex,
        const solver_utils::ConflictsDiffs& differences, int maxNewConflicts,
        LocalPathRepairResult& result
    ) const {
        const auto& changes = differences.global.value();
        const Hash128 conflicts = conflictHash ^ hashEvents(changes.removed, width)
            ^ hashEvents(changes.added, width);
        const bool repeatedConflicts = conflictHashSet.contains(conflicts);
        if (repeatedConflicts) ++result.sameConflictHashCounter;

        // Preserve the existing path counter's balance filter, even on a double hit.
        if (differences.balance > maxNewConflicts) return std::nullopt;
        const Hash128 newPathHash = hashPath(path, width);
        const Hash128 configuration = configHash ^ agentContribution(activeIndex, pathHashes[activeIndex])
            ^ agentContribution(activeIndex, newPathHash);
        const bool repeatedPaths = visitedConfigurations.contains(configuration);
        if (repeatedPaths) ++result.sameConfigCounter;
        if (repeatedConflicts || repeatedPaths) return std::nullopt;
        return CandidateHashes{newPathHash, configuration, conflicts};
    }

    void RepairHistory::confirm(std::size_t activeIndex, const CandidateHashes& accepted) {
        visitedConfigurations.insert(accepted.configuration);
        conflictHashSet.insert(accepted.conflicts);
        pathHashes[activeIndex] = accepted.path;
        configHash = accepted.configuration;
        conflictHash = accepted.conflicts;
    }

    void validateLocalRepairStrategy(LocalRepairStrategy strategy) {
        switch (strategy) {
        case LocalRepairStrategy::RESOLVE_BY_AGENT:
        case LocalRepairStrategy::RESOLVE_BY_TIME:
            return;
        default:
            throw std::invalid_argument("Unknown local repair strategy.");
        }
    }

    LocalPathRepairResult repairInitialPaths(
        const Instance& instance,
        std::vector<std::list<Cell*>> initialPaths,
        std::chrono::steady_clock::time_point startedAt,
        LocalRepairStrategy localRepairStrategy,
        int maxNewConflicts
    ) {
        validateLocalRepairStrategy(localRepairStrategy);
        if (maxNewConflicts < 0) {
            throw std::invalid_argument("The maximum number of new conflicts must be nonnegative.");
        }
        const std::vector<Agent>& agents = instance.getAgents();
        if (initialPaths.size() != agents.size()) {
            throw std::invalid_argument("Initial paths must be aligned with instance agents.");
        }
        Grid& grid = const_cast<Grid&>(instance.getGrid());

        LocalPathRepairResult result;
        result.agentAnchorsIndex.assign(agents.size(), AGENT_PATH_UNCHANGED);
        result.initialPaths = std::move(initialPaths);
        result.paths = result.initialPaths;
        result.initialConflicts = getCollision(result.initialPaths);
        result.remainingConflicts = result.initialConflicts;
        result.reservations = solver_utils::buildReservationState(grid, agents, result.paths);

        RepairHistory history(result, instance.getNumCols());
        AStarSippSolver sipp;

        const auto conflictSelectStrategy = localRepairStrategy == LocalRepairStrategy::RESOLVE_BY_AGENT ? selectByAgent : selectByTime;
        
        while (!result.remainingConflicts.empty()) {
            
            const auto selectedConflict = conflictSelectStrategy(result.remainingConflicts);
            bool error = false;

            if (!selectedConflict) {
                error = true;
            }

            if (selectedConflict) {
                error = !repairSelected(
                    grid, 
                    sipp, 
                    *selectedConflict, 
                    agents[selectedConflict->pathIndex].id,
                    result, history, 
                    maxNewConflicts
                );
            }

            if (error) {
                solver_utils::updateResultMetrics(result, agents, false, startedAt);
                return result;
            }
        }

        solver_utils::updateResultMetrics(result, agents, true, startedAt);
        return result;
    }

}
