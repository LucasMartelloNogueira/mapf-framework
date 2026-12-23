#pragma once

#include "mapf/core/instance.hpp"
#include "mapf/solvers/local_path_repair_solver.hpp"
#include "solver_utils.hpp"

#include <chrono>
#include <cstdint>
#include <list>
#include <optional>
#include <unordered_set>
#include <vector>

namespace mapf::local_path_repair_detail {

    struct Hash128 {
        std::uint64_t low = 0;
        std::uint64_t high = 0;

        bool operator==(const Hash128&) const = default;

        Hash128& operator^=(const Hash128& other) {
            low ^= other.low;
            high ^= other.high;
            return *this;
        }

        friend Hash128 operator^(Hash128 first, const Hash128& second) {
            return first ^= second;
        }
    };

    struct Hash128Hasher {
        std::size_t operator()(const Hash128& hash) const;
    };

    // Hash global events once per key, including the participant groups.
    Hash128 hashEvents(const SolutionConflicts& events, int width);
    Hash128 hashEvents(const solver_utils::ConflictEvents& events, int width);

    struct CandidateHashes {
        Hash128 path;
        Hash128 configuration;
        Hash128 conflicts;
    };

    // Tracks confirmed path and conflict configurations for one repair run.
    class RepairHistory {
    public:
        RepairHistory(const LocalPathRepairResult& initial, int width);

        // Count repeated attempts without registering rejected hashes.
        std::optional<CandidateHashes> evaluate(
            const std::list<Cell*>& path, std::size_t activeIndex,
            const solver_utils::ConflictsDiffs& differences, int maxNewConflicts,
            LocalPathRepairResult& result) const;

        // Register an accepted candidate after updating the conflict index.
        void confirm(std::size_t activeIndex, const CandidateHashes& accepted);

    private:
        int width;
        std::vector<Hash128> pathHashes;
        Hash128 configHash;
        Hash128 conflictHash;
        std::unordered_set<Hash128, Hash128Hasher> visitedConfigurations;
        std::unordered_set<Hash128, Hash128Hasher> conflictHashSet;
    };

    void validateLocalRepairStrategy(LocalRepairStrategy strategy);

    LocalPathRepairResult repairInitialPaths(
        const Instance& instance,
        std::vector<std::list<Cell*>> initialPaths,
        std::chrono::steady_clock::time_point startedAt,
        LocalRepairStrategy localRepairStrategy,
        int maxNewConflicts = 0
    );

}
