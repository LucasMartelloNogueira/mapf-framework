#pragma once

#include "mapf/core/cell.hpp"
#include "mapf/core/instance.hpp"
#include "mapf/core/result.hpp"
#include "mapf/solvers/local_path_repair_solver.hpp"

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <list>
#include <optional>
#include <string>
#include <vector>

namespace mapf::experiments {

    enum class ConflictType {
        Vertex,
        Edge
    };

    struct ConflictRecord {
        Cell* cell1;
        Cell* cell2;
        int timestep;
        ConflictType type;
        std::vector<int> agentIds;
    };

    struct ExperimentRunResult {
        Result metrics;
        std::vector<std::list<Cell*>> initialPaths;
        std::vector<std::list<Cell*>> solutionPaths;
        // Empty when unavailable; otherwise one local-anchor ordinal or
        // AGENT_PATH_UNCHANGED / AGENT_FULL_REPLAN / AGENT_REPAIR_FAILED per agent.
        std::vector<int> agentAnchorsIndex;
        // Repeated configurations rejected by local repair; zero when unavailable.
        std::size_t sameConfigCounter = 0;
        // Repeated conflict configurations per local solve, zero for other solvers.
        std::size_t sameConflictHashCounter = 0;
        int numAgents = 0;
        std::string solver;
        bool multithreading = false;
        std::size_t numThreads = 1;
        bool localRepair = false;
        std::optional<LocalRepairStrategy> localRepairStrategy = std::nullopt;
        int maxNewConflicts = 0;
    };

    struct ExperimentOutputPaths {
        std::string prefix;
        std::filesystem::path directory;
        std::filesystem::path stats;
        std::filesystem::path solution;
        std::filesystem::path conflicts;
    };

    std::filesystem::path repositoryRoot();
    std::filesystem::path makeResultPath();
    ExperimentOutputPaths makeExperimentOutputPaths(
        const std::filesystem::path& outputFolder = {}
    );
    double elapsedSeconds(std::chrono::steady_clock::time_point startedAt);

    std::vector<ConflictRecord> normalizeConflicts(
        const Instance& instance,
        const std::vector<std::list<Cell*>>& paths
    );

    bool writeExperimentArtifacts(
        const Instance& instance,
        const ExperimentRunResult& run,
        double experimentTimeSeconds,
        const std::filesystem::path& outputFolder = {}
    );

    bool writeExperimentResult(
        const Instance& instance,
        const Result& result,
        double experimentTimeSeconds
    );

}
