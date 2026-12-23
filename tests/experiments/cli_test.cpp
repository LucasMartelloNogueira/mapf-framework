#include "experiment_utils.hpp"
#include "test_support.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <utility>
#include <vector>

int runCli(int argc, char* argv[]);

namespace {
    int invoke(std::vector<std::string> arguments) {
        std::vector<char*> argv;
        argv.reserve(arguments.size());
        for (std::string& argument : arguments) {
            argv.push_back(argument.data());
        }
        return runCli(static_cast<int>(argv.size()), argv.data());
    }

    std::set<std::filesystem::path> resultDirectories() {
        std::set<std::filesystem::path> directories;
        const std::filesystem::path results =
            mapf::experiments::repositoryRoot() / "results";
        if (!std::filesystem::exists(results)) {
            return directories;
        }

        for (const std::filesystem::directory_entry& entry :
            std::filesystem::directory_iterator(results)) {
            if (entry.is_directory()) {
                directories.insert(entry.path());
            }
        }
        return directories;
    }

    std::filesystem::path findNewDirectory(
        const std::set<std::filesystem::path>& before
    ) {
        std::vector<std::filesystem::path> added;
        for (const std::filesystem::path& path : resultDirectories()) {
            if (!before.contains(path)) {
                added.push_back(path);
            }
        }
        requireTest(added.size() == 1, "CLI did not create exactly one run directory.");
        return added.front();
    }

    std::string readFile(const std::filesystem::path& path) {
        std::ifstream input(path);
        return std::string(
            std::istreambuf_iterator<char>(input),
            std::istreambuf_iterator<char>()
        );
    }

    void requireSuccessfulRun(
        const std::filesystem::path& mapPath,
        const std::filesystem::path& scenarioPath,
        const std::string& solver,
        bool parallel
    ) {
        std::vector<std::string> arguments {
            "mapf_app",
            "-agents",
            "1",
            "-solver",
            solver,
            "-scen",
            scenarioPath.string(),
            "-map",
            mapPath.string()
        };
        if (parallel) {
            arguments.push_back("-threads");
            arguments.push_back("2");
        }
        const bool localRepair = solver == "LocalPathRepairIterativeSolver" ||
            solver == "LocalPathRepairParallelSolver";

        const std::set<std::filesystem::path> before = resultDirectories();
        requireTest(invoke(std::move(arguments)) == 0, solver + " CLI run failed.");
        const std::filesystem::path directory = findNewDirectory(before);
        const std::string prefix = directory.filename().string();
        const std::string stats = readFile(
            directory / (prefix + "_stats.csv")
        );
        requireTest(
            stats.rfind(
                "map,instance_name,num_agents,success,paths_resolved,sumOfCosts,makespan,injustice,durationSeconds,time,multithreading,num_threads,solver,local_repair_strategy,maxNewConflicts,sameConfigCounter,sameConflictHashCounter,num_inital_conflicts,num_resolved_conflicts,num_unresolved_conflicts\n",
                0
            ) == 0,
            "Stats header is incorrect."
        );
        requireTest(
            stats.find("\nempty-8-8.map,scenario file.scen,1,true,") !=
                std::string::npos,
            "Stats agent count did not match the -agents value."
        );
        requireTest(
            stats.find(
                "," + solver + "," +
                (localRepair ? "RESOLVE_BY_AGENT" : "-") + ",0,0,0,0,0,0\n"
            ) != std::string::npos,
            solver + " metadata was not serialized from CLI options."
        );
        requireTest(!std::filesystem::exists(directory / (prefix + "_conflicts.csv")),
            "Successful CLI run wrote a conflicts artifact.");
        const auto solution = readFile(directory / (prefix + "_solution.csv"));
        requireTest(solution.find("success_solution_path,agentAnchorsIndex,optimum_path,solution_path\n") != std::string::npos &&
            solution.find(localRepair ? ",true,true,-1," : ",true,true,-,") != std::string::npos,
            "Unused anchors must serialize as -1 for local repair and - for other solvers.");
        std::filesystem::remove_all(directory);
    }
}

int main() {
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path() /
        ("mapf cli test " + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()
        ));
    std::filesystem::create_directories(directory);
    const std::filesystem::path mapPath = directory / "empty-8-8.map";
    const std::filesystem::path scenarioPath = directory / "scenario file.scen";
    std::filesystem::copy_file(
        mapf::experiments::repositoryRoot() / "benchmarks" / "maps" / "empty-8-8.map",
        mapPath
    );
    {
        std::ofstream scenario(scenarioPath);
        scenario << "version 1\n11 empty-8-8.map 8 8 0 0 7 7 14\n";
    }

    // Scenario: every supported solver receives flags in a noncanonical order and paths whose parent contains spaces. Expected: explicit dispatch succeeds and stats metadata matches effective CLI options.
    requireSuccessfulRun(
        mapPath,
        scenarioPath,
        "PriorityPlanningSolver",
        false
    );
    requireSuccessfulRun(
        mapPath,
        scenarioPath,
        "LocalPathRepairParallelSolver",
        true
    );
    requireSuccessfulRun(
        mapPath,
        scenarioPath,
        "LocalPathRepairIterativeSolver",
        false
    );
    requireSuccessfulRun(mapPath, scenarioPath, "FullPathRepairIterativeSolver", false);

    // A shared output folder groups the generated run directory below results/ for every solver.
    {
        const std::string outputFolderName = "cli-output-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()
        );
        const std::filesystem::path outputFolder =
            mapf::experiments::repositoryRoot() / "results" / outputFolderName;
        requireTest(
            invoke({
                "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                "-solver", "FullPathRepairIterativeSolver", "-agents", "1",
                "-outputFolder", outputFolderName
            }) == 0,
            "CLI run with -outputFolder failed."
        );

        std::vector<std::filesystem::path> runDirectories;
        for (const std::filesystem::directory_entry& entry :
            std::filesystem::directory_iterator(outputFolder)) {
            if (entry.is_directory()) {
                runDirectories.push_back(entry.path());
            }
        }
        requireTest(
            runDirectories.size() == 1,
            "-outputFolder did not contain exactly one run directory."
        );
        const std::filesystem::path runDirectory = runDirectories.front();
        const std::string prefix = runDirectory.filename().string();
        requireTest(
            std::filesystem::exists(runDirectory / (prefix + "_stats.csv")) &&
                std::filesystem::exists(runDirectory / (prefix + "_solution.csv")),
            "-outputFolder run artifacts were not written below the grouped directory."
        );
        std::filesystem::remove_all(outputFolder);
    }

    // Disabling result persistence still runs the solver without creating an output directory.
    {
        const std::string outputFolderName = "cli-no-results-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()
        );
        const std::filesystem::path outputFolder =
            mapf::experiments::repositoryRoot() / "results" / outputFolderName;
        const std::set<std::filesystem::path> before = resultDirectories();
        requireTest(
            invoke({
                "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                "-solver", "FullPathRepairIterativeSolver", "-agents", "1",
                "-outputFolder", outputFolderName, "-saveResults", "false"
            }) == 0,
            "CLI run with -saveResults false failed."
        );
        requireTest(
            resultDirectories() == before && !std::filesystem::exists(outputFolder),
            "-saveResults false created result artifacts."
        );
    }

    // Both local adapters must carry actual accepted anchor ordinals through the CLI.
    {
        const auto crossingMap = directory / "crossing.map";
        const auto crossingScenario = directory / "crossing.scen";
        {
            std::ofstream map(crossingMap);
            map << "type octile\nheight 3\nwidth 3\nmap\n...\n...\n...\n";
            std::ofstream scenario(crossingScenario);
            scenario << "version 1\n4 crossing.map 3 3 0 1 2 1 2\n"
                << "4 crossing.map 3 3 1 0 1 2 2\n";
        }
        for (const std::string solver : {"LocalPathRepairIterativeSolver", "LocalPathRepairParallelSolver"}) {
            for (const std::string strategy : {"RESOLVE_BY_AGENT", "RESOLVE_BY_TIME"}) {
                std::vector<std::string> arguments {"mapf_app", "-map", crossingMap.string(),
                    "-scen", crossingScenario.string(), "-solver", solver, "-agents", "2",
                    "-localRepairStrategy", strategy};
                if (solver == "LocalPathRepairParallelSolver") {
                    arguments.insert(arguments.end(), {"-threads", "2"});
                }
                const auto before = resultDirectories();
                requireTest(invoke(std::move(arguments)) == 0, "Crossing CLI run failed.");
                const auto runDirectory = findNewDirectory(before);
                const auto solution = readFile(runDirectory / (runDirectory.filename().string() + "_solution.csv"));
                requireTest(solution.find(
                    "0,4,0-1,2-1,2,3,true,true,0,0-1|1-1|2-1,0-1|0-1|1-1|2-1\n"
                    "1,4,1-0,1-2,2,2,true,true,-1,1-0|1-1|1-2,1-0|1-1|1-2\n") != std::string::npos,
                    "CLI did not preserve accepted and unused anchor ordinals by agent.");
                std::filesystem::remove_all(runDirectory);
            }
        }
    }

    // A failed solve must retain the repeats counted across several attempted anchors.
    {
        const auto repeatMap = directory / "repeat.map";
        const auto repeatScenario = directory / "repeat.scen";
        std::ofstream(repeatMap) <<
            "type octile\nheight 8\nwidth 8\nmap\n"
            "..@@...@\n..@@..@.\n......@.\n.@.@@.@.\n"
            "@.......\n.....@..\n..@...@.\n..@...@.\n";
        std::ofstream(repeatScenario) <<
            "version 1\n"
            "0 repeat.map 8 8 6 0 4 2 4\n"
            "0 repeat.map 8 8 3 2 7 4 6\n"
            "0 repeat.map 8 8 6 4 0 6 8\n"
            "0 repeat.map 8 8 0 6 7 3 10\n"
            "0 repeat.map 8 8 3 4 4 0 7\n"
            "0 repeat.map 8 8 7 1 5 1 8\n"
            "0 repeat.map 8 8 4 5 7 2 6\n";
        for (const std::string solver : {"LocalPathRepairIterativeSolver", "LocalPathRepairParallelSolver"}) {
            const auto before = resultDirectories();
            std::vector<std::string> args{"mapf_app", "-map", repeatMap.string(),
                "-scen", repeatScenario.string(), "-solver", solver, "-agents", "7", "-maxNewConflicts", "1"};
            if (solver == "LocalPathRepairParallelSolver") args.insert(args.end(), {"-threads", "2"});
            requireTest(invoke(std::move(args)) == 1, "Expected a partial solution after repeated conflicts.");
            const auto run = findNewDirectory(before);
            const auto stats = readFile(run / (run.filename().string() + "_stats.csv"));
            requireTest(stats.ends_with("," + solver + ",RESOLVE_BY_AGENT,1,0,6,9,6,3\n"),
                "CLI lost repeated conflicts or changed the last confirmed metrics.");
            std::filesystem::remove_all(run);
        }
    }

    // Scenario: two agents swap an edge in a one-cell corridor. Expected: CLI returns algorithmic-failure code 1 and writes final paths plus the unresolved normalized conflict.
    {
        const std::filesystem::path corridorMap = directory / "corridor.map";
        const std::filesystem::path corridorScenario = directory / "corridor.scen";
        {
            std::ofstream map(corridorMap);
            map << "type octile\nheight 1\nwidth 2\nmap\n..\n";
        }
        {
            std::ofstream scenario(corridorScenario);
            scenario
                << "version 1\n"
                << "3 corridor.map 2 1 0 0 1 0 1\n"
                << "3 corridor.map 2 1 1 0 0 0 1\n";
        }

        for (const std::string solver : {"LocalPathRepairIterativeSolver", "FullPathRepairIterativeSolver"}) {
            const std::set<std::filesystem::path> before = resultDirectories();
            std::vector<std::string> arguments {
                "mapf_app", "-map", corridorMap.string(), "-scen", corridorScenario.string(),
                "-solver", solver, "-agents", "2"
            };
            requireTest(
                invoke(std::move(arguments)) == 1,
                "Algorithmic local-repair failure did not return code 1."
            );
            const std::filesystem::path runDirectory = findNewDirectory(before);
            const std::string prefix = runDirectory.filename().string();
            const std::string conflicts = readFile(
                runDirectory / (prefix + "_conflicts.csv")
            );
            const std::string solution = readFile(
                runDirectory / (prefix + "_solution.csv")
            );
            const std::string stats = readFile(
                runDirectory / (prefix + "_stats.csv")
            );
            requireTest(
                stats.find("\ncorridor.map,corridor.scen,2,false,") !=
                    std::string::npos && stats.ends_with(",0,0,0,1,0,1\n"),
                "Failed CLI run did not serialize the agent count and conflict metrics."
            );
            requireTest(
                conflicts.find("0-0,1-0,1,edge,0|1") != std::string::npos,
                "Failed CLI run did not serialize its final edge conflict."
            );
            const std::string failedAnchor = solver == "LocalPathRepairIterativeSolver" ? "-3" : "-";
            const std::string unusedAnchor = solver == "LocalPathRepairIterativeSolver" ? "-1" : "-";
            requireTest(
                solution.find(",true,false," + failedAnchor + ",") != std::string::npos,
                "A conflicted final path was not marked unsuccessful."
            );
            requireTest(solution.find("0,3,0-0,1-0,1,1,true,false," + failedAnchor + ",0-0|1-0,0-0|1-0\n") != std::string::npos &&
                solution.find("1,3,1-0,0-0,1,1,true,false," + unusedAnchor + ",1-0|0-0,1-0|0-0\n") != std::string::npos,
                "Failed group serialized incorrect paths or anchor sentinels.");
            std::filesystem::remove_all(runDirectory);
        }
    }

    // Full-path empty and unreachable instances preserve CLI diagnostics and exit codes.
    {
        const auto disconnectedMap = directory / "disconnected.map";
        const auto disconnectedScenario = directory / "disconnected.scen";
        {
            std::ofstream map(disconnectedMap);
            map << "type octile\nheight 1\nwidth 4\nmap\n.@..\n";
            std::ofstream scenario(disconnectedScenario);
            scenario << "version 1\n7 disconnected.map 4 1 0 0 2 0 2\n"
                << "7 disconnected.map 4 1 2 0 3 0 1\n";
        }
        for (int count : {0, 2}) {
            const auto before = resultDirectories();
            requireTest(invoke({"mapf_app", "-map", disconnectedMap.string(), "-scen", disconnectedScenario.string(),
                "-solver", "FullPathRepairIterativeSolver", "-agents", std::to_string(count)}) == (count == 0 ? 0 : 1),
                "Empty or missing-initial-path run returned the wrong code.");
            const auto runDirectory = findNewDirectory(before);
            const auto prefix = runDirectory.filename().string();
            const auto conflicts = runDirectory / (prefix + "_conflicts.csv");
            const auto solution = readFile(runDirectory / (prefix + "_solution.csv"));
            if (count == 0) {
                requireTest(!std::filesystem::exists(conflicts) && solution.find('\n') == solution.size() - 1,
                    "Empty run has paths or a conflict file.");
            } else {
                requireTest(readFile(conflicts) == "cell_1,cell_2,timestep,conflict_type,agents\n",
                    "Missing-path failure must write a header-only conflicts file.");
                requireTest(solution.find("0,7,0-0,2-0,-1,-1,false,false,-,,\n") != std::string::npos &&
                    solution.find("1,7,2-0,3-0,1,1,true,true,-,2-0|3-0,2-0|3-0\n") != std::string::npos,
                    "Missing and later reachable paths lost alignment.");
            }
            std::filesystem::remove_all(runDirectory);
        }
    }

    // Scenario: invalid flags and solver-specific combinations are supplied. Expected: parsing returns code 2 and creates no result directory.
    {
        const std::set<std::filesystem::path> before = resultDirectories();
        for (const auto& option : std::vector<std::vector<std::string>>{
            {"-threads", "1"}, {"-continue_if_failed", "false"},
            {"-localRepairStrategy", "RESOLVE_BY_AGENT"}}) {
            std::vector<std::string> arguments {"mapf_app", "-map", mapPath.string(),
                "-scen", scenarioPath.string(), "-solver", "FullPathRepairIterativeSolver", "-agents", "1"};
            arguments.insert(arguments.end(), option.begin(), option.end());
            requireTest(invoke(std::move(arguments)) == 2, "Full-path solver accepted an optional flag.");
        }
        for (const std::string& invalidOutputFolder : {
            std::string(),
            std::string("../outside-results"),
            directory.string()
        }) {
            requireTest(
                invoke({
                    "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                    "-solver", "PriorityPlanningSolver", "-agents", "1",
                    "-outputFolder", invalidOutputFolder
                }) == 2,
                "CLI accepted an output folder outside results/."
            );
        }
        for (const std::string& invalidSaveResults : {"yes", "1", "TRUE"}) {
            requireTest(
                invoke({
                    "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                    "-solver", "PriorityPlanningSolver", "-agents", "1",
                    "-saveResults", invalidSaveResults
                }) == 2,
                "CLI accepted an invalid -saveResults value."
            );
        }
        requireTest(
            invoke({
                "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                "-solver", "UnknownSolver", "-agents", "1"
            }) == 2,
            "Unknown solver did not return code 2."
        );
        requireTest(
            invoke({
                "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                "-solver", "LocalPathRepairParallelSolver", "-agents", "1"
            }) == 2,
            "Missing parallel thread count did not return code 2."
        );
        requireTest(
            invoke({
                "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                "-solver", "PriorityPlanningSolver", "-agents", "1",
                "-continue_if_failed", "false"
            }) == 2,
            "Removed flag did not return code 2."
        );
        requireTest(
            invoke({
                "mapf_app", "-map", mapPath.string(), "-scen", scenarioPath.string(),
                "-solver", "LocalPathRepairIterativeSolver", "-agents", "1",
                "-continue_if_failed", "yes"
            }) == 2,
            "Unknown flag did not return code 2."
        );
        requireTest(
            invoke({
                "mapf_app", "-map", (directory / "missing.map").string(),
                "-scen", scenarioPath.string(), "-solver", "PriorityPlanningSolver",
                "-agents", "1"
            }) == 2,
            "Missing input file did not return code 2."
        );
        requireTest(
            resultDirectories() == before,
            "Invalid CLI input created an artifact directory."
        );
    }

    std::filesystem::remove_all(directory);
    return 0;
}
