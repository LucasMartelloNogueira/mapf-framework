#pragma once

#include "mapf/solvers/local_path_repair_solver.hpp"

#include <unordered_map>
#include <unordered_set>

namespace mapf::conflict_events {
    // Look up explicit visits only, without inserting missing times.
    const std::unordered_set<int>* occupantsAt(
        const VertexOccupants& vertices, Cell* cell, int time);

    // Include the permanent goal owner exactly once, even at explicit arrival.
    VertexEvent vertexEvent(const std::unordered_set<int>* visits,
        const std::unordered_map<Cell*, GoalReservation>& goals, const CellTime& key);

    // Compute both movement groups relative to the canonical edge orientation.
    EdgeEvent edgeEvent(const VertexOccupants& vertices, const EdgeTime& key);
}
