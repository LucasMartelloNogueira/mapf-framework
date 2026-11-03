Created: 2026-10-28T19:09:21-03:00

Author: Lucas Martello Nogueira (local user: lucas; repository Git identity)

Last updated: 2026-10-28T19:09:21-03:00

AI model: GPT-5 (Codex)

# Specification: Conflict-Difference-Aware Local Repair

## 1. Source, objective, and scope

Implement the approved [plan](plan.md), following the [repository instructions](../../.github/ai-instructions.md) and [MAPF conventions](../../.github/mapf.md). The original feature request is preserved in the plan's `prompt` section; the specification request is recorded below.

Add `mapf::solver_utils::getConflictsDiffs`. The function shall compare the conflict records created by a candidate complete path or suffix with the active agent's existing affected records and return:

1. the conflicts that appeared;
2. the conflicts that disappeared;
3. the signed balance `appeared - disappeared`.

Change the shared `repairInitialPaths` engine so candidate acceptance uses that balance. A candidate is acceptable when:

```text
conflictsDiffs.balance <= maxNewConflicts
```

Apply the rule to local-anchor candidates and the complete fallback. Both `LocalPathRepairIterativeSolver` and `LocalPathRepairParallelSolver` inherit the behavior through the shared engine.

The two returned sets are diagnostic output in this version. Populate and test them, but do not use them to mutate `SolutionConflicts`, reservations, paths, hashes, or repair scheduling. Preserve `UpdateSolutionConflictsV2` as the only conflict-index update after a candidate is committed.

Keep `canAcceptNewPath` public, behavior-compatible, and allocation-free. Use C++20 and existing project dependencies only.

## 2. Required public types and declarations

### 2.1. Conflict comparator

Add this comparator in namespace `mapf` to `include/mapf/core/conflict_key.hpp`, with its definition in `src/mapf/core/conflict_key.cpp`:

```cpp
struct ConflictRecordLess {
    bool operator()(
        const std::variant<CellConflict, EdgeConflict>& first,
        const std::variant<CellConflict, EdgeConflict>& second
    ) const;
};
```

`operator()` shall delegate to `conflictRecordComesBefore(first, second)`. It shall introduce no alternative ordering. It must therefore be a strict weak ordering with the same equivalence relation already used when sorting `SolutionConflicts::byAgent`.

Do not add comparison operators to `CellConflict` or `EdgeConflict`, and do not introduce a conflict-record type alias.

### 2.2. Result structure

Add this structure in namespace `mapf::solver_utils` to `src/mapf/solvers/solver_utils.hpp`:

```cpp
struct ConflictsDiffs {
    std::set<std::variant<CellConflict, EdgeConflict>, ConflictRecordLess>
        appearedConflicts;
    std::set<std::variant<CellConflict, EdgeConflict>, ConflictRecordLess>
        disappearedConflicts;
    int balance = 0;
};
```

Both sets own copies of conflict records. Their `Cell*` values remain non-owning and are valid only while the source grid is alive. Set iteration order is the order defined by `ConflictRecordLess`.

### 2.3. Query function

Declare and define:

```cpp
ConflictsDiffs getConflictsDiffs(
    const VertexOccupants& vertexOccupants,
    const std::unordered_map<Cell*, GoalReservation>& goalReservations,
    const std::list<Cell*>& newPath,
    int agentId,
    int t,
    const std::vector<std::variant<CellConflict, EdgeConflict>>& agentConflicts
);
```

The declaration belongs in `src/mapf/solvers/solver_utils.hpp`; the definition belongs in `src/mapf/solvers/solver_utils.cpp`. The argument order is the existing `canAcceptNewPath` order without `maxNewConflicts`, followed by `agentConflicts`. Pass the vector by const reference and do not modify any argument.

Add direct standard-library includes for the public types used by the header, including `<set>`, `<unordered_map>`, and `<variant>` where not already direct.

Document that `newPath` may be a complete path at `t == 0` or a suffix whose first cell is occupied at absolute time `t`.

## 3. Conflict-record identity

Two conflict records are the same when neither record precedes the other according to `ConflictRecordLess`. The effective identity is:

| Kind | Identity |
| --- | --- |
| Vertex | conflict kind, cell coordinates, absolute time |
| Edge | conflict kind, canonical endpoint coordinates, absolute arrival time |

Participant identities are not stored in `CellConflict` or `EdgeConflict`. Therefore, a record at the same key is retained even if the opposing participant changes. A vertex event with two or more other occupants remains one record. This matches `getCollision` and the existing `canAcceptNewPath` count.

All edge records created by the new query shall use `makeEdgeTime` and store `EdgeTime::first`/`second` in the returned `EdgeConflict`. Canonicalize old edge records the same way when adding them to the affected-old set. A wait (`from == to`) never creates an edge record.

## 4. Candidate-conflict detection

Refactor the read-only detection logic currently embedded in `canAcceptNewPath` into small private helpers in `solver_utils.cpp`. The helpers may use a callback/visitor, but shall support early termination so `canAcceptNewPath` does not have to allocate a set.

For every explicit candidate cell at offset `i`, define:

```text
time = t + i
```

At that absolute time, report one `CellConflict{cell, time}` when either or both conditions hold:

- `vertexOccupants` contains at least one occupant other than `agentId` at `cell/time`;
- `goalReservations[cell]` belongs to another agent and its arrival time is less than or equal to `time`.

Do not report two records when both conditions hold.

For every movement after the suffix's first cell, report one canonical `EdgeConflict` at the arrival time when another agent occupies `to` at `time - 1` and `from` at `time`. The same other agent must appear in both occupant sets. Ignore `agentId`, waits, and movements with nonpositive arrival time. Multiple reverse-moving agents still produce one edge record.

If `newPath` is nonempty, its last cell is occupied permanently from:

```text
finalArrival = t + newPath.size() - 1
```

For every explicit visit by another agent to that cell at a time strictly greater than `finalArrival`, report one `CellConflict{finalCell, visitTime}`. Multiple occupants at the same later time produce one record.

Do not detect following conflicts or collision-free cycles. The query does not validate path adjacency, free cells, endpoints, or agent goals; those remain `repairInitialPaths` structural responsibilities.

### 4.1. `canAcceptNewPath` compatibility

Rewrite `canAcceptNewPath` on top of the shared traversal without changing its observable contract:

- negative `t` throws `std::invalid_argument`;
- unrepresentable absolute path time throws `std::invalid_argument`;
- a null path cell throws `std::invalid_argument` when the path is scanned;
- negative `maxNewConflicts` returns `false`;
- an empty path reports no new candidate conflicts;
- each emitted event increments the count once;
- return `false` immediately after the count exceeds the limit;
- otherwise return `true`;
- do not allocate dynamically during a normal query and do not mutate inputs.

Retain the existing allocation-failure regression that proves this function remains allocation-free.

## 5. Difference calculation

### 5.1. Candidate set

`getConflictsDiffs` shall run the shared traversal and insert every emitted record into an ordered `candidateConflicts` set. Set uniqueness removes accidental duplicate emissions without changing event semantics.

For an empty `newPath`, `candidateConflicts` is empty. The function still evaluates affected old records as described below.

### 5.2. Affected old set

Filter `agentConflicts` into an ordered `affectedOldConflicts` set using absolute time and the candidate's boundary:

| Old record | Include when | Reason |
| --- | --- | --- |
| `CellConflict` | `record.time >= t` | The candidate explicitly supplies the cell at `t` and every later occupation. |
| `EdgeConflict` | `record.time > t` | The first movement described by a suffix starting at `t` arrives at `t + 1`. The movement arriving at `t` belongs to the unchanged prefix. |

Records before these boundaries shall not appear in either result set and shall not affect the balance. Duplicate equivalent old records collapse to one record. The function may assume conflict cells are valid non-null records originating from `SolutionConflicts`; it need not repair malformed conflict input.

### 5.3. Appeared, disappeared, and retained records

Compute:

```text
appearedConflicts    = candidateConflicts - affectedOldConflicts
disappearedConflicts = affectedOldConflicts - candidateConflicts
retainedConflicts    = candidateConflicts ∩ affectedOldConflicts
```

Only the first two sets are returned. A retained record belongs to neither returned set and contributes zero to the balance.

Use `std::set_difference` with `ConflictRecordLess` or an equivalent linear traversal over the two ordered sets. Do not compare records through pointer addresses, ad-hoc equality, or participant counts.

This rule also applies after the candidate's explicit end. An old future vertex conflict is retained only when the new permanent final-cell occupation creates the same record. Otherwise it disappears. A newly shortened path may therefore resolve old future conflicts or create later goal-occupation conflicts.

### 5.4. Balance

Set:

```text
balance = appearedConflicts.size() - disappearedConflicts.size()
```

The result is signed: it is positive for a net increase, zero for no net change, and negative for a net reduction. Calculate with a sufficiently wide intermediate. If the mathematical result cannot be represented by `int`, throw `std::overflow_error`; never wrap or saturate.

## 6. Input validation and side effects

`getConflictsDiffs` shall:

- throw `std::invalid_argument` when `t < 0`;
- throw `std::invalid_argument` when `t + newPath.size() - 1` is not representable as `int`;
- throw `std::invalid_argument` when a scanned `newPath` cell is null;
- propagate `std::bad_alloc` and other standard allocation exceptions;
- throw `std::overflow_error` for an unrepresentable balance;
- leave `vertexOccupants`, `goalReservations`, `newPath`, and `agentConflicts` unchanged on success and failure.

The query is read-only but allocating. It offers the basic exception guarantee for its local return value: an exception publishes no partial result. It shall not modify `SolutionConflicts` or reservation state.

## 7. `repairInitialPaths` integration

Keep the existing non-negative validation for `maxNewConflicts`. The CLI option and solver constructors remain non-negative integer interfaces; no command-line schema changes are required.

### 7.1. Local-anchor candidate

After the complete assembled candidate passes `structurallyValid`, construct `pathFromAnchor` exactly as today. Replace the `canAcceptNewPath` call with:

```cpp
const solver_utils::ConflictsDiffs conflictsDiffs =
    solver_utils::getConflictsDiffs(
        result.reservations.vertex_agents,
        result.reservations.goal_reservations,
        pathFromAnchor,
        activeAgentId,
        static_cast<int>(anchor),
        result.remainingConflicts.byAgent[activeIndex]
    );

if (conflictsDiffs.balance > maxNewConflicts) {
    continue;
}
```

Use `activeAgentId` for reservation ownership and `activeIndex` to select `byAgent`. Never index `byAgent` with a non-index agent identity.

After the comparison, use only `balance`. Do not merge either set into `remainingConflicts` and do not preserve them beyond the candidate evaluation.

### 7.2. Complete fallback

After the complete fallback passes `structurallyValid`, call the same function with the whole `newPath`, `t == 0`, and the same current `agentConflicts` vector. Require `balance <= maxNewConflicts` before hash/repetition checks and acceptance.

Both call sites shall retain the existing order of structural validation, conflict policy, configuration hash rejection, reservation insertion, conflict-index update, path publication, and transaction commit.

### 7.3. New `maxNewConflicts` meaning

`maxNewConflicts` becomes the maximum accepted net increase, not the maximum total number of conflicts in the candidate:

| Appeared | Disappeared | Balance | Limit `0` |
| ---: | ---: | ---: | --- |
| 0 | 1 | -1 | accept |
| 1 | 1 | 0 | accept |
| 0 | 0 | 0 | accept |
| 1 | 0 | 1 | reject |
| 2 | 1 | 1 | reject |

A positive balance equal to the configured limit is accepted. A negative balance is always less than or equal to every valid non-negative limit.

This acceptance rule does not guarantee that the selected conflict disappears, that the total solution becomes conflict-free immediately, or that each accepted candidate strictly reduces conflicts. Existing configuration hashes continue to reject already visited complete configurations.

### 7.4. Transaction and publication guarantees

The active path is already removed from `result.reservations` while candidates are evaluated. `agentConflicts` must come from the still-committed `result.remainingConflicts`, before `UpdateSolutionConflictsV2` changes it.

If difference calculation throws, allow stack unwinding to roll back the reservation transaction. Do not commit a path, conflict set, hash, anchor outcome, or partial reservation update. Preserve existing behavior for unsuccessful candidates and later anchor/fallback attempts.

After acceptance, continue to insert the complete path and call `UpdateSolutionConflictsV2` exactly once. Its resulting `remainingConflicts` must describe the committed paths, independently of the temporary diagnostic sets.

## 8. Implementation structure and readability

Keep new or extracted functions focused and, where practical, below 45 lines. Use descriptive names such as `candidateConflicts`, `affectedOldConflicts`, `appearedConflicts`, and `disappearedConflicts`.

A recommended private decomposition is:

1. validate query time/path representation;
2. look up occupants without inserting;
3. test another-agent occupancy;
4. test reverse movement;
5. visit explicit and permanent-goal conflicts;
6. select affected old records;
7. calculate the two differences and checked balance.

Do not expose implementation-only visitor templates in the header. Do not move reservation mutation, conflict-index mutation, or candidate acceptance into `getConflictsDiffs`.

## 9. Required tests

Extend `tests/solvers/path_reservation_state_test.cpp`; no new executable or CMake target is required.

### 9.1. Comparator and direct query tests

Cover all of the following:

| Case | Required result |
| --- | --- |
| Same vertex record in old and candidate | Both returned sets empty; balance `0`. |
| Old vertex only | Record in `disappearedConflicts`; balance `-1`. |
| Candidate vertex only | Record in `appearedConflicts`; balance `+1`. |
| One old replaced by one new | Correct record in each set; balance `0`. |
| Several occupants at one cell/time | One appeared vertex record, not one per occupant. |
| Explicit occupant and parked owner at same key | One appeared vertex record. |
| Active agent present in reservations | It does not create a conflict with itself. |
| Retained canonical edge swap | Neither returned set contains the edge; balance `0`. |
| Old edge removed | Canonical edge in disappeared set. |
| New reverse swap | Canonical edge in appeared set. |
| Wait | No edge record. |
| Suffix with old vertex before `t` | Old prefix record ignored. |
| Suffix with old vertex at `t` | Record participates in the difference. |
| Suffix with old edge at `t` | Old prefix movement ignored. |
| Suffix with old edge at `t + 1` | Record participates in the difference. |
| Later visit to candidate final cell | Appeared permanent-goal vertex record. |
| Old future conflict retained by the same new final cell | Neither difference set contains it. |
| Old future conflict no longer occupied | It appears in disappeared set. |
| Empty candidate | No appeared records; all time-affected old records disappear. |

Assert set contents by semantic record identity, not pointer-order assumptions. Include deterministic iteration-order checks for mixed vertex/edge records where useful.

### 9.2. Validation and immutability

Test negative `t`, null candidate cells, unrepresentable absolute time, and checked balance overflow where a practical fixture can be constructed. Verify the exception type. Snapshot and compare all inputs to prove the query is read-only.

Retain and run the existing `canAcceptNewPath` tests, including absolute suffix timing, goal owners, later visits, reverse swaps, waits, empty paths, negative limits, invalid time, active-agent filtering, allocation-free operation, and reservation immutability.

### 9.3. Repair integration

For both `RESOLVE_BY_AGENT` and `RESOLVE_BY_TIME`, provide fixtures that prove:

1. limit `0` accepts a structurally valid local candidate with one appeared and one disappeared conflict;
2. limit `0` rejects net `+1` and advances to another anchor or the fallback without partial publication;
3. limit `1` accepts the same net `+1` candidate;
4. the complete fallback uses balance rather than the old total-candidate count;
5. negative/zero balances and a positive balance equal to the limit are accepted;
6. final `remainingConflicts` equals the committed paths' conflicts;
7. final reservations equal `buildReservationState(grid, agents, result.paths)`;
8. rejected attempts preserve committed paths, hashes, anchor outcomes, and reservations;
9. both iterative and parallel solver adapters continue to use the same shared policy.

Use a fixture that distinguishes the new rule from `canAcceptNewPath`: a candidate containing one conflict must be accepted at limit `0` when it also removes one affected old conflict.

## 10. Documentation requirements

Update:

- `docs/local_path_repair_parallel_solver.md`;
- `docs/incremental_path_reservatons.md`;
- `docs/experiment_cli_and_results.md`.

Every relevant description shall state that `maxNewConflicts` is the maximum allowed signed net increase. Explain that comparison is limited to the candidate's affected suffix, retained records contribute zero, and the appeared/disappeared sets are not consumed by the repair loop yet.

Remove or replace text claiming the option limits the candidate's total conflict count. Preserve option defaults, validation, CSV column names, and solver support tables.

Add or update brief API comments for `ConflictRecordLess`, `ConflictsDiffs`, `getConflictsDiffs`, and any extracted shared traversal whose role is not obvious.

## 11. Files changed by the implementation

| File | Required change |
| --- | --- |
| `include/mapf/core/conflict_key.hpp` | Declare the conflict-record comparator. |
| `src/mapf/core/conflict_key.cpp` | Delegate comparator evaluation to the existing ordering function. |
| `src/mapf/solvers/solver_utils.hpp` | Declare the result struct and query with direct includes and API documentation. |
| `src/mapf/solvers/solver_utils.cpp` | Share candidate detection, preserve `canAcceptNewPath`, and implement difference sets and checked balance. |
| `src/mapf/solvers/local_path_repair_solver_common.cpp` | Apply balance acceptance to local and fallback candidates. |
| `tests/solvers/path_reservation_state_test.cpp` | Add direct, validation, compatibility, and integration coverage. |
| `docs/local_path_repair_parallel_solver.md` | Document balance-based local repair. |
| `docs/incremental_path_reservatons.md` | Update the shared repair lifecycle. |
| `docs/experiment_cli_and_results.md` | Update option/CSV semantics. |

Do not change CMake, CLI flags, CSV schema, solver constructors, `SolutionConflicts` layout, reservation structures, or MAPF conflict definitions for this feature.

## 12. Verification and acceptance criteria

Build and run:

```bash
cmake --build build -j
ctest --test-dir build -R path_reservation_state_test --output-on-failure
ctest --test-dir build --output-on-failure
```

The feature is complete only when all of these conditions hold:

1. `getConflictsDiffs` returns exact appeared/disappeared sets and a checked signed balance.
2. Vertex, reverse-edge, parked-goal, and later-final-cell detection matches `canAcceptNewPath`.
3. `canAcceptNewPath` retains its API, early-exit behavior, validation, and allocation-free query.
4. Prefix conflicts outside the candidate suffix do not affect the difference.
5. Both local and complete fallback acceptance use `balance <= maxNewConflicts`.
6. The returned sets are not used to mutate committed state.
7. Conflict index, paths, reservations, hashes, and anchor outcomes remain transactionally consistent.
8. Both local-repair adapters inherit the same behavior.
9. All focused and full regression tests pass.
10. Documentation consistently describes the new option meaning.

## 13. Out of scope and deferred work

- Do not use the returned sets for incremental conflict-index updates in this feature.
- Do not remove `canAcceptNewPath` or change its public signature.
- Do not add participant IDs to conflict records.
- Do not change conflict selection strategies, SIPP behavior, reservation representation, CLI syntax, result schema, or experiment artifacts.
- Do not attempt to guarantee monotonic conflict reduction or global optimality.
- TODO: Profile set construction after correctness is established; add a balance-only fast path only if measurements justify it.
- TODO: Consider auditing `UpdateSolutionConflictsV2` against the diagnostic sets in a separate feature before sharing mutation responsibilities.

## prompt

```text
plano aprovado, agora crie o arquivo spec.md
```

## adjusments

No adjustments have been requested for this specification.
