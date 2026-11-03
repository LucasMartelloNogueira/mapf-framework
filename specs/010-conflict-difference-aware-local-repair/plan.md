Created: 2026-10-28T18:59:31-03:00

Author: Lucas Martello Nogueira (local user: lucas; repository Git identity)

Last updated: 2026-10-28T18:59:31-03:00

AI model: GPT-5 (Codex)

# Plan: Conflict-Difference-Aware Local Repair

## Objective and scope

Add `mapf::solver_utils::getConflictsDiffs`, which evaluates a candidate complete path or suffix against the active reservation state and compares its conflict records with that agent's current records. It will return the conflicts that appeared, the conflicts that disappeared, and the signed balance:

```text
balance = appeared conflicts - disappeared conflicts
```

Change `repairInitialPaths` so both local-anchor candidates and the complete fallback are accepted when this balance is less than or equal to `maxNewConflicts`. The returned sets will be populated and tested but will not otherwise drive the repair loop in this version.

Keep `canAcceptNewPath` available and behavior-compatible. The new implementation should share its conflict-detection rules rather than maintain a second divergent copy.

## Repository context and current behavior

Follow the [repository planning instructions](../../.github/ai-instructions.md) and the [project MAPF conventions](../../.github/mapf.md): discrete time, vertex and swap conflicts, no following/cycle conflicts, and permanent occupation after goal arrival.

The inspected implementation provides the required inputs:

| Component | Current behavior and planned reuse |
| --- | --- |
| `solver_utils::canAcceptNewPath` | Scans a candidate from absolute time `t`; detects one vertex event per cell/time, reverse-edge swaps, conflicts with an already parked goal owner, and later explicit visits to the candidate's permanent goal. Reuse these exact detection rules. |
| `repairInitialPaths` | Removes the active agent's old reservations, evaluates every local anchor, and then evaluates a complete fallback. Both call sites currently compare the candidate's total conflict count with `maxNewConflicts`. |
| `result.remainingConflicts.byAgent[activeIndex]` | Contains the active path index's current sorted `CellConflict`/`EdgeConflict` records and remains unchanged while candidates are tried. Pass this vector as `agentConflicts`. |
| `conflictRecordComesBefore` and `makeEdgeTime` | Already define deterministic record ordering and canonical undirected edge keys. Reuse them for set identity and newly detected edge records. |
| `UpdateSolutionConflictsV2` | Remains the authority that mutates the committed conflict index after a candidate is accepted and inserted into reservations. `getConflictsDiffs` is read-only and does not replace it. |

Reservation ownership uses `Agent::id`, whereas `SolutionConflicts::byAgent` is selected by path index. Therefore, calls must pass `activeAgentId` to reservation queries and `result.remainingConflicts.byAgent[activeIndex]` as the old record vector; these values must not be interchanged.

## Conflict-difference semantics

Use record identity `(kind, cell/edge, absolute time)`, matching `conflictRecordComesBefore`. Participant identities are not part of `CellConflict` or `EdgeConflict`, so a conflict at the same key is considered retained even if the other participant changes. This is consistent with the current policy of counting a vertex event once regardless of participant count.

For a candidate suffix beginning at absolute time `t`:

1. Build `candidateConflicts` with the same scan used by `canAcceptNewPath`.
2. Build `affectedOldConflicts` from `agentConflicts`:
   - include vertex records with `time >= t`;
   - include edge records with `time > t`, because a suffix whose first cell is at `t` first changes a movement arriving at `t + 1`;
   - ignore earlier records because the prefix before the anchor is unchanged.
3. Compute `appearedConflicts = candidateConflicts - affectedOldConflicts`.
4. Compute `disappearedConflicts = affectedOldConflicts - candidateConflicts`.
5. A record present in both sets is retained and belongs to neither returned difference set.
6. Compute the signed `balance` from the two result sizes. Use a wider intermediate and reject a value that cannot be represented by the required `int` field.

This definition handles paths that become shorter: an old conflict after the candidate's explicit end remains only when the candidate's final cell permanently occupies that conflict cell at the same time. The existing later-visit scan detects that case. Otherwise the old record disappears. An empty candidate produces no candidate records; although structurally valid repair candidates are never empty, the utility should still return the corresponding disappearance difference consistently.

Preserve the existing validation contract: reject negative `t`, unrepresentable absolute path times, and null path cells. Do not mutate reservations or `agentConflicts`.

## Proposed API

Expose a reusable comparison functor around the existing ordering function, then use an ordered `std::set`. This avoids adding equality and hashing operators to the domain structs and ensures the set and `SolutionConflicts::byAgent` use the same notion of record identity.

```cpp
// include/mapf/core/conflict_key.hpp
struct ConflictRecordLess {
    bool operator()(
        const std::variant<CellConflict, EdgeConflict>& first,
        const std::variant<CellConflict, EdgeConflict>& second
    ) const;
};

// src/mapf/solvers/solver_utils.hpp
struct ConflictsDiffs {
    std::set<std::variant<CellConflict, EdgeConflict>, ConflictRecordLess>
        appearedConflicts;
    std::set<std::variant<CellConflict, EdgeConflict>, ConflictRecordLess>
        disappearedConflicts;
    int balance = 0;
};

ConflictsDiffs getConflictsDiffs(
    const VertexOccupants& vertexOccupants,
    const std::unordered_map<Cell*, GoalReservation>& goalReservations,
    const std::list<Cell*>& newPath,
    int agentId,
    int t,
    const std::vector<std::variant<CellConflict, EdgeConflict>>& agentConflicts
);
```

Passing `agentConflicts` by const reference preserves the requested vector type without copying it. Add a brief API comment describing suffix timing, permanent-goal semantics, set identity, and the signed balance.

## Implementation sequence

### 1. Share candidate-conflict traversal

Extract small private helpers in `solver_utils.cpp` from `canAcceptNewPath`:

- input/time validation;
- lookup of explicit occupants at a cell/time;
- detection of another agent and reverse movement;
- traversal that reports canonical conflict records to a callback and can stop early.

The traversal must emit:

- `CellConflict{cell, time}` once when explicit occupancy and/or a goal reservation causes a vertex event;
- a canonical `EdgeConflict` from `makeEdgeTime(previous, cell, time)` when another agent performs the reverse movement;
- `CellConflict{finalCell, visitTime}` for each later explicit visit conflicting with the candidate's permanent occupation.

Keep `canAcceptNewPath` allocation-free by giving the shared traversal a callback that increments a counter and stops once it exceeds `maxNewConflicts`. Give `getConflictsDiffs` a callback that inserts emitted records into its candidate set. This preserves early exit and current behavior for existing callers while preventing the two APIs from disagreeing about conflict creation.

### 2. Calculate the two set differences

Insert only time-affected records from `agentConflicts` into an ordered old-conflict set. Candidate edge records must be canonical before insertion so they compare equal to records created by `getCollision`.

Use `std::set_difference` twice with `ConflictRecordLess` and insertion iterators:

```cpp
std::set_difference(
    candidateConflicts.begin(), candidateConflicts.end(),
    affectedOldConflicts.begin(), affectedOldConflicts.end(),
    std::inserter(result.appearedConflicts, result.appearedConflicts.end()),
    ConflictRecordLess{}
);

std::set_difference(
    affectedOldConflicts.begin(), affectedOldConflicts.end(),
    candidateConflicts.begin(), candidateConflicts.end(),
    std::inserter(result.disappearedConflicts, result.disappearedConflicts.end()),
    ConflictRecordLess{}
);
```

Then calculate `result.balance`. Keep the public function and the extracted helpers focused and readable; do not fold reservation mutation or candidate acceptance into this utility.

### 3. Integrate the balance into `repairInitialPaths`

Replace both `canAcceptNewPath` acceptance checks with `getConflictsDiffs`:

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

Apply the equivalent call to the complete fallback with `newPath` and `t == 0`. At these call sites, use only `balance`; do not merge the returned sets into `remainingConflicts`. After acceptance, retain the current reservation insertion, `UpdateSolutionConflictsV2`, hash/cycle check, publication, and rollback sequence.

The option remains a non-negative integer. Its meaning changes from “maximum total candidate conflicts” to “maximum net conflict increase.” Consequently, default `0` accepts a candidate that replaces one old event with one new event, or removes more events than it creates, even if some conflicts remain.

### 4. Add focused and integration tests

Extend `path_reservation_state_test.cpp` with direct utility cases covering:

- a retained vertex conflict, producing two empty difference sets and balance `0`;
- one appeared and one disappeared vertex conflict, producing balance `0`;
- only appeared conflicts (positive balance) and only disappeared conflicts (negative balance);
- retained, appeared, and disappeared canonical edge swaps, including a wait that must not create an edge conflict;
- absolute suffix time and exclusion of old prefix conflicts before the anchor;
- goal-reservation conflicts and later visits to the candidate's permanently occupied final cell;
- multiple occupants at one cell/time counted as one record;
- the active agent's own reservation ignored;
- empty paths plus negative time, null-cell, time-overflow, and balance-overflow validation where practical;
- proof that reservations and `agentConflicts` remain unchanged.

Add repair-loop fixtures for both `RESOLVE_BY_AGENT` and `RESOLVE_BY_TIME` that distinguish the new rule from the old one:

- with `maxNewConflicts == 0`, accept a valid local candidate that introduces one conflict while removing one old conflict;
- reject a candidate whose net balance is `+1` when the limit is `0`, then try the next anchor or fallback;
- accept the same net-`+1` candidate when the limit is `1`;
- exercise the complete-fallback call so both replaced acceptance sites are covered;
- verify final paths, `remainingConflicts`, reservations rebuilt from those paths, anchor outcome, and unchanged rollback state after rejection.

Run at minimum:

```bash
cmake --build build -j
ctest --test-dir build -R path_reservation_state_test --output-on-failure
ctest --test-dir build --output-on-failure
```

No new CMake target is needed because the focused test executable already links the relevant source and headers.

### 5. Update user-facing documentation

Change every description of `maxNewConflicts` that currently says “total new conflicts” or “candidate-conflict limit.” Document the signed net-difference policy, the affected suffix boundary, and the fact that the detailed appeared/disappeared sets are not yet consumed by the repair loop.

## Files to change during implementation

| File | Planned change |
| --- | --- |
| `include/mapf/core/conflict_key.hpp` | Declare `ConflictRecordLess`, reusing the established conflict-record ordering as a standard-library comparator. |
| `src/mapf/core/conflict_key.cpp` | Implement the comparator by delegating to `conflictRecordComesBefore`. |
| `src/mapf/solvers/solver_utils.hpp` | Include the required standard types; declare `ConflictsDiffs` and `getConflictsDiffs`; document their contract. |
| `src/mapf/solvers/solver_utils.cpp` | Extract shared read-only conflict traversal, preserve `canAcceptNewPath`, and implement affected-old filtering, set differences, and balance calculation. |
| `src/mapf/solvers/local_path_repair_solver_common.cpp` | Use `getConflictsDiffs(...).balance` for local-anchor and complete-fallback acceptance. |
| `tests/solvers/path_reservation_state_test.cpp` | Add direct difference tests, net-limit integration cases, validation, and regression coverage. |
| `docs/local_path_repair_parallel_solver.md` | Replace total-candidate-count language with net conflict balance and explain the new acceptance rule. |
| `docs/incremental_path_reservatons.md` | Update the shared `repairInitialPaths` lifecycle description. |
| `docs/experiment_cli_and_results.md` | Define the exported `maxNewConflicts` value as the maximum accepted net increase. |

## Libraries and documentation researched

No new dependency is needed. Continue using C++20, the standard library, CMake, and CTest already configured by the repository.

| Facility | Use and justification |
| --- | --- |
| `std::variant` | Preserve the existing unified `CellConflict`/`EdgeConflict` record representation. [C++ working draft: variants](https://eel.is/c++draft/variant). |
| `std::set` with `ConflictRecordLess` | Store unique records using the project's semantic order. The standard defines associative-container key equivalence through the comparator, so domain `operator==` additions are unnecessary. [C++ working draft: associative containers](https://eel.is/c++draft/associative.reqmts). |
| `std::set_difference` | Compute appeared and disappeared records directly from two sorted unique ranges. [C++ working draft: set operations](https://eel.is/c++draft/alg.set.operations). |
| Existing reservation and conflict-index APIs | Avoid rebuilding paths/reservations and keep committed conflict mutation in `UpdateSolutionConflictsV2`. |

Boost or another container library would add dependency and integration cost without improving this small ordered-set operation.

## Deferred improvements

- TODO: If profiling shows the temporary sets are costly while only `balance` is consumed, add a separate lightweight balance-only path without changing this required diagnostic API.
- TODO: Consider using the appeared/disappeared sets to update or audit `remainingConflicts` only after their behavior is validated against `UpdateSolutionConflictsV2`; do not introduce a second mutation path in this feature.

## prompt

```text
leia o arquivo .github/ai-instructions.md e faça um plano para a seguinte funcionalidade:

* crie uma função em src/mapf/solvers/solver_utils.cpp chamada getConflictsDiffs, baseada na função canAcceptNewPath. Ela terá todos os mesmos argumentos (exceto maxNewConflicts e adicione um novo parametro chamado agentConflicts que é do tipo std::vector<std::variant<CellConflict, EdgeConflict>>) e deve retornar um struct com 3 campos: um conjunto de conflitos que apareceram dado novo caminho do agente, um conjunto que conflitos que desapareceram dado o novo caminho de agentes um inteiro que traz o saldo de conflitos que apareceram - conflitos que desapareceram. Utilize a implementação de canAcceptNewPath como referência para ver como surgem novos conflitos. Para a parte que os conflitos desaparecem, verifique agentConflicts e a célula atual do caminho para ver se o conflito permaceneceu ou se desapareceu.
* na função repairInitialPaths, utilize o saldo retornado de getConflictsDiffs e veja se aceita o reparo local quando o saldo for menor ou igual a maxNewConflicts
* os conjuntos retornados getConflictsDiffs por enquanto não serão utilizados
```

## adjusments

No adjustments have been requested for this plan.
