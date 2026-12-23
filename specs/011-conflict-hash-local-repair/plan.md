Criado em 2026-12-21T15:21:20-03:00

Autor — Lucas Martello Nogueira (usuário local `lucas`, identidade Git do repositório)

Última atualização em 2026-12-21T15:24:36-03:00

Modelo de IA — GPT-6 (Codex)

# Plano 011 — Rejeitar configurações de conflitos repetidas no reparo local

## Objetivo e regra de aceitação

Em [`repairInitialPaths`](../../src/mapf/solvers/local_path_repair_solver_common.cpp), aceitar um caminho estruturalmente válido somente se satisfizer **as três condições** abaixo.

1. `conflictsDiffs.balance <= maxNewConflicts`.
2. O hash da configuração completa de caminhos é inédito em `visitedConfigurations`.
3. O hash do conjunto completo de conflitos, incluindo os participantes, é inédito em `conflictHashSet`.

Aplicar a mesma regra a cada âncora e ao replanejamento completo de último recurso (*fallback*), nas duas estratégias de seleção e nos dois solvers de reparo local. Exportar `sameConflictHashCounter` em `*_stats.csv`.

Manter dois históricos independentes por chamada de `repairInitialPaths`. Cada um começa com o estado inicial e recebe apenas estados confirmados. Um caminho novo que reproduz conflitos antigos deve ser rejeitado mesmo que essa combinação de hashes nunca tenha aparecido. Os hashes inéditos de uma tentativa descartada continuam disponíveis para tentativas futuras.

Hoje `pathHashes[i]` guarda o hash **atual** do caminho do agente `i`. O histórico consultado pelo solver guarda o `configHash` de **todos** os caminhos. Preservar essa distinção e o cálculo incremental descrito em [`hash.md`](../../hash.md).

## O que define a mesma configuração

Conforme a decisão do autor, **os agentes envolvidos fazem parte da identidade do conflito**. Se três agentes colidem e um sai, o conflito entre os dois restantes contribui com um valor diferente. Isso permite o reparo parcial, desde que as demais condições sejam satisfeitas.

Usar os eventos globais de [`SolutionConflicts`](../../include/mapf/core/solution_conflicts.hpp) como referência. Cada entrada ativa contribui uma vez, independentemente da ordem de inserção ou do número de registros em `byAgent`.

| Evento | Identidade para o hash |
| --- | --- |
| Vértice | Tipo, célula, tempo absoluto e conjunto de índices dos participantes, inclusive o ocupante permanente do destino. |
| Troca de aresta | Tipo, extremidades canônicas de `makeEdgeTime`, tempo absoluto de chegada e participantes separados entre `forward` e `reverse` em relação à orientação canônica. |

Proponho preservar o sentido de cada agente na aresta porque [`EdgeEvent`](../../include/mapf/core/solution_conflicts.hpp) distingue as duas travessias. Reordenar as extremidades na entrada e ajustar os grupos para a ordem canônica preserva a identidade. Mudar o sentido efetivo de um agente pode alterá-la. Uma espera não gera troca. Preservar as regras de ocupação e detecção do [projeto MAPF](../../.github/mapf.md) implementadas em [`getCollision`](../../src/mapf/utils.cpp).

## Por que o retorno atual de `getConflictsDiffs` é insuficiente

A [especificação 010](../010-conflict-difference-aware-local-repair/spec.md) define diferenças **locais** por tipo, posição e instante. A [implementação](../../src/mapf/solvers/solver_utils.cpp) compara os registros afetados em `byAgent[activeIndex]` com os conflitos do candidato. Os registros não guardam participantes. Eventos retidos ficam fora das duas diferenças. Além disso, depois da chegada explícita, o dono de um destino participa de `vertexEvents` sem receber um registro em `byAgent` por visita posterior.

Verifiquei os casos abaixo com a biblioteca atual, comparando a consulta local com `getCollision` sobre os caminhos substituídos e com `UpdateSolutionConflictsV2`. Os dois cálculos globais concordaram. Cada linha descreve uma consulta independente para o agente A.

| Mudança | Apareceram / desapareceram na consulta local | Saldo | Evento global na mesma célula e instante |
| --- | --- | --- | --- |
| A sai de uma colisão tripla | 0 / 1 | −1 | `{A,B,C} → {B,C}` |
| A entra em uma colisão existente | 1 / 0 | +1 | `{B,C} → {A,B,C}` |
| A chegava em 1, B visita em 2 e a nova chegada de A é em 3 | 0 / 0 | 0 | `{A,B} → ∅` em 2 |
| A continua estacionado desde 1 e B visita em 2 | 1 / 0 | +1 | `{A,B} → {A,B}` em 2 |

Aplicar XOR diretamente em `appearedConflicts` e `disappearedConflicts` perderia o evento restante no primeiro caso e deixaria um conflito obsoleto no terceiro. **Preservar o saldo local** para `maxNewConflicts` e acrescentar ao retorno as diferenças globais necessárias para o hash.

## 1. Estender a consulta de diferenças

Em [`solver_utils.hpp`](../../src/mapf/solvers/solver_utils.hpp) e [`solver_utils.cpp`](../../src/mapf/solvers/solver_utils.cpp), manter a assinatura de seis argumentos para consultas locais e acrescentar uma sobrecarga para o reparo. As duas devem compartilhar a coleta e o cálculo do saldo. A proposta de interface é a seguinte.

```cpp
struct ConflictEvents {
    std::unordered_map<CellTime, VertexEvent, CellTimeHash> vertexEvents;
    std::unordered_map<EdgeTime, EdgeEvent, EdgeTimeHash> edgeEvents;
};

struct GlobalConflictChanges {
    ConflictEvents removed;
    ConflictEvents added;
};

struct ConflictsDiffs {
    std::set<std::variant<CellConflict, EdgeConflict>, ConflictRecordLess>
        appearedConflicts;
    std::set<std::variant<CellConflict, EdgeConflict>, ConflictRecordLess>
        disappearedConflicts;
    int balance = 0;
    std::optional<GlobalConflictChanges> global;
};

ConflictsDiffs getConflictsDiffs(
    const VertexOccupants& vertexOccupants,
    const std::unordered_map<Cell*, GoalReservation>& goalReservations,
    const std::list<Cell*>& newPath,
    int agentId,
    int t,
    const SolutionConflicts& current,
    std::size_t activeIndex,
    const std::vector<Cell*>& oldPath
);
```

A versão local deixa `global` ausente. A nova versão sempre o preenche, mesmo quando os dois mapas de cada lado estão vazios. Assim, uma consulta sem dados globais nunca será interpretada como uma configuração inalterada. Usar o vetor `oldPath` já existente no laço por referência constante. A sobrecarga recebe um caminho antigo completo e um candidato não vazio com o mesmo destino.

Consultar as reservas com `agentId` e os eventos com `activeIndex`. [`Instance`](../../src/mapf/core/instance.cpp) normaliza `Agent::id` para o índice do caminho. Validar o índice e essa correspondência ao entrar na nova sobrecarga. Preservar as validações de tempo e células e o comportamento da API local para caminhos vazios.

### Como obter o conjunto candidato

A consulta ocorre após `repair.removePath`. As reservas representam os demais agentes, enquanto `current` ainda descreve o estado confirmado, incluindo o agente ativo.

1. Reutilizar `collectAffectedOldConflicts(current.byAgent[activeIndex], t)`, `visitCandidateConflicts` e `populateConflictDifferences`. Para a âncora em `t`, incluir vértices em `time >= t` e arestas em `time > t`. No *fallback*, usar o caminho completo e `t = 0`. Durante a coleta, conservar o sentido de cada troca candidata comparando a célula de partida com `makeEdgeTime(...).first`. O visitante usado por `canAcceptNewPath` deve continuar permitindo parada antecipada sem alocações.
2. Formar as chaves afetadas pela união de `affectedOldConflicts` e `candidateConflicts`, já disponíveis na consulta. Isso cobre as duas diferenças locais e as chaves retidas. Uma troca retida pode ter participantes em sentidos diferentes. Deduplicar as chaves antes de processá-las.
3. Consultar `vertexOccupants.find(oldPath.back())`. Se houver visitas explícitas de outros agentes com `time >= t` e `time > oldPath.size() - 1`, acrescentar suas chaves ao conjunto afetado. São os eventos antigos de ocupação permanente ausentes de `byAgent`. O visitante `visitLaterGoalConflicts` já cobre as visitas posteriores à nova chegada. A lista de visitas antigas pode ser preparada uma vez por agente removido.
4. Para cada chave, ler o evento anterior em `current.vertexEvents` ou `current.edgeEvents`. Reconstruir o evento candidato com as reservas dos demais agentes e a participação indicada pela coleta do candidato, conforme a tabela abaixo. Uma chave ausente em `current` ainda pode ter ocupantes sem conflito nas reservas.
5. Comparar o evento antigo e o novo, incluindo os conjuntos de participantes. Se forem iguais, omitir a chave. Se diferirem, colocar a versão antiga ativa em `global.removed` e a nova ativa em `global.added`. A troca de participantes na mesma chave produz **uma remoção e uma inclusão**. Nunca somar essas substituições ao saldo local.

| Evento | Reconstrução a partir das reservas sem o agente ativo |
| --- | --- |
| Vértice `(v, τ)` | Unir ocupantes explícitos em `(v, τ)` ao dono de `v` se `arrivalTime <= τ`. Adicionar o ativo se a coleta candidata registrou a chave, inclusive após a chegada ao destino. Deduplicar por índice. Manter o evento com pelo menos dois participantes. |
| Aresta canônica `(u, v, τ)` | Calcular `forward` pela interseção dos ocupantes explícitos em `(u, τ−1)` e `(v, τ)`. Inverter as células para `reverse`. Incluir o ativo no sentido registrado pela coleta se ele participa da troca. Manter o evento se `EdgeEvent::active()` for verdadeiro. |

Extrair a leitura de ocupantes e a construção dos grupos de [`UpdateSolutionConflictsV2`](../../src/mapf/utils.cpp) para funções internas compartilhadas com a consulta. Separar o cálculo dos participantes da atualização de `byAgent`. O dono estacionado é participante global, mas só recebe registro de reparo quando sua ocupação é explícita.

Como apenas um caminho muda, qualquer evento alterado envolve o agente ativo antes ou depois da mudança. As chaves acima cobrem ambos os casos. O resultado representa o conjunto completo de modo incremental, sem copiar todo o índice ou executar `getCollision` por tentativa.

```text
Candidato = (Confirmado − global.removed) ∪ global.added
```

Na aplicação aos mapas, remover primeiro as versões antigas e depois inserir as novas. Os eventos fora das diferenças continuam no conjunto, inclusive conflitos entre agentes alheios ao reparo.

## 2. Calcular o `ConflictHash` de 128 bits

Reutilizar `Hash128` (dois `std::uint64_t`), `mix128`, `Hash128Hasher` e os operadores XOR de [`local_path_repair_solver_common.cpp`](../../src/mapf/solvers/local_path_repair_solver_common.cpp). O valor é um número binário de 128 bits em memória. A coluna do CSV contém somente a contagem de repetições.

- Calcular `cellId = y * largura + x` em 64 bits, como em `hashPath`. Evitar endereços de memória e `scenarioId`.
- Formar **uma contribuição por evento completo**. Misturar tipo, tempo, célula ou extremidades canônicas e os índices ordenados dos participantes. Para arestas, processar primeiro `forward` e depois `reverse`, com marcadores de grupo distintos. Incluir o tamanho de cada grupo.
- Usar constantes de domínio distintas das usadas nos caminhos. Misturar cada índice no estado do evento a que pertence. Fazer XOR de IDs soltos permitiria que um mesmo agente em dois conflitos se anulasse.
- Combinar por XOR apenas as contribuições prontas. A ordem de iteração dos mapas é irrelevante. O conjunto vazio produz `Hash128{}`. O histórico compara os 128 bits, mesmo que o índice interno do `unordered_set` seja menor. Como em `configHash`, uma colisão de 128 bits pode causar uma rejeição indevida.

Exemplo de composição de um grupo de participantes, com `groupTag` e `MEMBER_DOMAIN` constantes de domínio de 64 bits.

```cpp
Hash128 mixParticipants(Hash128 event, const std::unordered_set<int>& ids,
                        std::uint64_t groupTag) {
    std::vector<int> ordered(ids.begin(), ids.end());
    std::sort(ordered.begin(), ordered.end());
    event = mix128(event.low, event.high ^ ordered.size(), groupTag);
    for (int id : ordered) {
        event = mix128(event.low, event.high ^ static_cast<std::uint64_t>(id),
                       MEMBER_DOMAIN);
    }
    return event;
}
```

Criar uma função interna `hashEvents` que percorra `vertexEvents` e `edgeEvents` e use a mesma composição para `SolutionConflicts` e `ConflictEvents`. Calcular o hash completo uma vez por execução. Para cada tentativa, partir sempre do último hash confirmado.

```cpp
const int width = instance.getNumCols();
Hash128 conflictHash = hashEvents(result.remainingConflicts, width);
std::unordered_set<Hash128, Hash128Hasher> conflictHashSet{conflictHash};

// Dentro da avaliação do candidato, sem modificar o estado confirmado.
const auto& changes = conflictsDiffs.global.value();
const Hash128 candidateConflictHash = conflictHash
    ^ hashEvents(changes.removed, width)
    ^ hashEvents(changes.added, width);
```

Exemplo com oito bits para facilitar a leitura. Com um evento inalterado `U` e uma colisão que passa de três participantes para dois, a contribuição de `U` permanece no resultado.

```text
U          = 00110110
V(A,B,C)   = 10101100
V(B,C)     = 01010001
Confirmado = 00110110 XOR 10101100              = 10011010
Candidato  = 10011010 XOR 10101100 XOR 01010001 = 01100111
```

## 3. Consultar os históricos e confirmar o reparo

Extrair a avaliação repetida nos dois ramos de `repairInitialPaths` para uma rotina interna. Receber o caminho completo para `hashPath` e o sufixo com tempo absoluto para `getConflictsDiffs`. Retornar os três hashes propostos ou indicar rejeição. Manter as contagens em `result` desde o início para que sobrevivam a todos os retornos, inclusive ao desfazer as reservas.

Proponho contar uma ocorrência de `sameConflictHashCounter` **por candidato estruturalmente válido** cujo hash de conflitos já esteja no histórico, inclusive se o saldo também exceder o limite. A consulta do hash de caminhos continua após o filtro de saldo, como no código atual. Se o saldo permitir a consulta e os dois hashes se repetirem, incrementar os dois contadores uma vez. A inicialização, uma ponte inválida e uma busca sem caminho não contam.

```cpp
const auto conflictsDiffs = solver_utils::getConflictsDiffs(
    result.reservations.vertex_agents, result.reservations.goal_reservations,
    suffix, activeAgentId, t, result.remainingConflicts, activeIndex, oldPath);

const auto& changes = conflictsDiffs.global.value();
const Hash128 candidateConflictHash = conflictHash
    ^ hashEvents(changes.removed, width)
    ^ hashEvents(changes.added, width);
const bool repeatedConflicts = conflictHashSet.contains(candidateConflictHash);
if (repeatedConflicts) ++result.sameConflictHashCounter;
if (conflictsDiffs.balance > maxNewConflicts) return std::nullopt;

const Hash128 newPathHash = hashPath(newPath, width);
const Hash128 candidateConfigHash = configHash
    ^ agentContribution(activeIndex, pathHashes[activeIndex])
    ^ agentContribution(activeIndex, newPathHash);
const bool repeatedPaths = visitedConfigurations.contains(candidateConfigHash);
if (repeatedPaths) ++result.sameConfigCounter;
if (repeatedConflicts || repeatedPaths) return std::nullopt;

return CandidateHashes{newPathHash, candidateConfigHash, candidateConflictHash};
```

| Caminhos já vistos | Conflitos já vistos | Decisão com saldo permitido | Incrementos |
| --- | --- | --- | --- |
| Não | Não | Aceitar | Nenhum |
| Não | Sim | Rejeitar | `sameConflictHashCounter` |
| Sim | Não | Rejeitar | `sameConfigCounter` |
| Sim | Sim | Rejeitar | Ambos |

A terceira linha serve para testar a independência das consultas com históricos sintéticos. Caminhos idênticos normalmente determinam conflitos idênticos.

1. Em caso de rejeição, avançar para a próxima âncora. Cada tentativa consome um ordinal, mesmo quando rejeitada. Esgotadas as âncoras, testar o *fallback* com a mesma rotina. Preservar a retirada temporária do caminho antigo entre tentativas. Não inserir nenhum hash rejeitado nos históricos.
2. Em caso de falha total, chamar `repair.rollback()` antes de retornar, manter os últimos caminhos e conflitos confirmados, registrar `AGENT_REPAIR_FAILED` e publicar as duas contagens.
3. Para um candidato aprovado, executar `repair.insertPath` e `UpdateSolutionConflictsV2` uma única vez. A atualização do índice confirmado continua sob responsabilidade de `UpdateSolutionConflictsV2`. Fazer as duas inserções nos históricos na etapa de confirmação, antes do trecho final que não pode lançar exceções. Se uma alocação falhar, propagar a exceção e descartar o estado local da execução, como hoje.
4. Mover o caminho, confirmar as reservas com `repair.commit()`, atualizar o indicador da âncora ou `AGENT_FULL_REPLAN`, `pathHashes[activeIndex]`, `configHash` e `conflictHash`. Nos testes, conferir que o hash incremental coincide com o hash dos eventos de `result.remainingConflicts` e com o obtido por `getCollision(result.paths)`.

## 4. Gravar a coluna de resultados

Declarar `std::size_t sameConflictHashCounter = 0;` logo após `sameConfigCounter` em `LocalPathRepairResult` e `ExperimentRunResult`. Nos dois ramos de reparo local em `src/main.cpp`, copiar `run.sameConflictHashCounter = result.sameConflictHashCounter;` em sucesso e falha. Em `validSolverMetadata`, exigir zero para `PriorityPlanningSolver` e `FullPathRepairIterativeSolver`.

Em `writeExperimentArtifacts`, inserir o cabeçalho e `std::to_string(run.sameConflictHashCounter)` na mesma posição. O arquivo `*_stats.csv` passa de 19 para 20 colunas. Seu trecho final deve ser exatamente o seguinte.

```csv
maxNewConflicts,sameConfigCounter,sameConflictHashCounter,num_inital_conflicts,num_resolved_conflicts,num_unresolved_conflicts
```

Preservar a grafia existente de `num_inital_conflicts`. Manter os formatos de `*_solution.csv`, `*_conflicts.csv` e do escritor legado `writeExperimentResult`, que recebe apenas `Result` e não participa da saída da CLI. A opção `-saveResults false` continua desabilitando a gravação. O [script de comparação](../../scripts/first_bad_max_new_conflict_value.sh) já localiza as colunas pelo nome.

## 5. Testes e critérios de aceitação

### Caso reproduzível com caminho novo e conflitos repetidos

Usar uma grade livre com três linhas e quatro colunas. Fornecer os caminhos abaixo diretamente a `repairInitialPaths`, com `maxNewConflicts = 0`. Cada par representa `(x,y)` e o primeiro índice corresponde ao tempo zero.

```text
A → (0,1) (1,1) (2,1) (1,1) (2,1) (3,1)
B → (2,0) (2,0) (2,1) (2,2)
```

No código atual, verifiquei que o único conflito inicial ocorre em `(2,1)` no tempo 2. Testei as duas pontes separadamente com SIPP. As âncoras 1 e 0 geram para A o mesmo caminho mais curto, `(0,1) (1,1) (2,1) (3,1)`, com saldo zero. A primeira ponte é aceita pelo filtro atual. Ambas reproduzem a colisão inicial entre A e B.

Com a mudança, rejeitar as duas pontes. Como a primeira rejeição não registra o caminho, a segunda tentativa também encontra um caminho inédito. O *fallback* já produz `(0,1) (1,1) (1,1) (2,1) (3,1)`, com saldo −1 e nenhum conflito. Exigir, nas duas estratégias, sucesso, `AGENT_FULL_REPLAN` para A, `sameConflictHashCounter == 2`, `sameConfigCounter == 0` e reservas equivalentes à reconstrução completa.

### Demais verificações

| Cenário | Resultado esperado |
| --- | --- |
| Quatro consultas da tabela de diagnóstico | Preservar os saldos locais e obter as versões globais indicadas. A redução de três para dois participantes passa pelo filtro se ambos os hashes forem inéditos. |
| Troca com vários agentes, saída do último agente de um sentido, mudança de sentido e esperas | Comparar os grupos canônicos, remover a troca quando um grupo esvaziar e ignorar esperas como arestas. |
| Sufixo, destino e prefixo | Cobrir vértice em `t`, aresta chegando em `t`, primeira aresta em `t+1`, chegada antecipada ou adiada e visitas após o fim explícito. Preservar conflitos alheios ao agente. |
| Equivalência com reconstrução completa | Em casos fixos e aleatórios com semente fixa, aplicar as diferenças a uma cópia dos mapas de teste. Comparar chaves e participantes com `getCollision` após a substituição. Comparar também os hashes. Após confirmação, validar `byAgent` e reservas. |
| Identidade e ordem | Permutar a ordem de inserção e usar grades equivalentes em endereços distintos. Exigir o mesmo hash. Variar tempo, célula, tipo, participante ou grupo de direção nos exemplos e verificar que o hash muda. |
| Históricos independentes | Cobrir a tabela de decisão, o retorno a um estado anterior após outro reparo e um candidato com saldo acima do limite e conflitos repetidos. Neste último caso, incrementar só o novo contador. |
| Rejeição e falha | Tentar outra âncora após rejeição, simular rejeição do *fallback* e conferir restauração, contagens, ordinais e ausência de inserções indevidas. Preservar os testes de falha de alocação e de `canAcceptNewPath`. |
| Solvers e isolamento | Conferir paridade entre iterativo e paralelo nas duas estratégias, estado inicial sem conflitos, caminho inicial ausente e segunda execução com históricos e contadores reiniciados. |
| CLI e CSV | Conferir cabeçalho e linhas de sucesso e falha com 20 campos. Usar contagens distintas, como 7 e 2, para detectar inversão das colunas. Verificar zeros e rejeição de metadados incompatíveis nos demais solvers. |

Executar os testes focados e a suíte completa após a implementação.

```bash
cmake --preset normal
cmake --build --preset normal --parallel
ctest --preset normal -R 'path_reservation_state_test|utils_collision_test|local_path_repair_.*_test|experiment_utils_test|cli_test'
ctest --preset normal
```

## Arquivos previstos para a implementação

Caminhos relativos à raiz do repositório. O único arquivo criado nesta etapa de planejamento é `specs/011-conflict-hash-local-repair/plan.md`.

| Arquivo | Mudança prevista |
| --- | --- |
| `src/mapf/solvers/solver_utils.hpp` e `src/mapf/solvers/solver_utils.cpp` | Definir as diferenças globais, a sobrecarga e a coleta da orientação das trocas. Documentar as precondições. |
| `src/mapf/conflict_events.hpp` (novo) e `src/mapf/utils.cpp` | Declarar em cabeçalho interno e definir no arquivo existente as consultas de participantes compartilhadas com `UpdateSolutionConflictsV2`. |
| `src/mapf/solvers/local_path_repair_solver_common.hpp` e `src/mapf/solvers/local_path_repair_solver_common.cpp` | Disponibilizar os auxiliares de hash necessários aos testes no espaço de nomes interno. Implementar o histórico, a avaliação comum e a confirmação. |
| `include/mapf/solvers/local_path_repair_solver.hpp` | Adicionar e documentar o contador em `LocalPathRepairResult`. |
| `src/main.cpp`, `src/mapf/experiments/experiment_utils.hpp` e `src/mapf/experiments/experiment_utils.cpp` | Transportar, validar e serializar o contador. |
| `tests/solvers/path_reservation_state_test.cpp` e `tests/utils_collision_test.cpp` | Validar diferenças, hashes, participantes, transações e equivalência com a reconstrução. |
| `tests/solvers/local_path_repair_iterative_solver_test.cpp` e `tests/solvers/local_path_repair_parallel_solver_test.cpp` | Verificar os dois adaptadores, as estratégias, o isolamento por execução e os contadores. |
| `tests/experiments/experiment_utils_test.cpp` e `tests/experiments/cli_test.cpp` | Atualizar cabeçalhos, linhas esperadas e validações de metadados. |
| `readme.md`, `docs/local_path_repair_parallel_solver.md`, `docs/incremental_path_reservatons.md` e `docs/update_abordagem.md` | Documentar identidade, diferenças, contagem e confirmação do reparo. |
| `docs/experiment_cli_and_results.md` e `docs/full_path_repair_iterative_solver.md` | Documentar a nova coluna e o valor zero fora do reparo local. |

## Bibliotecas e custo esperado

O [projeto](../../CMakeLists.txt) já usa C++20 e CTest. Reutilizar os alvos de teste e os [presets existentes](../../CMakePresets.json), sem dependências adicionais.

- [`std::unordered_set`](https://eel.is/c++draft/unord.set) armazena chaves únicas e permite usar `contains` sem inserir candidatos. Reutilizar o comparador de igualdade e o dispersor de `Hash128`.
- [Operações de rotação em C++](https://eel.is/c++draft/bit.rotate) já sustentam `mix128` e `Hash128Hasher`. Manter `std::rotl` e a representação portátil em dois inteiros sem sinal.
- [Boost.ContainerHash](https://www.boost.org/doc/libs/latest/libs/container_hash/doc/html/hash.html) oferece combinação de intervalos sem depender da ordem. O projeto já dispõe de composição incremental de 128 bits e a adoção de Boost adicionaria uma dependência para essa operação.

O custo adicional por candidato vem das chaves afetadas, das consultas de ocupação e da ordenação dos participantes de cada evento alterado, com custo `O(p log p)` para um grupo de tamanho `p`. Cada estado confirmado requer uma chave adicional de 16 bytes mais a sobrecarga da tabela. A reconstrução completa fica restrita à inicialização e à verificação nos testes.

- TODO: Medir o custo da ordenação e das cópias de participantes em instâncias densas antes de considerar um cache de contribuições por evento.

## prompt

```text
leia o arquivo .github/ai-instructions.md e vamos fazer um plano para a seguinte funcionalidade. Escreva o arquivo de plano em português:

- objetivo: em src/mapf/solvers/local_path_repair_solver_common.cpp, na função repairInitialPaths, criar um mecanismo para verificar se o mesmo conjunto de conflitos já apareceu anteriormente, com o objetivo de não aceitar um reparo local se o mesmo conjunto de conflitos já tiver aparecido anteriormente, semelhante a verificação de pathHashes. Um reparo local só pode ser aceito se pathHash e o conflictHash (a ser implementado) ambos não tiverem aparecidos anteriormente. Além disso, deve ser implementado um nova coluna no arquivo de resultados chamada "sameConflictHashCounter" que deve ser o contador do número de vezes que uma mesma configuração de conflitos apareceu.

além disso, faça o seguinte:

- use conflictsDiffs para calcular o novo conjunto de conflitos da instância depois do reparo local. Caso essa função não seja suficiente para calcular os novos conflitos da instância, diga o porquê e proponha uma alteração na função getConflictsDiffs para que seja possível calcular os novos conflitos da instância por meio do resultado dessa função
- após pegar o conjunto de conflitos candidato de conflictDiffs, calcule o ConflictHash, que deve ser um número binário, onde cada conflito contribui para esse hash, e verifique se ele já aparece conflictHashSet, se sim, adicione ao contador e descarte ele
```

### Esclarecimento do autor durante a elaboração

> Se três agentes colidem na mesma célula e um sai, os outros dois ainda colidem ali no mesmo instante. O `conflictHash` deve considerar que a configuração mudou?

```text
Sim. Incluir os agentes envolvidos para permitir esse reparo parcial.
```

## adjusments

Nenhum ajuste solicitado após a elaboração inicial.
