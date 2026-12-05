# Registro de Uso de Inteligência Artificial — PSI3442 (P2)

Conforme exigência da Seção 5 do enunciado (`enunciado_p2_psi3442_v2.5.md`), este documento registra as ferramentas de IA utilizadas, prompts relevantes, artefatos produzidos e revisões realizadas pela equipe.

---

## Sessão 1 — 25/11/2026

- **Ferramenta / Assistente:** Antigravity (modelo Gemini)
- **Objetivo:** Organização do enunciado, definição da arquitetura de controle indoor para o DJI Mini 4 Pro (Questão 1) e elaboração da Etapa 1 (especificação de P01–P06, justificativa das tolerâncias de P05 e arquivo de configuração).
- **Prompts relevantes do usuário:**
  1. *"Vamos trabalhar na questão 1, como você faria para programar o drone para fazer aquele movimento?"*
  2. *"Este é o enunciado, adicione e responda novamente a pergunta"* (com anexo do PDF Versão 2.5)
  3. *"Eu não tenho um celular android para essa primeira questão, como posso contornar isso?"*
  4. *"Ok, vamos por partes, o que posso fazer por aqui para ir adiantando?"*
  5. *"Vamos fazer a etapa 1 agora, pode começar"*
- **Artefatos produzidos:**
  - `docs/referencias/enunciado_p2_psi3442_v2.5.md` — transcrição estruturada do enunciado oficial (Versão 2.5).
  - `config/projeto1_quadrado/mission_config.json` — configuração parametrizada da trajetória do quadrado, tolerâncias de P05, ganhos de controle e *geofence*.
  - `docs/intermediaria/especificacao_projeto1_p01_p06.md` — especificação técnica, justificativas fundamentadas em especificações oficiais do DJI Mini 4 Pro e regras de aceitação para a entrega intermediária.
  - `docs/ia_logs/registro_uso_ia.md` — início do registro contínuo de uso de IA.
- **Verificações e revisões humanas pendentes pela equipe:**
  - [ ] Preencher nomes e números USP dos integrantes em `docs/intermediaria/especificacao_projeto1_p01_p06.md`.
  - [ ] Confirmar junto aos docentes/laboratório o controle remoto disponível (RC-N2 vs. RC 2) e o aparelho Android `arm64-v8a` para os voos reais.
  - [ ] Aferir `floor_to_reference_resting_offset_m` no exemplar físico do Mini 4 Pro antes dos testes.
  - [ ] Validar os limites de *geofence* na sala de aula real e revisar se os valores de P05 estão adequados após a Etapa 2 (simulação).

---

## Sessão 2 — 25/11/2026 (Etapa 2: Núcleo de Missão + Simulador 3D)

- **Ferramenta / Assistente:** Antigravity (modelo Gemini)
- **Objetivo:** Implementar o simulador 3D do DJI Mini 4 Pro, o núcleo de missão reutilizável (`estimation`, `planning`, `control`, `supervision`, `telemetry_ui`), o executável do Projeto 1 e a suíte de testes unitários e de simulação.
- **Prompts relevantes do usuário:**
  1. *"Estão ok, vamos para a etapa 2"*
- **Artefatos produzidos:**
  - `src/adapters/common/{types.py, drone_adapter.py, config_loader.py}` — contratos compartilhados (`DroneAdapter`, `TelemetryFrame`, `VelocityCommand`, `SimGroundTruth`).
  - `src/simulator/mini4pro_physics.py` e `src/adapters/sim_bridge/sim_adapter.py` — simulador 3D com latência de 80 ms, quantização de 1 dm no sensor inferior, ruído/deriva do VPS e injeção de falhas.
  - `src/mission_core/{estimation,planning,control,supervision,telemetry_ui}/` — estimador indoor (sem GNSS), planejador trapezoidal, controlador ENU→BODY, máquina de estados P01–P06 e logger (CSV, JSONL, JSON e gráfico SVG).
  - `src/projects/projeto1_familiarizacao/run_square_mission.py` — executável CLI.
  - `config/cenarios_simulacao/projeto1_{nominal,perturbacao_hover,falha_link,falha_bateria}.json`.
  - `tests/unit/test_mission_core.py` e `tests/simulation/test_projeto1_scenarios.py`.
- **Defeito detectado e corrigido durante a verificação em simulação (modelo espiral):**
  - Na primeira execução simulada, o estimador de altura acumulava o viés do barômetro sem realimentação negativa (`_baro_bias_m += 0.015 * (baro - ultrasonic)`), provocando divergência gradual de altura real e timeout de pouso (`LANDING_TIMEOUT`).
  - **Correção aplicada:** substituído por média móvel exponencial realimentada (`_baro_bias_m += 0.02 * ((baro - _baro_bias_m) - ultrasonic)`), reset do integrador vertical nas transições de estado e inclusão de teste unitário específico de convergência de viés. Após a correção, todos os 10 testes unitários e de simulação passaram (`erro máx. altura = 0,028 m`).

---

## Sessão 3 — 26/11/2026 (Etapa 3: Modelagem SysML 2.0 e Entrega Intermediária)

- **Ferramenta / Assistente:** Antigravity (modelo Gemini)
- **Objetivo:** Elaborar os modelos SysML 2.0 nos níveis 0, 1 e n (compatíveis com SysON) abrangendo Projeto 1 e Projeto 2, vistas legíveis da arquitetura, matriz de rastreabilidade completa e documento consolidado da entrega intermediária (27/11/2026).
- **Prompts relevantes do usuário:**
  1. *"Sim, vamos para a etapa 3"*
- **Artefatos produzidos:**
  - `models/sysml/nivel_0/nivel0_contexto.sysml` — fronteira do sistema, atores externos, fluxos de informação/energia e 15 requisitos (`P01–P06`, `R01–R09`).
  - `models/sysml/nivel_1/nivel1_arquitetura_funcional.sysml` — decomposição em 7 funções, reutilização explícita P1→P2, máquinas de estados P1 e P2, interfaces `Python ↔ Android ↔ RC-N2 ↔ Mini 4 Pro` e alocações.
  - `models/sysml/nivel_n/nivel_n_implementacao.sysml` — contratos de dados SI, 14 funções folha e mapeamento aos módulos reais do repositório.
  - `models/views/vistas_arquitetura_sysml.md` — vistas complementares em Mermaid e guia de importação no SysON.
  - `docs/intermediaria/entrega_intermediaria_arquitetura.md` — documento consolidado da entrega intermediária com matriz de rastreabilidade, riscos (modelo espiral) e plano de implementação/testes.
- **Verificações humanas pendentes pela equipe:**
  - [ ] Importar os arquivos `.sysml` no SysON (`https://mbse-syson.org/`), verificar a resolução de diagramas e exportar as vistas nativas para `models/views/`.
  - [ ] Preencher nomes e números USP dos integrantes em `docs/intermediaria/entrega_intermediaria_arquitetura.md`.

---

## Sessão 4 — 03/12/2026 (Etapa 4: Adaptador DJI Real — RC-N2 + Android MSDK v5 + Ponte Python)

- **Ferramenta / Assistente:** Antigravity (modelo Gemini)
- **Objetivo:** Esclarecer o encaixe do controle sem tela DJI RC-N2 na arquitetura e implementar o adaptador completo da Etapa 4 (ponte Python WebSocket sem dependências externas + aplicativo Android Kotlin `arm64-v8a` com DJI Mobile SDK v5.20.1 + testes de integração com servidor mock).
- **Prompts relevantes do usuário:**
  1. *"o controle android do drone é o Eno RC-2 sem tela, como isso se encaixa no projeto?"*
  2. *"Pode começar a implementação"*
- **Artefatos produzidos:**
  - `src/adapters/dji_bridge/{__init__.py, protocol.py, ws_client.py, dji_adapter.py, mock_android_server.py, bench_axis_check.py}` — cliente WebSocket RFC 6455 em biblioteca padrão Python, contrato JSON a 20 Hz, `DjiBridgeAdapter` implementando `DroneAdapter`, servidor mock Android para testes sem aeronave e script de validação de eixos em bancada (`0,10 m/s`).
  - `src/projects/projeto1_familiarizacao/run_square_mission.py` — integração do modo `--mode dji` com tratamento seguro de `SIGINT` (`FAILSAFE` indoor) e gravação isolada em `logs/real_flight/projeto1/`.
  - `dji_android_adapter/` — projeto Gradle Android Kotlin (`arm64-v8a`, `com.dji:dji-sdk-v5-aircraft:5.20.1`, `Java-WebSocket:1.5.7`) com `DjiBridgeApplication`, `BridgeModels`, `DjiControllerBridge` (`SDKManager`, `KeyManager`, `VirtualStickManager`, `ICameraStreamManager`, watchdog independente `0,35 s` hover / `2,0 s` pouso local), `BridgeWebSocketServer`, `MainActivity` e `README.md` com instruções de compilação e correspondência de APIs.
  - `tests/unit/test_dji_bridge.py` — 4 testes automatizados cobrindo protocolo, saturação de velocidade, timeout de telemetria, watchdog Android e execução ponta a ponta do `SquareMissionSupervisor` via WebSocket real local (`14/14` testes aprovados).
  - `models/sysml/nivel_n/nivel_n_implementacao.sysml` — status atualizado de `Mod_DjiBridgePython` e `Mod_DjiAndroidAdapterKotlin`.
- **Verificações humanas pendentes com hardware físico (Seção 6):**
  - [ ] Registrar `APP_KEY` no DJI Developer Portal para `br.usp.psi3442.djibridge`, preencher `dji_android_adapter/local.properties`, compilar no Android Studio (JDK 17) e instalar no celular Android `arm64-v8a`.
  - [ ] Executar teste de telemetria (`bench_axis_check.py --monitor-only`) e aferição de eixos (`bench_axis_check.py --allow-flight`) com o DJI RC-N2 + Mini 4 Pro antes do voo completo do Projeto 1.
  - [ ] Demonstrar P01–P06 em voo real com logs reais em `logs/real_flight/projeto1/`.



