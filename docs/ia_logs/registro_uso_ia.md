# Registro de Uso de Inteligência Artificial — PSI3442 (P2)

**Autor:** João Pedro Nossa Silva — Nº USP: `13683070`

Conforme exigência da Seção 5 do enunciado (`enunciado_p2_psi3442_v2.5.md`), este documento registra as ferramentas de IA utilizadas, prompts relevantes, artefatos produzidos e revisões realizadas.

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
  - [x] Preencher nome e número USP em `docs/intermediaria/especificacao_projeto1_p01_p06.md` (`João Pedro Nossa Silva — 13683070`).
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
  - [x] Preencher nome e número USP em `docs/intermediaria/entrega_intermediaria_arquitetura.md` (`João Pedro Nossa Silva — 13683070`).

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

---

## Sessão 5 — 10/12/2026 (Etapa 5: Projeto 2 Completo — Balões R01–R09, Simulador 3D e 7 Cenários)

- **Ferramenta / Assistente:** Antigravity (modelo Gemini)
- **Objetivo:** Implementar integralmente o Projeto 2 (configuração, percepção por câmera HSV, estimador de distância 3D ao envelope das hélices com incerteza e deduplicação, simulador 3D de sala com câmera pinhole sintética, planejador/FSM autônoma, painel de observabilidade ao vivo e os 7 cenários obrigatórios da Seção 7).
- **Prompts relevantes do usuário:**
  1. *"O que falta para o trabalho ficar pronto?"*
  2. *"Faça toda a parte do projeto 2 agora, depois faremos a documentação final"*
- **Artefatos produzidos:**
  - `config/projeto2_baloes/mission_config.json` e `src/adapters/common/balloon_config.py` — configuração completa do Projeto 2 (`R01`), perfis HSV, geometria física do envelope das hélices (`298 × 373 × 101 mm`) e câmera wide oficial do Mini 4 Pro (`DFOV 82,1°` → `HFOV 74,4°`, `VFOV 46,2°`).
  - `config/cenarios_simulacao/projeto2_01..07_*.json` — todos os 7 cenários obrigatórios da Seção 7.
  - `src/mission_core/perception/balloon_detector.py` — segmentação HSV vetorizada (NumPy), decodificação JPEG (Pillow, compatível com o `ICameraStreamManager` do voo real), compensação adaptativa de baixa iluminação e tratamento de recorte vertical/horizontal.
  - `src/mission_core/estimation/distance_estimator.py` — cálculo exato esfera↔OBB das hélices, projeção esférica monocular sem aproximação de pequeno ângulo, propagação analítica de incerteza $\sigma_d$ e rastreio persistente contra contagem duplicada (`R04`/`R05`).
  - `src/simulator/balloon_world.py` e `src/adapters/sim_bridge/balloon_sim_adapter.py` — simulador 3D de sala com iluminação, ruído, oclusão por obstáculos, oscilação de balões, blackout de detecção e auditoria isolada da verdade de referência + medição independente simulada.
  - `src/mission_core/planning/balloon_planner.py`, `src/mission_core/supervision/balloon_supervisor.py`, `src/mission_core/telemetry_ui/{balloon_logger.py, live_dashboard.py}` e `src/projects/projeto2_baloes/run_balloon_mission.py` — reutilizando 100% do `IndoorStateEstimator`, `PositionVelocityController` e `DroneAdapter` do Projeto 1, com modo `--mode sim` e `--mode dji` + painel web/CLI ao vivo (`R08`).
  - `tests/unit/test_projeto2_modules.py` e `tests/simulation/test_projeto2_scenarios.py` — verificação automatizada de todos os módulos e dos 7 cenários obrigatórios.
  - `models/sysml/nivel_n/nivel_n_implementacao.sysml` — status dos módulos P2 atualizado.
- **Iterações do modelo espiral registradas durante os testes simulados:**
  1. *Desempenho de componentes conexos a 5 cm:* busca BFS em grade 2×2 sobre balões ocupando metade do quadro causava lentidão; otimizada para grade adaptativa com refinamento vetorizado + cache de quadro na supervisão.
  2. *Saturação horizontal da câmera a 3 cm (`HFOV 69°` vs. `74,4°` oficial):* com `HFOV = 69°`, uma bexiga de 24 cm a `2,8 cm` atingia as bordas esquerda/direita da imagem e mascarava a aproximação durante a oscilação. Corrigido para o FOV oficial 16:9 do Mini 4 Pro (`74,4° × 46,2°`), separação de recorte vertical vs. horizontal e proteção anticolisão em saturação.
  3. *Giro de yaw em `RECOVERY` próximo ao balão:* ao perder a detecção a `3 cm`, rotacionar no lugar fazia o canto retangular das hélices (`0,239 m`) tocar na bexiga. Corrigido com recuo preventivo suave (`~22 cm`) antes da varredura angular de recuperação.
  4. *Contorno de balões não alvo com deriva indoor do VPS:* adicionados contorno tangencial adaptativo ao vetor de velocidade, repulsão sobre balões já neutralizados e folga extra de `+0,12 m` para absorver deriva do VPS, zerando colisões e intrusões em todos os 7 cenários.
- **Automação pré-apresentação adicionada na mesma sessão:**
  - `src/adapters/dji_bridge/calibration_store.py` — persistência automática de `config/dji_hardware_calibration.json` (IP e `AxisMapping`) e `config/projeto2_baloes/classroom_calibration.json` (HSV da sala).
  - Estimação automática do diâmetro real da bexiga por paralaxe ativa (`BalloonDistanceEstimator._update_parallax_diameter`, ligada por padrão em `--mode dji`), validada em teste com balão fora do nominal (`19 cm` vs. `24 cm`, 0 colisões).
  - `src/projects/projeto2_baloes/quick_preflight.py` — assistente de pré-voo em 1 comando + auto-calibração HSV na iluminação real da sala.
  - Flags rápidas `--target-colors`, `--balloon-diameter`, `--auto-diameter` / `--no-auto-diameter` e `--save-axes`.
  - `docs/guia_apresentacao_voo_real.md` — roteiro passo a passo enxuto para o dia da banca.
- **Documentação final e registro oficial DJI (mesma sessão):**
  - Criação e ativação do app `PSI3442 Bridge` (ID `204866`, `br.usp.psi3442.djibridge`) no DJI Developer Portal, gravando a `APP_KEY` apenas em `dji_android_adapter/local.properties` (ignorado pelo `.gitignore`).
  - `README.md` e `requirements.txt` na raiz do repositório (`R09` — instalação, versões exatas e comandos de reprodução).
  - `docs/final/relatorio_final_psi3442_p2.md` — relatório final completo com iterações do modelo espiral, metodologia de validação independente e incerteza dos `5 cm`, tabelas de resultados dos 11 cenários simulados, matriz de rastreabilidade final, seção técnico-econômica (≤ 2 páginas) e referências.
- **Pendências presenciais da equipe antes do envio do ZIP final no Moodle:**
  - [x] Preencher nome e número USP no relatório final e na entrega intermediária (`João Pedro Nossa Silva — 13683070`).
  - [ ] Compilar o APK no Android Studio, executar bancada (`bench_axis_check.py`) e os voos reais dos Projetos 1 e 2 (`logs/real_flight/`).
  - [ ] Atualizar a Tabela 5.3 do relatório final com os resultados dos voos reais e gravar o vídeo narrado (≤ 2min30s) em `media/videos/`.






