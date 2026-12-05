# Entrega Intermediária da Arquitetura — PSI3442 (P2)

**Projeto:** Modelagem e Demonstração em Voo Real do Risco Baloeiro com DJI Mini 4 Pro  
**Disciplina:** PSI3442 — Projeto de Sistemas Embarcados  
**Data da entrega intermediária:** 27/11/2026  
**Referência do enunciado:** Versão 2.5 (15/11/2026) — [`docs/referencias/enunciado_p2_psi3442_v2.5.md`](../referencias/enunciado_p2_psi3442_v2.5.md)

> **Identificação da Equipe (preencher antes do envio no Moodle):**
> - Integrante 1: `[Nome completo]` — Nº USP: `[00000000]`
> - Integrante 2: `[Nome completo]` — Nº USP: `[00000000]`
> - Integrante 3: `[Nome completo]` — Nº USP: `[00000000]`

---

## 1. Visão Geral da Arquitetura e Adequação ao DJI Mini 4 Pro

A solução aplica o método sistêmico de engenharia e o **modelo espiral**, estruturando uma arquitetura única em camadas que atende sequencialmente o **Projeto 1** (familiarização em quadrado, P01–P06) e o **Projeto 2** (identificação e "destruição" virtual de balões a $0 < d \le 0{,}05\text{ m}$ por $\ge 60\text{ s}$, R01–R09).

### 1.1. Caminho de Integração com a Plataforma DJI (Seção 6)
A aplicação de missão **não** roda no controlador de voo fechado do Mini 4 Pro. O fluxo de execução em voo real segue exatamente:

`Aplicação de Missão (Python — src/mission_core)` ↔ *(Wi-Fi local JSON/WebSocket 20 Hz + heartbeat ≤ 0,40 s)* ↔ `Adaptador Android (Kotlin — dji_android_adapter / DJI MSDK v5 arm64-v8a)` ↔ *(USB Accessory)* ↔ `Controle Remoto DJI RC-N2 / RC-N3` ↔ *(Enlace DJI O4)* ↔ `Aeronave DJI Mini 4 Pro`

- **Desacoplamento por contrato (`DroneAdapter`):** a interface [`src/adapters/common/drone_adapter.py`](../../src/adapters/common/drone_adapter.py) isola completamente a lógica de missão do backend físico (`dji_bridge` + `dji_android_adapter`) e do simulador 3D (`sim_bridge` + `mini4pro_physics.py`).
- **Adequação ao Mini 4 Pro vs. arquiteturas anteriores (P1 / outros drones — Seção 4):**
  1. **Sem Onboard SDK nem execução embarcada:** diferentemente de plataformas com computador de bordo (ex.: PX4/MAVLink ou Matrice com PSDK), o Mini 4 Pro (< 249 g) exige integração externa via **DJI Mobile SDK v5 (exclusivo Android `arm64-v8a`)** com controle sem tela (**RC-N2/RC-N3**; o DJI RC 2 com tela fechada não suporta apps MSDK v5).
  2. **Ambiente interno sem GNSS:** nenhuma função depende de GPS/GNSS ou Return-to-Home (RTH) automático. A navegação indoor utiliza o sistema de posicionamento visual inferior (VPS), sensor infravermelho 3D (`KeyUltrasonicHeight`, resolução `1 dm`, faixa `0,30–12,0 m`), atitude (`KeyAircraftAttitude`) e velocidade (`KeyAircraftVelocity`).
  3. **Watchdog distribuído de segurança:** devido à latência da ponte `Python ↔ Android`, o adaptador Android implementa um *watchdog* independente que zera o Virtual Stick (hover imediato) se ficar mais de `0,35 s` sem pacote do Python e executa pouso vertical suave local após `2,0 s` sem enlace.

---

## 2. Decomposição Funcional em SysML 2.0 (Níveis 0, 1 e n)

Os modelos editáveis em **SysML 2.0** (compatíveis com importação textual no **SysON**) e suas vistas legíveis estão organizados em:
- **Nível 0 (Contexto, fronteiras, fluxos e requisitos P01–P06, R01–R09):** [`models/sysml/nivel_0/nivel0_contexto.sysml`](../../models/sysml/nivel_0/nivel0_contexto.sysml)
- **Nível 1 (7 funções, máquinas de estados P1/P2, interfaces e alocações):** [`models/sysml/nivel_1/nivel1_arquitetura_funcional.sysml`](../../models/sysml/nivel_1/nivel1_arquitetura_funcional.sysml)
- **Nível n (Proposta de implementação até funções folha e módulos reais):** [`models/sysml/nivel_n/nivel_n_implementacao.sysml`](../../models/sysml/nivel_n/nivel_n_implementacao.sysml)
- **Vistas legíveis e guia de importação no SysON:** [`models/views/vistas_arquitetura_sysml.md`](../../models/views/vistas_arquitetura_sysml.md)

### 2.1. Justificativa da Profundidade Adotada (Nível n)
A decomposição foi levada até **3 níveis** abaixo do contexto (Nível 0 → Nível 1 funcional → Nível 2 módulos/classes Python e Kotlin → Nível 3 funções folha com contratos de dados, unidades SI, referenciais `LOCAL_ENU_TAKEOFF`/`BODY`/`CAMERA`, taxas de atualização `20 Hz` e temporizações). Esse nível encerra exatamente onde cada folha corresponde a uma função diretamente implementável e verificável por teste unitário ou de simulação, evitando decomposição artificial desacoplada do código.

### 2.2. Mapa Explícito de Reutilização entre Projeto 1 e Projeto 2

| Função (Nível 1) | Projeto 1 (Quadrado) | Projeto 2 (Balões) | Grau de Reutilização |
|---|---|---|---|
| `F1_AdquirirImagensETelemetria` | Telemetria 20 Hz + Virtual Stick 20 Hz | Mesma telemetria/Virtual Stick + stream de câmera (`15–30 fps`) | **Reutilizada + extensão de vídeo** |
| `F2_PerceberEClassificarAlvos` | Inativa | Detecção/classificação de balões (cor-alvo vs. não alvo), iluminação e oclusão | **Específica do Projeto 2** |
| `F3_EstimarEstadoEDistancia` | Pose indoor ENU (fusão altura + odometria VPS com ZUPT) | Mesma pose indoor + estimador de distância mínima $d$ superfície→envelope hélices + incerteza | **Reutilizada + estimador de distância** |
| `F4_PlanejarMissaoETrajetoria` | Segmentos trapezoidais A→B→C→D→A (`1,50 m`) | Busca, seleção, aproximação ($d \le 0{,}05\text{ m}$), rastreio relativo e afastamento | **Reutiliza primitivas de trajetória** |
| `F5_ControlarVooEAproximacao` | Malha fechada ENU→BODY + hover + pouso suave em 2 etapas | **Exatamente o mesmo controlador** aplicado à aproximação e manutenção relativa ao balão | **100% reutilizada** |
| `F6_SupervisionarRestricoesEFalhas` | FSM P1, regra 60 s contínuos com reinício, geofence, bateria, link, failsafe indoor | Estende a mesma base de supervisão com estados de busca/recuperação, obstáculos e regra dos `5 cm` | **Reutilizada + estados P2** |
| `F7_RegistrarResultadosEObservabilidade` | CSV 20 Hz, `events.jsonl`, `summary.json`, gráfico SVG | Mesmo logger + campos de alvo, cor, distância estimada e marcação sem contagem duplicada | **100% reutilizada** |

---

## 3. Critérios Quantitativos de Aceitação do Projeto 1 (P01–P05)

O detalhamento completo com justificativas baseadas nas especificações oficiais do Mini 4 Pro encontra-se em [`especificacao_projeto1_p01_p06.md`](especificacao_projeto1_p01_p06.md) e no arquivo [`config/projeto1_quadrado/mission_config.json`](../../config/projeto1_quadrado/mission_config.json). Resumo dos critérios submetidos para aprovação docente (não ampliáveis retrospectivamente):

- **Ponto de referência geométrico (P01):** centro geométrico da face inferior do chassi no plano dos sensores inferiores (`floor_to_reference_resting_offset_m = 0,025 m`, a aferir no drone físico).
- **Tolerância de altura ($\varepsilon_z$):** `±0,15 m` ($z \in [1{,}65;\; 1{,}95]\text{ m}$).
- **Tolerância horizontal em vértice ($\varepsilon_{xy,\text{vert}}$):** `≤ 0,20 m` (usada no reinício dos 60 s).
- **Desvio transversal máximo nas arestas:** `≤ 0,25 m` | **Fechamento externo em A:** `≤ 0,30 m`.
- **Limite de velocidade para voo pairado ($v_{\text{hover,max}}$):** $\|v\|_{3D} \le 0{,}15\text{ m/s}$ e $|v_z| \le 0{,}10\text{ m/s}$.
- **Limite de velocidade vertical no toque ($|v_{z,\text{toque}}|_{\max}$):** `≤ 0,20 m/s` para $z \le 0{,}35\text{ m}$ (descida em duas etapas: `0,28 m/s` até `0,45 m`; `0,12 m/s` até toque).
- **Regra dos 60 s:** qualquer violação reinicia $t_{\text{hover}} \leftarrow 0$ e grava evento `HOVER_TIMER_RESET`.

---

## 4. Matriz de Rastreabilidade Completa (Requisito → Função → Arquitetura → Código → Teste/Evidência)

| Req. | Função (N1 / Nn) | Elemento de Arquitetura | Arquivo / Função de Código | Teste e Evidência |
|---|---|---|---|---|
| **P01** | `F3` / `Leaf_FuseAltitudeComplementary`, `Leaf_ComputeClosedLoopVelocityBody` | `AplicacaoMissaoPython` (`IndoorStateEstimator`, `PositionVelocityController`) | `src/mission_core/estimation/state_estimator.py` (`update`), `config/projeto1_quadrado/mission_config.json` | `test_mission_core.py` + `test_nominal_square_mission_passes_p01_to_p06`; `logs/simulation/projeto1/projeto1_nominal/summary.json` (`err_z_max = 0,028 m`) + voo real |
| **P02** | `F4` / `Leaf_SampleTrapezoidalLeg` | `AplicacaoMissaoPython` (`TrapezoidalLegPlanner`) | `src/mission_core/planning/square_planner.py` (`sample`, `cross_track_error_xy`) | `test_trapezoidal_planner_reaches_exact_endpoint` + simulação (`err_ct_max = 0,085 m`, `trajectory_report.svg`) + voo real |
| **P03** | `F6` / `Leaf_EvaluateContinuousHover60s` | `AplicacaoMissaoPython` (`SquareMissionSupervisor`) | `src/mission_core/supervision/mission_supervisor.py` (`run`, `HOVER_VERTEX`) | `test_nominal_square_mission_passes_p01_to_p06` (`60,05 s` em A, B, C, D; sem 2ª espera em `A_RETURN`) + logs em tempo real no voo físico |
| **P04** | `F5` / `Leaf_ComputeTwoStageSoftLanding` | `AplicacaoMissaoPython` + `AdaptadorAndroidMSDKv5` | `src/mission_core/control/flight_controller.py` (`compute_soft_landing_command`), `mission_supervisor.py` (`LAND`) | `test_controller_enu_to_body_rotation_and_soft_landing` + simulação (`|vz|_toque = 0,148 m/s`, `LANDING_CONFIRMED`) + telemetria voo real |
| **P05** | `F6` / `Leaf_EvaluateContinuousHover60s`, `F7` | `AplicacaoMissaoPython` + `EstacaoOperador` | `mission_supervisor.py` (`_check_hover_tolerances`), `mission_logger.py` | `test_hover_disturbance_resets_60s_timer_and_recovers` (evento `HOVER_TIMER_RESET` em B + recuperação) + `especificacao_projeto1_p01_p06.md` |
| **P06** | `F6`, `F7` / `Leaf_CheckGeofenceBatteryAndLinkFailsafe`, `Leaf_RecordTelemetryEventsAndSummary` | `arquiteturaNivel1` completa + SysML 2.0 | `models/sysml/nivel_{0,1,n}/*.sysml`, `run_square_mission.py`, `mission_logger.py` | `test_link_loss_triggers_safe_indoor_failsafe`, `test_low_battery_triggers_safe_indoor_failsafe` + arquivos `logs/simulation/projeto1/*` (separados de `real_flight`) |
| **R01** | `F4`, `F6` / `Mod_ConfigLoader` | `AplicacaoMissaoPython` | `src/adapters/common/config_loader.py` + `config/projeto2_baloes/` *(planejado)* | Validação de schema de cores-alvo, limites e cenários simulados (testes unitários + execução) |
| **R02** | `F1`, `F2` / `Leaf_AcquireCameraFrameP2`, `Leaf_SegmentAndClassifyBalloons` | `AdaptadorAndroidMSDKv5` + `AplicacaoMissaoPython` | `src/mission_core/perception/balloon_detector.py` *(planejado P2)* | Plano de testes P2: discriminação cor-alvo vs. não alvo, iluminação/oclusão + comparação câmera simulada vs. real |
| **R03** | `F4`, `F6` / `Leaf_PlanBalloonSearchAndApproach` | `AplicacaoMissaoPython` (`MaquinaEstadosProjeto2`) | `src/projects/projeto2_baloes/run_balloon_mission.py` *(planejado P2)* | Cenários de 1 balão e múltiplos balões em simulação e voo real (operador apenas inicia/interrompe) |
| **R04** | `F3`, `F5`, `F6` / `Leaf_EstimateBalloonSurfaceDistance`, `Leaf_EvaluateContinuousHover60s` | `AplicacaoMissaoPython` + `SistemaValidacaoIndependente` | `src/mission_core/estimation/distance_estimator.py` *(planejado P2)* + `mission_supervisor.py` | Evidência de $0 < d \le 0{,}05\text{ m}$ (superfície → envelope hélices) por $\ge 60\text{ s}$ contínuos, reinício em saída e validação independente |
| **R05** | `F3` / `IndoorStateEstimator`, `BalloonDistanceEstimator` | `AplicacaoMissaoPython` (isolado de `SimGroundTruth`) | `state_estimator.py` + `distance_estimator.py` *(planejado P2)* | Auditoria de interface (`DroneAdapter.get_telemetry()` não expõe verdade de referência) + análise de incerteza |
| **R06** | `F6` / `Leaf_CheckGeofenceBatteryAndLinkFailsafe` | `AplicacaoMissaoPython` | `mission_supervisor.py` (geofence + margens obstáculos/não-alvos) | Cenário "alvo próximo de obstáculo" e "múltiplos alvos + cores não alvo"; registro de 0 colisões e eventuais violações |
| **R07** | `F1`, `F6` / `Leaf_SendVirtualStick20Hz`, `Leaf_CheckGeofenceBatteryAndLinkFailsafe` | `AdaptadorAndroidMSDKv5` + `AplicacaoMissaoPython` | `mission_supervisor.py` (`FAILSAFE`) + `dji_android_adapter/` *(Etapa 4)* | Cenários de ausência de alvos, perda de detecção, perda de comunicação e bateria baixa (sem RTH GNSS) |
| **R08** | `F7` / `Leaf_RecordTelemetryEventsAndSummary` | `EstacaoOperador` (`MissionLogger` + painel) | `src/mission_core/telemetry_ui/mission_logger.py` | Exportação verificada de `telemetry.csv`, `events.jsonl`, `summary.json`, `trajectory_report.svg` + painel ao vivo |
| **R09** | Todos (`Mod_Projeto1Runner`, `Mod_BalloonMissionP2`) | `AplicacaoMissaoPython` + `Simulador3DLocal` | `run_square_mission.py`, `config/`, `README.md` *(entrega final)* | `test_reproducibility_with_same_seed` (100% determinístico com seed=42; zero dependências externas no núcleo P1) |

---

## 5. Evidências Preliminares em Simulação (Projeto 1 — Etapa 2)

> **Identificação do ambiente (P06):** resultados abaixo obtidos exclusivamente em **simulação 3D (`environment = simulation`, `time_scale = 50,0x`)**, gravados em `logs/simulation/projeto1/`, **não** substituindo a demonstração obrigatória em voo real.

| Cenário (`seed`) | Estado final | Erro máx. $z$ ($\le 0{,}15\text{ m}$) | Cross-track ($\le 0{,}25\text{ m}$) | Fechamento est. / GT ($\le 0{,}30\text{ m}$) | $\|v_z\|$ toque ($\le 0{,}20\text{ m/s}$) | Verificação P01–P06 |
|---|---|---|---|---|---|---|
| `projeto1_nominal` (`42`) | `DONE` | `0,028 m` | `0,085 m` | `0,049 m` / `0,095 m` | `0,148 m/s` | **PASS** (4× `60,05 s`, 0 reinícios) |
| `projeto1_perturbacao_hover` (`101`) | `DONE` | `0,041 m` | `0,082 m` | `0,051 m` / `0,140 m` | `0,142 m/s` | **PASS** (`1` reinício em B + recuperação) |
| `projeto1_falha_link` (`202`) | `FAILSAFE` | `0,031 m` | `0,004 m` | — | `0,134 m/s` | **FAILSAFE OK** (`TELEMETRY_LINK_TIMEOUT` + pouso local) |
| `projeto1_falha_bateria` (`303`) | `FAILSAFE` | `0,030 m` | `0,000 m` | — | `0,137 m/s` | **FAILSAFE OK** (`LOW_BATTERY_18.0pct` + pouso local) |

**Iteração do modelo espiral já documentada:** a primeira rodada em simulação identificou divergência no estimador de viés barométrico (integração sem realimentação negativa causando `LANDING_TIMEOUT`), corrigida por média móvel exponencial realimentada (`alpha = 0,02`) antes de qualquer teste com a aeronave real.

---

## 6. Hipóteses, Riscos e Mitigações (Modelo Espiral)

| Risco | Impacto | Mitigação Planejada |
|---|---|---|
| **Disponibilidade de celular Android `arm64-v8a` e controle RC-N2** | MSDK v5 é exclusivo Android ARM64 e não suporta emulador USB nem DJI RC 2 | Validar hoje junto aos docentes/equipe o kit (RC-N2 + aparelho Android físico); desenvolver e compilar o APK no PC com modo *mock* de rede antecipadamente. |
| **Deriva horizontal (*drift*) indoor sem GNSS ao longo de ~5 min** | Erro de fechamento em A acima de `0,30 m` ou saída da janela em vértices | Manter yaw fixo ($\psi_0$), usar ZUPT no estimador, garantir iluminação/textura adequada no piso para o VPS do Mini 4 Pro e validar em voo curto antes do ensaio completo. |
| **Inversão de eixos `pitch`/`roll` no `VirtualStickFlightControlParam`** | Movimento perpendicular ao comandado | Teste obrigatório de bancada com ganhos reduzidos (`0,10 m/s`) validando mapeamento `+X/+Y/+Z/+Yaw` antes de liberar o quadrado. |
| **Precisão de `0 < d <= 0,05 m` em Projeto 2 (R04) sem colisão** | Colisão das hélices com a bexiga ou saída constante da faixa de 5 cm | Modelar envelope exato do Mini 4 Pro (`298 × 373 × 101 mm` + margem de hélice), estimar distância por tamanho aparente calibrado + câmera/VPS com filtro de ruído, e usar referência física externa independente (ex.: régua/câmera lateral ortogonal) para validação. |
| **Perda de enlace Wi-Fi `Python ↔ Android` em voo** | Drone continuar se deslocando sem controle | Watchdog local no app Android zera Virtual Stick em `0,35 s` (hover) e pousa localmente em `2,0 s` sem depender do Python nem de GNSS. |

---

## 7. Plano de Implementação e Plano de Testes (27/11 → 04/12/2026)

### 7.1. Cronograma de Implementação
- **26–27/11 (Entrega Intermediária):** importação dos `.sysml` no SysON, exportação das vistas oficiais, aprovação docente das tolerâncias de P05 e validação de hardware (RC-N2 + Android `arm64-v8a`).
- **27–29/11 (Etapa 4 — Adaptador DJI real):** implementar `src/adapters/dji_bridge/` (cliente WebSocket/UDP Python) + `dji_android_adapter/` (app Kotlin MSDK v5 com `VirtualStickManager`, `KeyManager`, `ICameraStreamManager` e watchdog) + teste de bancada com o Mini 4 Pro.
- **29/11–01/12 (Validação em voo real — Projeto 1):** cumprir critério de progressão P01–P06 em voo real (decolagem 1,80 m, quadrado 1,50 m, 4× 60 s em tempo real, pouso suave, logs reais em `logs/real_flight/projeto1/`).
- **30/11–03/12 (Projeto 2 — em paralelo sem voo, depois voo real após P1):** implementar `perception` (detecção de cores-alvo vs. não alvo + oclusão), `distance_estimator` ($0 < d \le 0{,}05\text{ m}$ + incerteza), simulador 3D de balões, validação dos 7 cenários e ensaio em voo real.
- **03–04/12 (Empacotamento final):** relatório final (incluindo seção técnico-econômica de até 2 páginas), vídeo narrado (≤ 2min30s), README reprodutível e demonstração ao vivo em 04/12/2026.

### 7.2. Plano de Testes Obrigatórios (Seção 7)
- **Projeto 1 (Simulação + Voo Real obrigatório):**
  1. Nominal completo (decolagem 1,80 m, 4 arestas de 1,50 m, 4× 60 s contínuos, retorno a A, pouso suave).
  2. Perturbação durante hover (prova de reinício da contagem de 60 s e recuperação).
  3. Falhas em ambiente seguro (perda de comunicação, bateria baixa e abort — validados em simulação e testes sem voo/controlados).
- **Projeto 2 (Simulação + Voo Real obrigatório para cenários seguros):**
  1. Cenário com um único balão-alvo (simulação + voo real).
  2. Cenário com múltiplos alvos e cores não alvo (discriminação e ausência de contagem duplicada).
  3. Ausência de alvos (estado de espera/busca e encerramento seguro).
  4. Iluminação ou oclusão desfavorável.
  5. Alvo próximo de obstáculo (margens de afastamento R06, zero colisões).
  6. Perda de detecção durante aproximação ou permanência (reinício da contagem de 60 s e estado de recuperação).
  7. Perda de comunicação ou tempo de missão excedido (simulação / teste controlado sem risco ao equipamento).
