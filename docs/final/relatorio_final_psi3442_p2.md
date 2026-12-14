# Relatório Final — PSI3442 (P2)

**Projeto:** Modelagem e Demonstração em Voo Real do Risco Baloeiro com DJI Mini 4 Pro  
**Disciplina:** PSI3442 — Projeto de Sistemas Embarcados (EPUSP)  
**Docente:** Prof. Dr. Marcelo Knörich Zuffo (`mkzuffo@usp.br`)  
**Referência:** Enunciado Versão 2.5 ([`docs/referencias/enunciado_p2_psi3442_v2.5.md`](../referencias/enunciado_p2_psi3442_v2.5.md))

**Autor:** João Pedro Nossa Silva — Nº USP: `13683070`  
**Repositório Git:** <https://github.com/joaopedronossa/PSI3442-Design-de-sistemas-embarcados>

---

## 1. Visão Geral, Método Sistêmico e Modelo Espiral

A solução aplica o **método sistêmico de engenharia** e o **modelo espiral** para desenvolver uma arquitetura modular única que executa sequencialmente o **Projeto 1** (familiarização autônoma em quadrado `1,50 m` a `1,80 m` com `4 × 60 s` contínuos, `P01–P06`) e o **Projeto 2** (detecção, classificação e "destruição" virtual de balões a `0 < d ≤ 0,05 m` por `≥ 60 s` contínuos, `R01–R09`) no **DJI Mini 4 Pro** em ambiente interno sem GNSS.

### Iterações Documentadas do Modelo Espiral
Durante o ciclo de modelagem, implementação e verificação simulada (antes de expor a aeronave física a riscos), cinco defeitos relevantes foram identificados e corrigidos:
1. **Estimação de altura (Projeto 1):** o estimador inicial acumulava viés barométrico sem realimentação negativa, causando `LANDING_TIMEOUT`; corrigido por média móvel exponencial realimentada (`alpha = 0,02`) com reset do integrador vertical nas transições de estado (`err_z_max = 0,028 m`).
2. **Desempenho da visão computacional a `5 cm` (Projeto 2):** o agrupamento BFS em grade `2×2` sobre balões ocupando metade do quadro tornava a simulação lenta; substituído por grade adaptativa com refinamento vetorizado em resolução total e cache por quadro na supervisão.
3. **Saturação horizontal de FOV a `3 cm` (Projeto 2):** com `HFOV = 69°`, uma bexiga de `24 cm` a `2,8 cm` das hélices atingia as bordas esquerda/direita da imagem e mascarava a aproximação durante oscilações; corrigido para o FOV wide oficial 16:9 do Mini 4 Pro (`DFOV 82,1° → HFOV 74,4° × VFOV 46,2°`), distinguindo recorte vertical (normal em 16:9) de saturação horizontal crítica com recuo anticolisão imediato.
4. **Colisão por rotação das hélices em `RECOVERY` (Projeto 2):** ao perder a detecção a `3 cm`, girar o yaw no lugar fazia o canto retangular do envelope (`0,239 m`) tocar na bexiga; corrigido com recuo preventivo suave (`~22 cm`) antes da varredura angular.
5. **Contorno de balões não alvo com deriva indoor do VPS (Projeto 2):** adicionado contorno tangencial alinhado ao vetor de velocidade, repulsão sobre balões já neutralizados e folga adicional de `+0,12 m` para absorver deriva do VPS, zerando colisões e intrusões em todos os 7 cenários — complementado por **estimação automática de diâmetro por paralaxe ativa** para balões de tamanho não nominal.

---

## 2. Arquitetura, Modelagem SysML 2.0 e Reutilização (P1 → P2)

A arquitetura foi modelada em **SysML 2.0** (compatível com importação textual no **SysON**) em 3 níveis abaixo do contexto:
- **Nível 0 (Contexto, fronteiras, fluxos e 15 requisitos `P01–P06`, `R01–R09`):** [`models/sysml/nivel_0/nivel0_contexto.sysml`](../../models/sysml/nivel_0/nivel0_contexto.sysml) | [`diagrama_nivel_0_contexto.svg`](../../models/views/diagrama_nivel_0_contexto.svg)
- **Nível 1 (7 funções, FSMs P1/P2, interfaces `Python ↔ Android ↔ RC-N2 ↔ Mini 4 Pro` e alocações):** [`models/sysml/nivel_1/nivel1_arquitetura_funcional.sysml`](../../models/sysml/nivel_1/nivel1_arquitetura_funcional.sysml) | [`diagrama_nivel_1_arquitetura.svg`](../../models/views/diagrama_nivel_1_arquitetura.svg)
- **Nível n (Contratos SI, 14 funções folha e mapeamento 1-para-1 aos arquivos reais):** [`models/sysml/nivel_n/nivel_n_implementacao.sysml`](../../models/sysml/nivel_n/nivel_n_implementacao.sysml) | [`diagrama_nivel_2_implementacao.svg`](../../models/views/diagrama_nivel_2_implementacao.svg)

**Reutilização efetiva verificada no código:** `IndoorStateEstimator`, `PositionVelocityController`, `DroneAdapter`, `DjiBridgeAdapter`, `dji_android_adapter` e toda a lógica de segurança indoor (`use_gnss_rth = false`, watchdog de link, pouso suave em duas etapas e `geofence`) são **compartilhados diretamente** entre `SquareMissionSupervisor` (Projeto 1) e `BalloonMissionSupervisor` (Projeto 2).

### 2.1. Diagrama SysML 2.0 — Nível 0 (Contexto, Fronteira e Fluxos)

![Figura 1 — Diagrama SysML 2.0 (Nível 0): Contexto, Fronteira, Fluxos e Requisitos](../../models/views/diagrama_nivel_0_contexto.svg)

**Legenda de cores (Nível 0):**
- 🔷 **Azul-marinho (SOI):** Sistema de Interesse (`SistemaAutonomoRiscoBaloeiro`), fronteira física/lógica e função global `ExecutarMissoesAutonomasIndoor`.
- 🟦 **Azul:** Ator `OperadorHumano` e fluxos bidirecionais de comando (`START/ABORT`), configuração e logs.
- 🟧 **Laranja:** `FonteEnergiaBateria` e fluxo de energia elétrica (`Li-Po`, limites de decolagem ≥ 35% e failsafe ≤ 20%).
- 🟩 **Verde:** `AmbienteFisicoSalaDeAula` (cena visual, piso/VPS, obstáculos e empuxo 3D sem GNSS).
- 🟨 **Âmbar tracejado:** `AmbienteSimulacao3D` — ambiente opcional de pré-voo plugado via `DroneAdapter` (separado do voo real).
- 🟥 **Vermelho tracejado:** `ValidacaoIndependente` — medição externa estritamente isolada do controle (Regra `R05`).
- ⬜ **Cinza** / 🟪 **Roxo:** Requisitos do Projeto 1 (`P01–P06`) e do Projeto 2 (`R01–R09`).

### 2.2. Diagrama SysML 2.0 — Nível 1 (Arquitetura Funcional, Alocação e Reutilização)

![Figura 2 — Diagrama SysML 2.0 (Nível 1): Decomposição Funcional, Alocação e Reutilização P1 ↔ P2](../../models/views/diagrama_nivel_1_arquitetura.svg)

**Legenda de cores (Nível 1):**
- 🟩 **Verde (100% Reutilizada P1 + P2):** `F5` (Controle de voo e pouso suave), `F7` (Observabilidade e logs) e módulo `Virtual Stick + Watchdog` no Android.
- 🟦 **Azul (Reutilizada + Estendida P1 → P2):** `F1` (Aquisição MSDK v5), `F3` (Estimação indoor + distância 5 cm), `F4` (Planejamento) e `F6` (Supervisão, cronômetro `60 s` e failsafe), além da `MaquinaEstadosProjeto1`.
- 🟪 **Roxo (Específica do Projeto 2):** `F2` (Percepção e classificação de balões por câmera) e `MaquinaEstadosProjeto2`.
- ⬜ **Cinza (Hardware DJI):** Cadeia fechada `ControleRemotoRCN2 ↔ AeronaveDJIMini4Pro` (sem código embarcado no controlador de voo).
- 🟨 **Âmbar tracejado:** `Simulador3DLocal` plugável pela mesma interface `DroneAdapter`.

### 2.3. Diagrama SysML 2.0 — Nível n / 2 (Implementação, Contratos SI e Arquivos)

![Figura 3 — Diagrama SysML 2.0 (Nível 2 / Implementação): Módulos, Contratos SI, Taxas e Arquivos](../../models/views/diagrama_nivel_2_implementacao.svg)

**Legenda de cores (Nível n / Implementação):**
- 🟩 **Verde:** Núcleo base reutilizável do Projeto 1 (`src/mission_core/`), executáveis de configuração e Backend A de Simulação 3D (`SimAdapter` + `Mini4ProSimulator`).
- 🟪 **Roxo:** Módulos específicos do Projeto 2 (`Mod_BalloonPerceptionP2`, `distance_estimator.py` e `run_balloon_mission.py`).
- ❇️ **Verde-esmeralda (Camada 3):** Contrato único de abstração `DroneAdapter` — isola lógica de missão de hardware/simulador e impede vazamento de ground truth (`R05`).
- 🟦 **Azul (Backend B — Voo Real):** Pilha DJI real (`DjiBridgeAdapter` em Python + App `Android MSDK v5` em Kotlin via WebSocket a `20 Hz` com watchdog local).
- ⬜ **Cinza:** Hardware físico `RC-N2 (USB AOA) ↔ Enlace O4 ↔ DJI Mini 4 Pro`.

---

## 3. Integração com a Plataforma DJI (`Mini 4 Pro + RC-N2 + MSDK v5`)

A aplicação de missão **não** roda no controlador de voo fechado do Mini 4 Pro. O caminho físico em voo real é:

`Aplicação Python (src/mission_core + src/adapters/dji_bridge)` ↔ *(Wi-Fi local Hotspot — WebSocket RFC 6455 JSON a 20 Hz + heartbeat ≤ 0,40 s)* ↔ `App Android arm64-v8a (dji_android_adapter — Kotlin + DJI MSDK v5.20.1)` ↔ *(Cabo USB-C / USB Accessory)* ↔ `Controle DJI RC-N2 (sem tela)` ↔ *(Enlace DJI O4)* ↔ `DJI Mini 4 Pro`

- **Compatibilidade de hardware:** o **DJI RC 2** com tela embutida roda Android fechado e **não** suporta apps MSDK v5; por isso a arquitetura utiliza o controle sem tela **DJI RC-N2** (ou **RC-N3**, suportado desde MSDK `v5.17.0`) acoplado a um celular Android físico `arm64-v8a`.
- **Registro oficial criado no DJI Developer Portal:** App `PSI3442 Bridge` (App ID `204866`, Mobile SDK Android, `applicationId = br.usp.psi3442.djibridge`, status **Activated**), com `dji.appKey` isolada em `dji_android_adapter/local.properties` (ignorado no `.gitignore`).
- **APIs oficiais implementadas (`dji_android_adapter/app/src/main/java/br/usp/psi3442/djibridge/DjiControllerBridge.kt`):**
  - `SDKManager.getInstance().init(...)` e `registerApp()` (com `com.cySdkyc.clx.Helper.install(this)` em `DjiBridgeApplication.kt`);
  - `KeyManager.getInstance().listen(...)`: `RemoteControllerKey.KeyConnection`, `FlightControllerKey.{KeyConnection, KeyIsFlying, KeyAreMotorsOn, KeyUltrasonicHeight (dm→m), KeyAltitude, KeyAircraftVelocity (NED→BODY FLU), KeyAircraftAttitude (yaw CW→CCW), KeyFlightMode}` e `BatteryKey.KeyChargeRemainingInPercent`;
  - `KeyManager.getInstance().performAction(...)`: `FlightControllerKey.KeyStartTakeoff` e `KeyStartAutoLanding`;
  - `VirtualStickManager.getInstance()`: `enableVirtualStick()`, `setVirtualStickAdvancedModeEnabled(true)` e `sendVirtualStickAdvancedParam(VirtualStickFlightControlParam)` a `20 Hz` em `FlightCoordinateSystem.BODY` + `RollPitchControlMode.VELOCITY` + `VerticalControlMode.VELOCITY` + `YawControlMode.ANGULAR_VELOCITY`;
  - `MediaDataCenter.getInstance().cameraStreamManager.addFrameListener(ComponentIndexType.LEFT_OR_MAIN, FrameFormat.NV21, ...)` para envio JPEG ao Projeto 2.
- **Latência e proteção contra perda de comunicação:**
  - Enlace local via Hotspot Wi-Fi do celular (`TCP_NODELAY`), protocolo WebSocket RFC 6455 sem dependências externas no Python ([`ws_client.py`](../../src/adapters/dji_bridge/ws_client.py)).
  - **Watchdog independente no Android:** se ficar **`> 0,35 s`** sem pacote do Python em voo, entra em `WATCHDOG_HOVER` (zera Virtual Stick); se persistir **`> 2,00 s`**, entra em `WATCHDOG_LANDING` e aciona pouso vertical local (`KeyStartAutoLanding`, nunca RTH GNSS).
  - **Override físico:** o piloto no **RC-N2** mantém prioridade manual instantânea a qualquer momento.
- **Status transparente de validação (Seção 6):** a ponte WebSocket completa (`DjiBridgeAdapter`, saturação defensiva, timeout de telemetria, watchdog local e execução do supervisor sobre WebSocket real em `localhost`) está validada por 4 testes automatizados com `MockAndroidBridgeServer` ([`test_dji_bridge.py`](../../tests/unit/test_dji_bridge.py)). A compilação do APK no Android Studio, o ensaio de bancada (`bench_axis_check.py`) e os voos reais no Mini 4 Pro físico compõem a etapa presencial de laboratório, com pastas dedicadas em `logs/real_flight/projeto1/` e `logs/real_flight/projeto2/`.

---

## 4. Metodologia de Medição dos `5 cm` e Análise de Incerteza (`R04` e `R05`)

### 4.1. Geometria do Envelope Externo das Hélices (`R04`)
Adota-se o envelope externo físico do DJI Mini 4 Pro desdobrado com hélices (`298 × 373 × 101 mm`) como caixa orientada (OBB) no referencial `BODY`: `[-0,149; +0,149] × [-0,1865; +0,1865] × [-0,025; +0,076] m`. Para um balão esférico de centro $\mathbf{p}_{body}$ e raio $R_b$, o ponto mais próximo $\mathbf{q}$ na caixa define a menor distância superfície→hélices:

$$d = \|\mathbf{p}_{body} - \mathbf{q}\|_2 - R_b$$

Valores $d \le 0$ configuram **colisão** (reiniciam a contagem e nunca equivalem à neutralização). O controlador opera em servo-controle visual direto em `BODY` com setpoint $d_{\text{sp}} = 0{,}034\text{ m}$ (margem de segurança contra colisão e contra saída dos `0,05 m`), sem acumular deriva do VPS durante os `60 s`.

### 4.2. Estimador Monocular e Propagação Analítica de Incerteza (`R05`)
O algoritmo utiliza **exclusivamente** imagens da câmera (`BalloonDetector`) e telemetria da aeronave (`IndoorStateEstimator`), sem acesso a medições de referência. Pela projeção esférica exata (sem aproximação de pequeno ângulo, essencial a `3–5 cm` da lente):

$$D_{\text{cam}} = R_b \sqrt{1 + \left(\frac{2 f_x}{d_{px}}\right)^2}, \qquad \sigma_d = \sqrt{\left[D_{\text{cam}}\sqrt{\left(\frac{\sigma_D}{D_{\text{nom}}}\right)^2 + \left(\frac{\sigma_{px}}{d_{px}}\right)^2}\right]^2 + \sigma_{\text{pose}}^2}$$

Para $D_{\text{nom}} = 0{,}24\text{ m}$, $\sigma_D = 0{,}010\text{ m}$, $\sigma_{px} = 1{,}8\text{ px}$ e $\sigma_{\text{pose}} = 0{,}010\text{ m}$, a incerteza típica na faixa de permanência (`3–5 cm`) é **$\sigma_d \approx 0{,}013\text{–}0{,}014\text{ m}$** (`±1,4 cm`). Caso a bexiga tenha diâmetro desconhecido, o estimador ativa a **auto-calibração por paralaxe ativa** durante a aproximação ($D_{\text{est}} = 2\,\Delta s / (1/\sin\theta_1 - 1/\sin\theta_2)$), validada em teste com uma bexiga de `19 cm` (`0` colisões).

### 4.3. Validação Independente da Distância (`R04` e `R05`)
Como a estimativa interna não comprova isoladamente o requisito:
- **Em simulação:** o simulador grava separadamente em `ground_truth_eval.csv` a distância verdadeira $d_{\text{gt}}$ e uma medição independente simulada ($\sigma_{\text{ref}} = 0{,}004\text{ m}$ a `20 Hz`), estritamente isoladas do detector e planejador.
- **Em voo real:** posiciona-se uma **câmera externa fixa ortogonal** (tripé a `~1,5 m`, `30 fps`) com **régua/gabarito milimetrado** no plano do balão e do drone (resolução espacial `~1 mm/px`, incerteza combinada de leitura + paralaxe $\sigma_{\text{ref}} \le 0{,}004\text{ m}$). O vídeo sincronizado ao timestamp dos logs comprova continuamente $0 < d_{\text{ref}}(t) \le 0{,}05\text{ m}$ ao longo dos `60 s` em tempo real, sem realimentar o controle.

---

## 5. Resultados Quantitativos de Verificação (Simulação vs. Voo Real)

> **Separação explícita de ambientes (`P06`, Seção 7):** todos os resultados quantitativos nas tabelas 5.1 e 5.2 foram obtidos em **simulação 3D (`environment = simulation`, `time_scale = 50,0x`)**, gravados em `logs/simulation/`. Eles **não** substituem a demonstração obrigatória em voo real (Tabela 5.4). Toda a suíte automatizada executa **28/28 testes aprovados** (`python -m unittest discover -s tests -v`).

### 5.1. Projeto 1 — Simulação 3D (`logs/simulation/projeto1/`)

| Cenário (`seed`) | Estado final | Duração (s) | Erro máx. $z$ ($\le 0{,}15\text{ m}$) | Cross-track ($\le 0{,}25\text{ m}$) | Fechamento est. / GT ($\le 0{,}30\text{ m}$) | $\|v_z\|$ toque ($\le 0{,}20\text{ m/s}$) | Permanências 60 s (resets) | Resultado |
|---|---|---:|---:|---:|---:|---:|---|---|
| `projeto1_nominal` (`42`) | `DONE` | `284,40` | `0,0280 m` | `0,0852 m` | `0,0485 / 0,0948 m` | `0,1481 m/s` | A,B,C,D: `60,05 s` (`0` resets) | **PASS** |
| `projeto1_perturbacao_hover` (`101`) | `DONE` | `308,75` | `0,0409 m` | `0,0817 m` | `0,0508 / 0,1404 m` | `0,1415 m/s` | A,B,C,D: `60,05 s` (`1` reset em B) | **PASS** |
| `projeto1_falha_link` (`202`) | `FAILSAFE` | `87,05` | `0,0307 m` | `0,0037 m` | — | `0,1336 m/s` | `TELEMETRY_LINK_TIMEOUT` + pouso local | **FAILSAFE OK** |
| `projeto1_falha_bateria` (`303`) | `FAILSAFE` | `39,40` | `0,0304 m` | `0,0000 m` | — | `0,1366 m/s` | `LOW_BATTERY_18.0pct` + pouso local | **FAILSAFE OK** |

### 5.2. Projeto 2 — Simulação 3D dos 7 Cenários Obrigatórios (`logs/simulation/projeto2/`)

| Cenário (`seed`) | Estado final | Duração (s) | Alvos concluídos (`≥ 60 s`) | Resets 60 s | Colisões / Não-alvo | Dist. mín. ref. ($\pm 0{,}004\text{ m}$) | Erro est. méd. / máx. | Resultado |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `projeto2_01_um_balao` (`101`) | `DONE` | `149,95` | `1` (`red`, `60,05 s`) | `0` | `0 / 0` | `0,0141 m` | `0,0005 / 0,0148 m` | **PASS** |
| `projeto2_02_multiplos_e_nao_alvos` (`202`) | `DONE` | `391,30` | `2` (`red`+`yellow`, `60,05 s`) | `2` | `0 / 0` | `0,0189 m` | `0,0005 / 0,0213 m` | **PASS** |
| `projeto2_03_ausencia_alvos` (`303`) | `DONE` | `89,55` | `0` (`0` falsos positivos) | `0` | `0 / 0` | — | — | **PASS** |
| `projeto2_04_iluminacao_oclusao` (`404`) | `DONE` | `161,05` | `1` (`red`, `60,05 s`) | `0` | `0 / 0` | `0,0248 m` | `0,0005 / 0,0131 m` | **PASS** |
| `projeto2_05_alvo_proximo_obstaculo` (`505`) | `DONE` | `150,60` | `1` (`red`, `60,05 s`) | `0` | `0 / 0` | `0,0252 m` | `0,0006 / 0,0141 m` | **PASS** |
| `projeto2_06_perda_deteccao` (`606`) | `DONE` | `184,25` | `1` (`red`, `60,05 s` pós-reset) | `1` | `0 / 0` | `0,0208 m` | `0,0005 / 0,0152 m` | **PASS** |
| `projeto2_07_falha_link_ou_timeout` (`707`) | `FAILSAFE` | `35,50` | `0` (`TELEMETRY_LINK_TIMEOUT`) | `1` | `0 / 0` | `0,0215 m` | `0,0013 / 0,0135 m` | **FAILSAFE OK** |

*Teste adicional de robustez (`test_auto_diameter_parallax_handles_non_nominal_19cm_balloon`):* bexiga real de `19 cm` com configuração nominal de `24 cm` — o estimador de paralaxe ativa calibrou o diâmetro em voo para `~0,19 m`, concluindo `60,05 s` em `0 < d ≤ 0,05 m` com **0 colisões**.

### 5.3. Simulador 3D Interativo Standalone (Inspeção Offline de Todos os Cenários)
Para permitir a inspeção interativa e reproduzível de todos os cenários simulados sem exigir instalação de Python, servidor local ou acesso à internet, o visualizador 3D ([`src/simulator/viewer_3d.py`](../../src/simulator/viewer_3d.py)) gera uma aplicação web autônoma em arquivo único: **[`docs/simulador_3d_interativo_psi3442.html`](../simulador_3d_interativo_psi3442.html)** (`python -m src.simulator.viewer_3d --export-html docs/simulador_3d_interativo_psi3442.html`).

- **Cobertura completa:** embute todos os **12 cenários simulados** (os 4 do Projeto 1 e os 8 do Projeto 2, incluindo múltiplos alvos vermelhos e não-alvos, iluminação/oclusão, obstáculos, perda de detecção e falhas de link/bateria).
- **Interatividade 3D offline:** câmera orbital livre (mouse ou toque), presets (*3D Perspectiva*, *Topo XY*, *Zoom Lateral 5 cm* e *Seguir Drone*), renderização do DJI Mini 4 Pro com o envelope externo das hélices (`298 × 373 × 101 mm`), trajetória estimada vs. verdade de referência, controle de velocidade (`1x` a `50x`), linha do tempo navegável, barra de permanência de `60 s` e log cronológico de eventos de supervisão.

### 5.4. Registro de Validação em Voo Real (`logs/real_flight/` — preencher após o ensaio físico)

| Ensaio Físico (`environment = real_flight`, `time_scale = 1,0x`) | Diretório de Logs | Critério Principal | Resultado Obtido | Status |
|---|---|---|---|---|
| Bancada de telemetria + eixos (`bench_axis_check.py`) | `config/dji_hardware_calibration.json` | Mapeamento `+X/+Y/+Z/+Yaw` validado | `[preencher após bancada]` | Pendente voo físico |
| Projeto 1 — Quadrado real (`P01–P06`) | `logs/real_flight/projeto1/` | `4 × 60 s` reais, `err_z ≤ 0,15 m`, pouso suave | `[preencher após voo real]` | Pendente voo físico |
| Projeto 2 — Balões real (`R01–R09`) | `logs/real_flight/projeto2/` | `0 < d_ref ≤ 0,05 m` por `≥ 60 s` + câmera lateral | `[preencher após voo real]` | Pendente voo físico |

---

## 6. Matriz de Rastreabilidade Final

| Req. | Função (N1 / Nn) | Elemento de Arquitetura | Arquivo / Código | Teste e Evidência |
|---|---|---|---|---|
| **P01** | `F3` / `Leaf_FuseAltitudeComplementary` | `AplicacaoMissaoPython` | `src/mission_core/estimation/state_estimator.py`, `config/projeto1_quadrado/mission_config.json` | `test_mission_core.py`, `projeto1_nominal/summary.json` (`0,028 m`) + voo real |
| **P02** | `F4` / `Leaf_SampleTrapezoidalLeg` | `AplicacaoMissaoPython` | `src/mission_core/planning/square_planner.py` | `test_trapezoidal_planner_reaches_exact_endpoint`, `trajectory_report.svg` + voo real |
| **P03** | `F6` / `Leaf_EvaluateContinuousHover60s` | `AplicacaoMissaoPython` | `src/mission_core/supervision/mission_supervisor.py` | `test_nominal_square_mission_passes_p01_to_p06` (`4× 60,05 s`) + voo real |
| **P04** | `F5` / `Leaf_ComputeTwoStageSoftLanding` | `AplicacaoMissaoPython` + `AdaptadorAndroidMSDKv5` | `src/mission_core/control/flight_controller.py`, `DjiControllerBridge.kt` | `test_controller_enu_to_body_rotation_and_soft_landing` (`0,148 m/s`) + voo real |
| **P05** | `F6`, `F7` | `AplicacaoMissaoPython` + `EstacaoOperador` | `mission_supervisor.py`, `especificacao_projeto1_p01_p06.md` | `test_hover_disturbance_resets_60s_timer_and_recovers` (`HOVER_TIMER_RESET`) |
| **P06** | `F6`, `F7` | `arquiteturaNivel1` + SysML 2.0 | `models/sysml/nivel_{0,1,n}/*.sysml`, `run_square_mission.py`, `mission_logger.py` | `test_projeto1_scenarios.py` + `logs/simulation/projeto1/*` |
| **R01** | `F4`, `F6` / `Mod_ConfigLoader` | `AplicacaoMissaoPython` | `src/adapters/common/balloon_config.py`, `config/projeto2_baloes/mission_config.json`, `calibration_store.py` | `test_balloon_config_loading_r01`, `test_calibration_store_and_hsv_auto_calibration` |
| **R02** | `F1`, `F2` / `Leaf_SegmentAndClassifyBalloons` | `AdaptadorAndroidMSDKv5` + `AplicacaoMissaoPython` | `src/mission_core/perception/balloon_detector.py`, `DjiControllerBridge.kt`, `quick_preflight.py` | `test_detector_hsv_jpeg_and_distance_estimation_r02_r05`, `projeto2_04_iluminacao_oclusao` |
| **R03** | `F4`, `F6` / `Leaf_PlanBalloonSearchAndApproach` | `AplicacaoMissaoPython` (`MaquinaEstadosProjeto2`) | `src/mission_core/planning/balloon_planner.py`, `balloon_supervisor.py`, `run_balloon_mission.py` | `test_scenario_01..03` (`1` balão, múltiplos balões, ausência de alvos) |
| **R04** | `F3`, `F5`, `F6` / `Leaf_EstimateBalloonSurfaceDistance` | `AplicacaoMissaoPython` + `SistemaValidacaoIndependente` | `src/mission_core/estimation/distance_estimator.py`, `balloon_supervisor.py` | `test_envelope_geometry_r04_collision_and_5cm_band`, `test_deduplication_prevents_double_counting_r04`, `test_auto_diameter_parallax_handles_non_nominal_19cm_balloon` |
| **R05** | `F3` | `AplicacaoMissaoPython` (isolado de GT) | `distance_estimator.py`, `balloon_sim_adapter.py`, `balloon_world.py` | `ground_truth_eval.csv` isolado; erro médio `0,5–0,6 mm` nos cenários simulados |
| **R06** | `F4`, `F6` | `AplicacaoMissaoPython` | `balloon_planner.py` (`_apply_repulsion_enu`), `balloon_supervisor.py` | `test_scenario_02` e `test_scenario_05_target_near_obstacle_r06` (`0` colisões, `0` intrusões) |
| **R07** | `F1`, `F6` | `AdaptadorAndroidMSDKv5` + `AplicacaoMissaoPython` | `DjiControllerBridge.kt` (watchdog), `dji_adapter.py`, `balloon_supervisor.py` | `test_telemetry_timeout_and_android_watchdog`, `test_scenario_06`, `test_scenario_07` |
| **R08** | `F7` / `Leaf_RecordTelemetryEventsAndSummary` | `EstacaoOperador` | `balloon_logger.py`, `live_dashboard.py` (`http://127.0.0.1:8080`), `viewer_3d.py` | `test_live_dashboard_http_r08` + `mission_report.svg`, CSV/JSONL/JSON e `docs/simulador_3d_interativo_psi3442.html` |
| **R09** | Todos | `AplicacaoMissaoPython` + `Simulador3DLocal` | `README.md`, `requirements.txt`, `dji_android_adapter/README.md`, `viewer_3d.py` (`--export-html`) | `test_reproducibility_with_same_seed`, `test_scenario_01_single_balloon_and_reproducibility` (`28/28` OK) + HTML 3D standalone |

---

## 7. Justificativa Técnico-Econômica da Solução

### 7.1. Motivação Operacional e Impacto Econômico do Risco Baloeiro
A soltura ilegal de balões não tripulados constitui um risco relevante à aviação civil brasileira, especialmente nas áreas terminais de São Paulo (Congonhas e Guarulhos) e Rio de Janeiro. Dados públicos do **CENIPA** e do **DECEA** registram centenas de avistamentos anuais próximos a corredores de aproximação, causando desvios de rota (*holdings*), arremetidas, fechamento temporário de pistas e risco de colisão com aeronaves e incêndios em áreas urbanas e subestações elétricas. Um único evento de fechamento de pista em aeroporto de grande porte ou reparo de ingestão em motor pode gerar perdas entre **US\$ 50 mil e US\$ 1,5 milhão** entre combustível extra, atrasos em cascata e manutenção não programada. Nesse contexto, o exercício didático demonstra a viabilidade de sistemas embarcados autônomos de baixo custo para detecção visual, aproximação de precisão e monitoramento persistente em ambiente controlado.

### 7.2. Comparação Técnico-Econômica de Alternativas de Plataforma

| Critério | **Alternativa A (Adotada): DJI Mini 4 Pro + RC-N2 + Android MSDK v5 + Python** | Alternativa B: DJI Matrice 30/350 + Payload/Onboard SDK | Alternativa C: Drone Customizado PX4 + Jetson Orin Nano + Lidar/Stereo |
|---|---|---|---|
| **Massa e segurança indoor** | **< 249 g** (baixo risco cinético em sala de aula, isento de registro complexo) | `3,7–6,5 kg` (inviável/perigoso em sala fechada) | `1,2–2,5 kg` (alto risco de lesão sem gaiola pesada) |
| **CAPEX estimado (hardware)** | **~R\$ 6.500 – R\$ 8.500** (Mini 4 Pro + RC-N2 + celular Android já existente + notebook) | `R\$ 70.000 – R\$ 140.000` | `R\$ 14.000 – R\$ 25.000` (frame, Pixhawk, Jetson, Depth Cam, baterias, rádio) |
| **Tempo de integração / risco** | **Baixo:** voo estabilizado de fábrica (VPS + IR 3D) + foco no software de missão | Médio (requer infraestrutura enterprise e espaço externo) | **Alto:** sintonia PID, calibração VIO indoor, falhas de hardware/montagem |
| **Autonomia e manutenção** | ~30 min/bateria; peças de reposição baratas (hélices ~R\$ 60) | Alto OPEX de baterias e manutenção | Manutenção artesanal, baixa padronização |
| **Limitações técnicas** | Sem código embarcado no drone; depende da ponte Wi-Fi `Python ↔ Android` e câmera monocular | Custo proibitivo para ambiente acadêmico | Complexidade elevada para prazo de 3 semanas |

**Decisão justificada:** a **Alternativa A** entrega a melhor relação custo-benefício e segurança intrínseca para ambiente indoor (`< 249 g`), reduzindo o CAPEX em **~85–90%** frente à linha Enterprise e em **~55–65%** frente a uma pilha customizada PX4+Jetson, sem sacrificar rigor arquitetural: o desacoplamento via interface `DroneAdapter` permite migrar o mesmo núcleo `src/mission_core` para plataformas maiores (ex.: PX4/MAVLink ou PSDK em operação externa real) trocando apenas a camada adaptadora.

### 7.3. Custos de Desenvolvimento, Operação (OPEX) e Escalabilidade
- **Custo de software:** **R\$ 0** em licenças — pilha 100% baseada em software gratuito/aberto (`Python 3`, `NumPy`, `Pillow`, `Kotlin`, `Android Studio`, `SysON`, `Java-WebSocket`, `DJI Mobile SDK v5` gratuito via DJI Developer Portal).
- **Redução de custo de testes via simulação 3D:** os 11 cenários simulados (executados a `50x` de velocidade) evitaram desgaste de baterias, quebras de hélices e colisões em sala durante a depuração de 5 defeitos críticos do modelo espiral (estimativa conservadora de economia de `8–12 horas` de bancada e risco zero de perda do equipamento de ~R\$ 7.000).
- **Escalabilidade para aplicação real (além da sala de aula):** para eventual operação externa contra balões reais (sujeita à regulamentação ANAC/DECEA), o mesmo núcleo modular precisaria evoluir apenas nos sensores e atuadores: substituição da visão monocular por câmera estéreo/LiDAR sólido (para eliminar ambiguidade de escala a longas distâncias), link de telemetria embarcado sem dependência de Wi-Fi local e aeronave resistente a vento com paraquedas/geofencing homologado.

---

## 8. Limitações Conhecidas e Transparência no Uso de IA

- **Limitações técnicas documentadas:** (1) em ambiente indoor sem GNSS, a posição horizontal depende do fluxo óptico inferior (VPS), exigindo piso iluminado e com textura; (2) a estimação monocular de distância depende do diâmetro real da bexiga (mitigada pela auto-calibração por paralaxe ativa em voo e pela opção `--balloon-diameter`); (3) a ponte Wi-Fi `Python ↔ Android` introduz latência (~`20–50 ms` em Hotspot local), mitigada por saturação de velocidade e watchdog independente no Android (`0,35 s` / `2,0 s`).
- **Uso de IA:** todas as sessões, prompts relevantes, ferramentas utilizadas (Antigravity / Gemini), artefatos gerados e correções do modelo espiral estão auditavelmente registrados em [`docs/ia_logs/registro_uso_ia.md`](../ia_logs/registro_uso_ia.md). A revisão de requisitos, validação de hardware e execução presencial permanecem sob responsabilidade integral da equipe.

---

## 9. Referências Acadêmicas, Técnicas e Oficiais

1. **DJI Developer — Mobile SDK v5 Documentation & API Reference:** <https://developer.dji.com/doc/mobile-sdk-tutorial/en/index.html> (consultado em Nov–Dez/2026; versão adotada `com.dji:dji-sdk-v5-aircraft:5.20.1`).
2. **DJI — Compatibilidade de Produtos, Controles Remotos e SDKs (Mini 4 Pro + RC-N2 / RC-N3):** <https://support.dji.com/help/content?customId=01700000763&lang=en>
3. **DJI — Mini 4 Pro Official Technical Specifications (Massa, Dimensões, VPS, FOV 82,1°):** <https://www.dji.com/mini-4-pro/specs>
4. **OMG / Eclipse SysON — Systems Modeling Language (SysML v2.0):** <https://mbse-syson.org/> e especificação OMG SysML v2 (<https://www.omg.org/sysml/sysmlv2/>).
5. **Boehm, B. W. (1988).** *A Spiral Model of Software Development and Enhancement*. IEEE Computer, 21(5), 61–72.
6. **Chaumette, F., & Hutchinson, S. (2006).** *Visual Servo Control, Part I: Basic Approaches*. IEEE Robotics & Automation Magazine, 13(4), 82–90.
7. **Khatib, O. (1986).** *Real-Time Obstacle Avoidance for Manipulators and Mobile Robots*. International Journal of Robotics Research, 5(1), 90–98.
8. **CENIPA / DECEA (Força Aérea Brasileira).** *Relatórios e Campanhas de Prevenção ao Risco Baloeiro no Espaço Aéreo Brasileiro*. Disponível em <https://www2.fab.mil.br/cenipa/>.
