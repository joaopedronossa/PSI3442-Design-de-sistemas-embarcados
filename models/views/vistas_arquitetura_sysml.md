# Vistas Legíveis da Arquitetura SysML 2.0 — PSI3442 (P2)

> **Nota sobre o modelo fonte (Seção 4 do enunciado):** os diagramas abaixo são vistas complementares legíveis derivadas diretamente dos arquivos editáveis em **SysML 2.0** (padrão OMG SysML v2 textual, compatível com **SysON**):
> - Nível 0: [nivel0_contexto.sysml](../sysml/nivel_0/nivel0_contexto.sysml) | **SVG:** [diagrama_nivel_0_contexto.svg](diagrama_nivel_0_contexto.svg)
> - Nível 1: [nivel1_arquitetura_funcional.sysml](../sysml/nivel_1/nivel1_arquitetura_funcional.sysml) | **SVG:** [diagrama_nivel_1_arquitetura.svg](diagrama_nivel_1_arquitetura.svg)
> - Nível n (Nível 2 módulos + Nível 3 folhas): [nivel_n_implementacao.sysml](../sysml/nivel_n/nivel_n_implementacao.sysml) | **SVG:** [diagrama_nivel_2_implementacao.svg](diagrama_nivel_2_implementacao.svg)

---

## Como importar no SysON e gerar as vistas nativas

1. Acesse a instância do **SysON** (`https://mbse-syson.org/` ou servidor local/Docker da equipe) e crie um novo projeto SysML v2 (ex.: `PSI3442_P2_Mini4Pro`).
2. Clique em **Upload Model** (ícone de importação no Explorer) e envie os arquivos **nesta ordem** para resolução automática de pacotes:
   1. `models/sysml/nivel_0/nivel0_contexto.sysml`
   2. `models/sysml/nivel_1/nivel1_arquitetura_funcional.sysml`
   3. `models/sysml/nivel_n/nivel_n_implementacao.sysml`
   *(Alternativa em arquivo único: `models/sysml/psi3442_modelo_completo.sysml`, gerado a partir dos três arquivos acima.)*
3. Crie no SysON as vistas recomendadas e exporte em PNG/SVG para esta pasta (`models/views/`):
   - **General View — Nível 0:** `contextoOperacional`, atores externos e árvore de requisitos `P01..P06`, `R01..R09`.
   - **Interconnection / General View — Nível 1:** `arquiteturaNivel1`, interfaces `Python ↔ Android ↔ RC-N2 ↔ Mini 4 Pro` e alocações `F1..F7`.
   - **State Transition View — Nível 1:** `MaquinaEstadosProjeto1` e `MaquinaEstadosProjeto2`.
   - **Action Flow / General View — Nível n:** `implementacaoNivelN` e alocações das funções folha aos módulos de código.

---

## 1. Vista de Nível 0 — Contexto, Fronteira e Fluxos

```mermaid
flowchart LR
    OP["Operador Humano\n(Inicia / Aborta / Prioridade RC-N2)"]
    ENV["Ambiente Físico: Sala de Aula\n(Piso, Paredes, Teto, Mobiliário,\nBalões-alvo e Não-alvo, Sem GNSS)"]
    PWR["Fonte de Energia\n(Bateria Li-Po Mini 4 Pro + RC + Android + PC)"]
    SIM["Ambiente de Simulação 3D\n(Teste Opcional — Separado do Voo Real)"]
    VAL["Sistema de Validação Independente\n(Trena / Câmera Externa)\nPROIBIDO realimentar controle (R05)"]

    SOI["SOI: Sistema Autônomo Risco Baloeiro\nFunção Global: ExecutarMissoesAutonomasIndoor\n(Projeto 1: Quadrado | Projeto 2: Balões ≤ 5 cm)\nAeronave: DJI Mini 4 Pro (< 249 g)"]

    OP -->|"ComandoOperador (START/ABORT)\nConfiguracaoMissao"| SOI
    SOI -->|"StatusObservabilidade\nLogEvidencia (CSV/JSONL/JSON)"| OP
    ENV -->|"Cena Visual (Balões/Obstáculos)\nDistância ao Piso / Fluxo Óptico"| SOI
    SOI -->|"Empuxo Aerodinâmico / Movimento 3D"| ENV
    PWR -->|"Energia Elétrica (Li-Po / USB)"| SOI
    SIM <-->|"Observações Simuladas /\nComandos (via DroneAdapter)"| SOI
    ENV -.->|"Observação Externa Pós-Voo"| VAL
```

---

## 2. Vista de Nível 1 — Decomposição Funcional, Alocação e Reutilização (P1 ↔ P2)

```mermaid
flowchart TB
    subgraph EST["Estação do Operador (PC)"]
        F7["F7: Registrar Resultados e Observabilidade\n[100% REUTILIZADA P1 + P2]"]
    end

    subgraph PY["Aplicação de Missão Python (src/mission_core)"]
        F2["F2: Perceber e Classificar Alvos\n[ESPECÍFICA P2]"]
        F3["F3: Estimar Estado Indoor e Distância\n[REUTILIZADA + ESTENDIDA P1 → P2]"]
        F6["F6: Supervisionar Restrições, 60 s e Falhas\n[REUTILIZADA + ESTENDIDA P1 → P2]"]
        F4["F4: Planejar Missão e Trajetória\n[ESTENDIDA P1 → P2]"]
        F5["F5: Controlar Voo e Aproximação (ENU→BODY)\n[100% REUTILIZADA P1 + P2]"]
    end

    subgraph AND["Adaptador Android (MSDK v5 arm64-v8a)"]
        F1["F1: Adquirir Imagens/Telemetria e Atuar Virtual Stick\n[REUTILIZADA P1 + P2 | Watchdog local ≤ 0,35 s]"]
    end

    subgraph HW["Cadeia Hardware DJI (Controlador de Voo Fechado)"]
        RC["Controle Remoto DJI RC-N2 / RC-N3\n(USB Accessory + Enlace O4 + Override Manual)"]
        DRONE["Aeronave DJI Mini 4 Pro\n(VPS Inferior, IR 3D, IMU, Câmera Gimbal)"]
    end

    SIM["Simulador 3D Local\n(Plugável na mesma interface DroneAdapter)"]

    DRONE <-->|"Enlace DJI O4"| RC
    RC <-->|"USB Accessory"| F1
    F1 -->|"Telemetria 20 Hz + Vídeo (P2)"| F2
    F1 -->|"Telemetria 20 Hz (sem GNSS)"| F3
    F2 -->|"Detecções (cor, bbox, oclusão)"| F3
    F2 -->|"Confirmação de alvo"| F6
    F3 -->|"Pose ENU + Distância (P2)"| F6
    F3 -->|"Pose ENU"| F4
    F3 -->|"Pose ENU"| F5
    F6 -->|"Estado FSM + Permissão"| F4
    F6 -->|"Estado FSM + Failsafe"| F5
    F4 -->|"Referência (x,y,z,v_ff)"| F5
    F5 -->|"VelocityCommand BODY (20 Hz)"| F1
    F6 -->|"Eventos / Resets 60 s / Falhas"| F7
    F3 -->|"Série Temporal 20 Hz"| F7

    SIM -.->|"Modo Simulação (mesmo DroneAdapter)"| F3
    F5 -.->|"Modo Simulação (mesmo DroneAdapter)"| SIM
```

---

## 3. Vista Comportamental — Máquinas de Estados (Nível 1)

### 3.1. Projeto 1 — Quadrado de Familiarização (P01–P06)

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> TAKEOFF : Preflight OK (Bat >= 35%, Link OK)
    INIT --> FAILSAFE : Falha Preflight
    TAKEOFF --> HOVER_VERTEX : A=(0;0;1,80) estabilizado (1,0 s)
    HOVER_VERTEX --> MOVE_LEG : 60,0 s contínuos em A, B ou C
    MOVE_LEG --> HOVER_VERTEX : Vértice B, C ou D estabilizado
    HOVER_VERTEX --> RETURN_LEG : 60,0 s contínuos em D
    RETURN_LEG --> STABILIZE_RETURN : Retorno a A concluído
    STABILIZE_RETURN --> LAND : Estabilizado 2,5 s (sem nova espera 60 s)
    LAND --> DONE : is_flying=false e motors_on=false
    DONE --> [*]

    TAKEOFF --> FAILSAFE : Timeout / Bateria <= 20% / Link > 0,40 s / Geofence / Abort
    HOVER_VERTEX --> FAILSAFE : Timeout / Bateria <= 20% / Link > 0,40 s / Geofence / Abort
    MOVE_LEG --> FAILSAFE : Timeout / Bateria <= 20% / Link > 0,40 s / Geofence / Abort
    RETURN_LEG --> FAILSAFE : Timeout / Bateria <= 20% / Link > 0,40 s / Geofence / Abort
    LAND --> FAILSAFE : Timeout pouso
    FAILSAFE --> [*] : Hover 1 s + Pouso vertical suave local (sem GNSS RTH)
```

### 3.2. Projeto 2 — Identificação e "Destruição" Virtual de Balões (R01–R09)

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> DECOLAGEM : Preflight OK
    DECOLAGEM --> BUSCA : Altura operacional atingida
    BUSCA --> SELECAO_ALVO : Balão de cor-alvo confirmado
    SELECAO_ALVO --> APROXIMACAO : Alvo selecionado (não concluído)
    APROXIMACAO --> PERMANENCIA_5CM : 0 < d <= 0,05 m sem colisão
    PERMANENCIA_5CM --> APROXIMACAO : Saiu de 5 cm (reinicia 60 s)
    PERMANENCIA_5CM --> AFASTAMENTO : >= 60 s contínuos (marca concluído)
    AFASTAMENTO --> BUSCA : Ainda há alvos / busca ativa
    AFASTAMENTO --> POUSO_SEGURO : Todos alvos concluídos
    APROXIMACAO --> ESPERA_RECUPERACAO : Perda de detecção / oclusão
    PERMANENCIA_5CM --> ESPERA_RECUPERACAO : Perda de detecção (reinicia 60 s)
    ESPERA_RECUPERACAO --> BUSCA : Alvo recuperado
    ESPERA_RECUPERACAO --> POUSO_SEGURO : Ausência prolongada de alvos
    POUSO_SEGURO --> CONCLUIDO : Pouso confirmado
    CONCLUIDO --> [*]
    ESPERA_RECUPERACAO --> FAILSAFE : Bateria crítica / Link / Geofence / Abort
    FAILSAFE --> [*] : Hover + Pouso vertical suave local
```

---

## 4. Vista de Integração DJI — Sequência de Malha Fechada (Seção 6)

```mermaid
sequenceDiagram
    participant PY as AplicacaoMissaoPython (20 Hz)
    participant AND as AdaptadorAndroid (MSDK v5)
    participant RC as Controle RC-N2 (USB + O4)
    participant DRONE as DJI Mini 4 Pro (VPS + IR 3D)

    loop Ciclo 20 Hz (dt = 50 ms)
        DRONE->>RC: Telemetria (KeyUltrasonicHeight, KeyAircraftVelocity, KeyAircraftAttitude, Battery) + Vídeo (P2)
        RC->>AND: Pacote USB Accessory (MSDK v5 KeyManager)
        AND->>PY: JSON TelemetryFrame (+ Frame Vídeo em P2) via Wi-Fi local
        PY->>PY: Estimação ENU -> Supervisão (60 s / P05 / Geofence) -> Controle ENU→BODY
        PY->>AND: JSON VelocityCommand (vx_body, vy_body, vz_up, yaw_rate) + Heartbeat
        alt Heartbeat válido (<= 0,35 s)
            AND->>RC: IVirtualStickManager.sendVirtualStickAdvancedParam(...)
            RC->>DRONE: Enlace O4 (Comando Virtual Stick)
        else Perda de link (> 0,35 s)
            AND->>RC: Watchdog local: zera velocidades (Hover imediato)
            Note over AND,DRONE: Se link não retornar em 2,0 s -> Pouso suave local (sem GNSS RTH)
        end
    end
```

---

## 5. Vista de Nível n — Alocação para Módulos Reais do Repositório

```mermaid
flowchart LR
    subgraph N1["Funções Nível 1"]
        F1["F1: Aquisição/Atuação"]
        F2["F2: Percepção (P2)"]
        F3["F3: Estimação"]
        F4["F4: Planejamento"]
        F5["F5: Controle"]
        F6["F6: Supervisão"]
        F7["F7: Logs/UI"]
    end

    subgraph Nn["Módulos Nível n (Arquivos Reais)"]
        M1["src/adapters/common/drone_adapter.py\nsrc/adapters/sim_bridge/sim_adapter.py\nsrc/adapters/dji_bridge/ (Etapa 4)\ndji_android_adapter/ (Etapa 4)"]
        M2["src/mission_core/perception/\n(Projeto 2)"]
        M3["src/mission_core/estimation/state_estimator.py\n+ distance_estimator.py (P2)"]
        M4["src/mission_core/planning/square_planner.py\n+ balloon_planner.py (P2)"]
        M5["src/mission_core/control/flight_controller.py"]
        M6["src/mission_core/supervision/mission_supervisor.py"]
        M7["src/mission_core/telemetry_ui/mission_logger.py"]
    end

    F1 --> M1
    F2 --> M2
    F3 --> M3
    F4 --> M4
    F5 --> M5
    F6 --> M6
    F7 --> M7
```
