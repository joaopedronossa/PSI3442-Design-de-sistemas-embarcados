# PSI3442 — Modelagem e Demonstração em Voo Real do Risco Baloeiro (DJI Mini 4 Pro)

Projeto da Segunda Prova (**P2**) da disciplina **PSI3442 — Projeto de Sistemas Embarcados** (EPUSP, docente Prof. Dr. Marcelo Knörich Zuffo, enunciado Versão 2.5).  
**Autor:** João Pedro Nossa Silva — Nº USP: `13683070`

O sistema implementa, sob uma arquitetura modular única modelada em **SysML 2.0 (níveis 0, 1 e n)**, dois projetos sequenciais para o **DJI Mini 4 Pro** com controle **DJI RC-N2 / RC-N3** (sem tela) + aplicativo Android **DJI Mobile SDK v5**:

1. **Projeto 1 (Familiarização — P01–P06):** decolagem vertical a `1,80 m`, quadrado horizontal de `1,50 m` com permanência contínua de `≥ 60 s` em `A`, `B`, `C` e `D` (com reinício automático em violação de tolerância), retorno a `A` e pouso suave em duas etapas.
2. **Projeto 2 (Missão dos Balões — R01–R09):** detecção e classificação de balões (cores-alvo vs. não alvo) por visão computacional, aproximação autônoma até `0 < d ≤ 0,05 m` da superfície da bexiga ao envelope externo das hélices (`298 × 373 × 101 mm`), rastreio relativo por `≥ 60 s` contínuos sem colisão nem contagem duplicada, desvio de obstáculos/não-alvos, recuperação de falhas indoor (sem GNSS RTH) e painel de observabilidade ao vivo.

---

## 1. Arquitetura de Integração (Voo Real vs. Simulação)

```text
Núcleo de Missão Python (src/mission_core)  ← contrato único DroneAdapter
 ├── [Modo Simulação] SimAdapter / BalloonSimAdapter ↔ Simulador 3D Mini 4 Pro
 └── [Modo Voo Real ] DjiBridgeAdapter (WebSocket RFC 6455 JSON, 20 Hz, heartbeat ≤ 0,40 s)
                       ↕  Wi-Fi local (Hotspot Android)
                      dji_android_adapter (Kotlin arm64-v8a + DJI Mobile SDK v5.20.1 + watchdog 0,35 s / 2,0 s)
                       ↕  Cabo USB-C (USB Accessory)
                      Controle Remoto DJI RC-N2 / RC-N3 (override manual do piloto)
                       ↕  Enlace proprietário DJI O4
                      Aeronave DJI Mini 4 Pro
```

---

## 2. Estrutura do Repositório

- [`docs/final/relatorio_final_psi3442_p2.md`](docs/final/relatorio_final_psi3442_p2.md) — **Relatório final completo** (resultados, incerteza dos `5 cm`, rastreabilidade, justificativa técnico-econômica ≤ 2 páginas e referências).
- [`docs/guia_apresentacao_voo_real.md`](docs/guia_apresentacao_voo_real.md) — Roteiro passo a passo para o dia da demonstração em voo real.
- [`docs/intermediaria/`](docs/intermediaria/) — Entrega intermediária da arquitetura e especificação quantitativa `P01–P06`.
- [`docs/ia_logs/registro_uso_ia.md`](docs/ia_logs/registro_uso_ia.md) — Registro completo de ferramentas, prompts e iterações do modelo espiral.
- [`models/sysml/`](models/sysml/) e [`models/views/`](models/views/) — Modelos editáveis **SysML 2.0** (níveis 0, 1 e n, compatíveis com **SysON**) e diagramas SVG.
- [`config/`](config/) — Configurações parametrizadas (`projeto1_quadrado/`, `projeto2_baloes/`) e 11 cenários de simulação (`cenarios_simulacao/`).
- [`src/adapters/`](src/adapters/) — Contrato `DroneAdapter`, ponte de simulação (`sim_bridge/`) e ponte DJI WebSocket (`dji_bridge/`).
- [`src/mission_core/`](src/mission_core/) — Módulos reutilizáveis: `perception/`, `estimation/`, `planning/`, `control/`, `supervision/` e `telemetry_ui/` (logger + painel ao vivo).
- [`src/simulator/`](src/simulator/) — Simulador 3D do Mini 4 Pro (`mini4pro_physics.py`) e sala 3D com balões, obstáculos e câmera sintética (`balloon_world.py`).
- [`src/projects/`](src/projects/) — Executáveis CLI do Projeto 1 e Projeto 2 + assistente de pré-voo (`quick_preflight.py`).
- [`dji_android_adapter/`](dji_android_adapter/) — Projeto Android Studio completo (Kotlin, `arm64-v8a`, DJI MSDK `v5.20.1`) com guia de compilação em [`dji_android_adapter/README.md`](dji_android_adapter/README.md).
- [`tests/`](tests/) — Suíte automatizada de **28 testes** (unitários, integração WebSocket e 11 cenários simulados).
- [`logs/`](logs/) — Evidências separadas por ambiente: `logs/simulation/` (gerado em simulação) e `logs/real_flight/` (reservado para voo real).

---

## 3. Instalação e Reprodutibilidade (`R09`)

### Requisitos de Ambiente (validado)
- **Python:** `3.14.4` (compatível com Python `>= 3.10`)
- **Bibliotecas Python:** `numpy==2.5.4` e `Pillow==13.0.0` (apenas para o Projeto 2; o Projeto 1 e `dji_bridge` usam apenas biblioteca padrão Python)
- **Android (somente para compilar o APK de voo real):** Android Studio com **JDK 17**, **Android SDK 34**, celular físico `arm64-v8a`, `DJI Mobile SDK v5.20.1` (`com.dji:dji-sdk-v5-aircraft:5.20.1`) e `Java-WebSocket 1.5.7`.

### Instalação Python
```bash
python -m pip install -r requirements.txt
```

---

## 4. Execução dos Testes e Simulações

Todos os comandos abaixo devem ser executados a partir da **raiz do repositório**.

### 4.1. Suíte completa de testes automatizados (`28/28`)
```bash
python -m unittest discover -s tests -v
```

### 4.2. Projeto 1 — Quadrado `1,50 m` a `1,80 m` (Simulação)
```bash
# Todos os 4 cenários (nominal, perturbação em hover, falha de link, bateria baixa)
python -m src.projects.projeto1_familiarizacao.run_square_mission --all-scenarios

# Cenário individual (escala simulada 50x; adicione --realtime para 1x)
python -m src.projects.projeto1_familiarizacao.run_square_mission --scenario config/cenarios_simulacao/projeto1_nominal.json
```
Logs exportados em `logs/simulation/projeto1/<cenario>/` (`telemetry.csv`, `events.jsonl`, `ground_truth_eval.csv`, `summary.json`, `trajectory_report.svg`).

### 4.3. Projeto 2 — Balões `0 < d ≤ 0,05 m` por `≥ 60 s` (Simulação)
```bash
# Todos os cenários obrigatórios da Seção 7
python -m src.projects.projeto2_baloes.run_balloon_mission --all-scenarios

# Cenário individual com painel web ao vivo em http://127.0.0.1:8080
python -m src.projects.projeto2_baloes.run_balloon_mission --scenario config/cenarios_simulacao/projeto2_02_multiplos_e_nao_alvos.json --live-console --dashboard-port 8080
```
Logs exportados em `logs/simulation/projeto2/<cenario>/` (`telemetry.csv`, `events.jsonl`, `ground_truth_eval.csv`, `summary.json`, `mission_report.svg`).

### 4.4. Visualizador 3D Interativo (Replay de todos os cenários P1 e P2)
```bash
python -m src.simulator.viewer_3d --port 8090
```
Abra `http://127.0.0.1:8090` no navegador para visualizar a animação 3D offline do DJI Mini 4 Pro (envelope das hélices, trajetórias estimada vs. referência, quadrado de `1,50 m`, balões e obstáculos).

---

## 5. Compilação Android e Execução em Voo Real (`Mini 4 Pro + RC-N2`)

Consulte os guias completos em [`dji_android_adapter/README.md`](dji_android_adapter/README.md) e [`docs/guia_apresentacao_voo_real.md`](docs/guia_apresentacao_voo_real.md).

Resumo dos comandos (com o celular Android `arm64-v8a` conectado via USB-C ao **DJI RC-N2** em modo `N` e notebook conectado ao Hotspot Wi-Fi do celular):

```bash
# 1. (Uma única vez em bancada) Validar e salvar mapeamento de eixos (+X/+Y/+Z/+Yaw)
python -m src.adapters.dji_bridge.bench_axis_check --host <IP_CELULAR> --allow-flight --save-axes

# 2. (Na sala, sem ligar motores) Pré-voo automático + auto-calibração HSV na luz da sala
python -m src.projects.projeto2_baloes.quick_preflight --host <IP_CELULAR> --calibrate-colors red yellow

# 3. Voo real — Projeto 1 (logs salvos em logs/real_flight/projeto1/)
python -m src.projects.projeto1_familiarizacao.run_square_mission --mode dji

# 4. Voo real — Projeto 2 (auto-diâmetro ativo + painel ao vivo em http://127.0.0.1:8080)
python -m src.projects.projeto2_baloes.run_balloon_mission --mode dji
```

> **Segurança indoor:** `use_gnss_rth = false` em toda a arquitetura. O piloto humano no RC-N2 mantém prioridade física imediata; há botões de emergência no app Android e watchdog local independente (`0,35 s` hover / `2,0 s` pouso vertical local).
