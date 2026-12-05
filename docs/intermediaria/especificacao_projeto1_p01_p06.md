# Especificação Técnica e Critérios de Aceitação — Questão 1 (Projeto 1: Familiarização)

**Disciplina:** PSI3442 — Projeto de Sistemas Embarcados  
**Documento:** Base técnica para Entrega Intermediária (27/11/2026)  
**Aeronave:** DJI Mini 4 Pro (integração via DJI Mobile SDK v5 para Android + controle compatível RC-N2/RC-N3)  
**Arquivo de configuração associado:** [`config/projeto1_quadrado/mission_config.json`](../../config/projeto1_quadrado/mission_config.json)

> **Identificação da Equipe (preencher antes da submissão):**
> - Integrante 1: `[Nome completo]` — Nº USP: `[00000000]`
> - Integrante 2: `[Nome completo]` — Nº USP: `[00000000]`
> - Integrante 3: `[Nome completo]` — Nº USP: `[00000000]`

---

## 1. Parâmetros de Referência do DJI Mini 4 Pro (Documentação Oficial)

Os critérios quantitativos e limites de controle definidos neste documento são fundamentados nas especificações oficiais do DJI Mini 4 Pro (evitando atribuir precisão centimétrica não suportada pelos sensores embarcados):

| Parâmetro | Valor Oficial | Impacto no Projeto 1 |
|---|---|---|
| Dimensões aberto (com hélices) | $298 \times 373 \times 101\text{ mm}$ ($C \times L \times A$) | Folgas de *geofence* na sala e referência geométrica (P01) |
| Massa de decolagem | $< 249\text{ g}$ (bateria padrão) | Dinâmica leve, sensível a correntes de ar internas; energia no pouso |
| Precisão de voo pairado (*Vision Positioning*) | Vertical: $\pm 0{,}10\text{ m}$ / Horizontal: $\pm 0{,}10\text{ m}$ | Piso físico real para as tolerâncias $\varepsilon_z$ e $\varepsilon_{xy}$ (P05) |
| Precisão de voo pairado (GNSS) | Vertical: $\pm 0{,}50\text{ m}$ / Horizontal: $\pm 0{,}50\text{ m}$ | **Não utilizável em sala de aula** (ambiente indoor sem GNSS confiável) |
| Sistema de sensores inferiores | Visão + Infravermelho 3D, faixa $0{,}3\text{–}12\text{ m}$ | Base para controle de altura ($1{,}80\text{ m}$ está dentro da faixa ótima) |
| Resolução de telemetria `KeyUltrasonicHeight` (MSDK v5) | $1\text{ dm}$ ($0{,}10\text{ m}$, erro de quantização $\pm 0{,}05\text{ m}$) | Influencia diretamente o filtro de estimação de $z$ e $\varepsilon_z$ |
| Velocidade máxima de subida / descida | $5\text{ m/s}$ (N/S), $3\text{ m/s}$ (C) | Exige saturação rígida em software para voo indoor e pouso suave |

---

## 2. Ponto de Referência Geométrico da Aeronave (P01)

- **Ponto de referência declarado:** **Centro geométrico da face inferior do chassi, no plano dos sensores inferiores (câmeras de visão voltadas para baixo e sensor infravermelho 3D)**.
- **Justificativa técnica:**
  1. É o plano físico a partir do qual o sensor inferior do Mini 4 Pro mede diretamente a distância vertical ao piso (`KeyUltrasonicHeight`), eliminando erro de paralaxe na malha de controle.
  2. Mantém correspondência direta com o envelope inferior da aeronave, simplificando a verificação da altura de $1{,}80\text{ m}$ em relação ao piso tanto por telemetria quanto por medição externa independente (ex.: trena vertical / régua graduada / câmera calibrada lateral).
- **Offset geométrico de repouso:** com o drone apoiado no piso antes da decolagem, o plano dos sensores inferiores encontra-se a uma altura nominal $h_{\text{repouso}} \approx 0{,}025\text{ m}$ do piso (valor parametrizado em `floor_to_reference_resting_offset_m`, a ser aferido no exemplar físico do laboratório antes do primeiro ensaio e mantido constante em todas as medições). A altura total do drone é $0{,}101\text{ m}$ (topo do chassi a $+0{,}076\text{ m}$ acima do ponto de referência).

---

## 3. Referencial Local e Trajetória do Quadrado (P02 e P03)

### 3.1. Referencial Local (`LOCAL_ENU_TAKEOFF`)
- **Origem $(0;\; 0;\; 0)$:** projeção vertical no piso sob o ponto de referência geométrico no instante de decolagem.
- **Eixo $+X$:** horizontal, alinhado à proa (frente) inicial da aeronave no instante de decolagem ($\psi_0$).
- **Eixo $+Y$:** horizontal, $90^\circ$ à esquerda do eixo $+X$ (sistema dextrógiro).
- **Eixo $+Z$:** vertical para cima, perpendicular ao piso.

### 3.2. Política de Orientação (*Yaw*)
- O ângulo de guinada (*yaw*) será mantido **constante em $\psi_{\text{alvo}} = \psi_0$** durante toda a missão (translação pura nos quatro lados do quadrado).
- **Justificativa:** em sala de aula há interferência magnética de estruturas metálicas e concreto armado; evitar giros de $90^\circ$ em cada vértice reduz erro de estimação angular e evita perturbações transitórias no sistema de posicionamento visual inferior (VPS).

### 3.3. Sequência de Vértices e Permanências (P02 e P03)
Sentido padrão adotado: **anti-horário (`A → B → C → D → A`)**, configurável para o sentido inverso (`A → D → C → B → A`) conforme a disposição do mobiliário da sala.

| Etapa | Estado da FSM | Alvo $(x;\; y;\; z)$ [m] | Permanência contínua obrigatória |
|---|---|---|---|
| 1 | `TAKEOFF` | $(0{,}00;\; 0{,}00;\; 1{,}80)$ | — (até entrar na janela de `A`) |
| 2 | `HOVER_VERTEX` (`A`) | $(0{,}00;\; 0{,}00;\; 1{,}80)$ | **$\ge 60{,}0\text{ s}$ contínuos** |
| 3 | `MOVE_LEG` (`A → B`) | $(1{,}50;\; 0{,}00;\; 1{,}80)$ | — |
| 4 | `HOVER_VERTEX` (`B`) | $(1{,}50;\; 0{,}00;\; 1{,}80)$ | **$\ge 60{,}0\text{ s}$ contínuos** |
| 5 | `MOVE_LEG` (`B → C`) | $(1{,}50;\; 1{,}50;\; 1{,}80)$ | — |
| 6 | `HOVER_VERTEX` (`C`) | $(1{,}50;\; 1{,}50;\; 1{,}80)$ | **$\ge 60{,}0\text{ s}$ contínuos** |
| 7 | `MOVE_LEG` (`C → D`) | $(0{,}00;\; 1{,}50;\; 1{,}80)$ | — |
| 8 | `HOVER_VERTEX` (`D`) | $(0{,}00;\; 1{,}50;\; 1{,}80)$ | **$\ge 60{,}0\text{ s}$ contínuos** |
| 9 | `RETURN_LEG` (`D → A`) | $(0{,}00;\; 0{,}00;\; 1{,}80)$ | — |
| 10 | `STABILIZE_RETURN` (`A`) | $(0{,}00;\; 0{,}00;\; 1{,}80)$ | $2{,}5\text{ s}$ (estabilização; sem segunda espera de 60 s) |
| 11 | `LAND` | $(0{,}00;\; 0{,}00;\; 0{,}00)$ | Confirmação de pouso por telemetria (`is_flying=false`, `motors_on=false`) |

---

## 4. Critérios Quantitativos de Aceitação e Tolerâncias (P05)

> **Regra do enunciado (P05):** as tolerâncias abaixo são declaradas **antes dos testes** para aprovação docente na entrega intermediária e **não serão ampliadas retrospectivamente**.

| Grandeza | Símbolo | Limite Proposto | Justificativa Técnica |
|---|---|---|---|
| **Tolerância de altura** (deslocamentos e vértices) | $\varepsilon_z$ | **$\pm 0{,}15\text{ m}$** ($z \in [1{,}65;\; 1{,}95]\text{ m}$) | Combina a precisão oficial de hover vertical do VPS ($\pm 0{,}10\text{ m}$) com o erro de quantização de $1\text{ dm}$ ($\pm 0{,}05\text{ m}$) da telemetria `KeyUltrasonicHeight` ($\sqrt{0{,}10^2 + 0{,}05^2} \approx 0{,}112\text{ m}$), somando margem operacional conservadora para pequenas perturbações de fluxo de ar em sala fechada (~8,3% da altura de $1{,}80\text{ m}$). |
| **Tolerância de posição horizontal em vértice** (condição dos 60 s) | $\varepsilon_{xy,\text{vert}}$ | **$r_{xy} \le 0{,}20\text{ m}$** | Baseada na precisão nominal horizontal do VPS ($\pm 0{,}10\text{ m}$), acrescida da latência da malha `Python ↔ Android ↔ RC-N2 ↔ Drone` ($50\text{–}120\text{ ms}$) e pequenas derivas transitórias durante $60\text{ s}$ contínuos (~13,3% do lado de $1{,}50\text{ m}$). |
| **Tolerância de desvio transversal nas arestas** | $\varepsilon_{xy,\text{traj}}$ | **$\le 0{,}25\text{ m}$** | Limita o erro *cross-track* durante a aceleração, cruzeiro ($0{,}35\text{ m/s}$) e frenagem em cada aresta de $1{,}50\text{ m}$. |
| **Erro máximo de fechamento do quadrado** (medição externa independente em `A`) | $\varepsilon_{\text{fech}}$ | **$\le 0{,}30\text{ m}$** | Contabiliza o acúmulo de deriva (*drift*) de odometria indoor (sem GNSS) ao longo de ~5 minutos de voo ($6{,}0\text{ m}$ percorridos + $240\text{ s}$ de hover). |
| **Limite de velocidade para voo pairado** | $v_{\text{hover,max}}$ | **$\|v\|_{3D} \le 0{,}15\text{ m/s}$** e **$|v_z| \le 0{,}10\text{ m/s}$** | Distingue claramente voo pairado de deslocamento intencional ($0{,}35\text{ m/s}$), ficando acima do piso de ruído de `KeyAircraftVelocity` e das microcorreções automáticas do VPS (~$0{,}02\text{–}0{,}08\text{ m/s}$), evitando falsos reinícios. |
| **Limite de velocidade vertical no toque** (pouso suave — P04/P05) | $\|v_{z,\text{toque}}\|_{\max}$ | **$\|v_z\| \le 0{,}20\text{ m/s}$** (para $z \le 0{,}35\text{ m}$) | Garante impacto de baixíssima energia ($E_k \le \frac{1}{2} \cdot 0{,}249 \cdot 0{,}20^2 \approx 5\text{ mJ}$), sem rebote em piso rígido. Implementado por descida controlada em duas etapas: $0{,}28\text{ m/s}$ de $1{,}80\text{ m}$ até $0{,}45\text{ m}$, reduzindo para $0{,}12\text{ m/s}$ abaixo de $0{,}45\text{ m}$ até confirmação de toque. |

### 4.1. Regra Implementada para Contagem Contínua de 60 s (P03 e P05)
Em cada vértice $k \in \{A, B, C, D\}$, o temporizador $t_{\text{hover},k}$ (medido em tempo real monotônico na demonstração física; em tempo do simulador com escala explicitamente registrada na simulação) **só incrementa** quando todas as condições abaixo são satisfeitas na amostra atual:

$$r_{xy} = \sqrt{(x - x_k)^2 + (y - y_k)^2} \le 0{,}20\text{ m} \quad \land \quad |z - 1{,}80| \le 0{,}15\text{ m} \quad \land \quad \|v\|_{3D} \le 0{,}15\text{ m/s} \quad \land \quad |v_z| \le 0{,}10\text{ m/s}$$

- Se **qualquer** uma dessas condições for violada antes de completar $60{,}0\text{ s}$:
  1. O temporizador **reinicia imediatamente para $0{,}0\text{ s}$** (`t_hover = 0.0`).
  2. O contador `hover_resets` do vértice é incrementado.
  3. Um evento estruturado `HOVER_TIMER_RESET` é gravado nos logs com timestamp, vértice, duração perdida e grandeza que excedeu o limite.

---

## 5. Hipóteses Operacionais, Limites de Segurança e Failsafe (P06)

### 5.1. Hipóteses Operacionais
1. **Ambiente interno sem GNSS:** nenhuma função de navegação ou retorno utiliza GNSS ou RTH automático da DJI (`use_gnss_rth = false`).
2. **Condições mínimas para o VPS:** sala de aula com iluminação uniforme e piso com textura suficiente para o funcionamento do sistema de posicionamento visual inferior do Mini 4 Pro (evitar piso totalmente espelhado/liso sem marcação).
3. **Separação entre estimação e validação:** sensores/medições externas (trena, marcação no piso, câmera fixa externa) serão usados exclusivamente para auditar os erros reais pós-voo, jamais realimentados ao controlador.
4. **Prioridade do piloto humano:** o operador mantém o controle remoto físico (RC-N2) em mãos durante todo o voo real, com capacidade imediata de interrupção via comando de software (`ABORT`) ou tomada manual pelos sticks físicos.

### 5.2. Geofence e Condições de Transição para `FAILSAFE`
- **Volume permitido padrão (*geofence*):** $x \in [-0{,}60;\; 2{,}10]\text{ m}$, $y \in [-0{,}60;\; 2{,}10]\text{ m}$, $z \in [0{,}00;\; 2{,}40]\text{ m}$ (margem mínima recomendada de $0{,}60\text{ m}$ em relação a paredes, teto e mobiliário — ajustável em `mission_config.json` após vistoria da sala).
- **Gatilhos de `FAILSAFE`:**
  1. Perda de telemetria ou *heartbeat* `Python ↔ Android` por mais de $0{,}40\text{ s}$ (o adaptador Android zera imediatamente os comandos do Virtual Stick para frear e pairar; se o link não retornar em $2{,}0\text{ s}$, inicia pouso vertical suave local).
  2. Bateria abaixo de $20\%$ em voo (decolagem bloqueada abaixo de $35\%$).
  3. Violação dos limites do *geofence*.
  4. Timeout de fase (`takeoff > 20 s`, aresta `> 20 s`, permanência total em um vértice `> 180 s`, pouso `> 25 s`).
  5. Comando explícito `ABORT` do operador.
- **Comportamento em `FAILSAFE`:** zerar velocidades horizontais e yaw ($v_x = v_y = \omega_z = 0$) → estabilizar em *hover* → executar pouso vertical suave controlado no ponto atual (nunca tentar retorno automático cego em sala fechada).

---

## 6. Evidências e Logs Obrigatórios (P04, P05 e P06)

Cada execução (real ou simulada, armazenadas em pastas separadas `logs/real_flight/projeto1/` e `logs/simulation/projeto1/`) deverá gerar:
1. **Série temporal (`telemetry.csv`, $20\text{ Hz}$):** `timestamp_s`, `sim_time_scale`, `state`, `waypoint_id`, `x`, `y`, `z`, `x_ref`, `y_ref`, `z_ref`, `vx`, `vy`, `vz`, `speed_3d`, `yaw_deg`, `err_xy`, `err_z`, `in_hover_tol`, `hover_elapsed_s`, `hover_resets`, `battery_pct`, `is_flying`, `motors_on`.
2. **Log de eventos (`events.jsonl`):** transições de estado, `HOVER_TIMER_RESET` (com causa), início/fim de cada permanência de $60\text{ s}$, detecção de pouso e acionamento de `FAILSAFE`.
3. **Resumo quantitativo (`summary.json`):** erro máximo/RMS de altura, erro *cross-track* por aresta, erro de fechamento estimado, tempos contínuos obtidos em A/B/C/D, número de reinícios, velocidade vertical no toque e veredito `PASS/FAIL` frente aos critérios de P05.
