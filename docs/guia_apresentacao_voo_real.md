# Guia Passo a Passo da Apresentação em Voo Real (DJI Mini 4 Pro + RC-N2)

Guia enxuto para executar os **Projetos 1 e 2** no dia da banca com mínimo de ajustes manuais.

---

## Parte A — Fazer UMA ÚNICA VEZ antes do dia da apresentação

1. **Compilar e ativar o app Android (`dji_android_adapter/`):**
   - Criar `APP_KEY` em <https://developer.dji.com/> (Mobile SDK, Android, Package Name: `br.usp.psi3442.djibridge`).
   - Copiar `dji_android_adapter/local.properties.example` para `dji_android_adapter/local.properties` e colar `dji.appKey=<SUA_CHAVE>`.
   - Compilar no Android Studio (JDK 17) e instalar no celular Android físico `arm64-v8a`.
   - Abrir o app **1 vez com internet** até exibir `MSDK v5 registrado : SIM`.

2. **Validar e salvar os eixos do Mini 4 Pro (1 única vez):**
   - Ligar RC-N2 (chave em **`N`**) + Mini 4 Pro + conectar cabo USB-C no celular (DJI Fly **fechado**).
   - Conectar o notebook no **Hotspot Wi-Fi do celular** e rodar:
     ```bash
     python -m src.adapters.dji_bridge.bench_axis_check --host <IP_DO_CELULAR> --allow-flight --save-axes
     ```
   - Confirmar se `+X` foi para frente, `+Y` para esquerda, `+Z` para cima e `+Yaw` anti-horário. Se algum eixo inverteu, repetir com as flags corretas (`--swap-pitch-roll`, `--forward-sign -1`, `--lateral-sign 1`, `--yaw-sign 1`) e `--save-axes`.
   - **Pronto!** A configuração fica salva em `config/dji_hardware_calibration.json` e será carregada **automaticamente** nos comandos dos Projetos 1 e 2.

---

## Parte B — Na hora da apresentação (5 minutos antes de voar)

### 1. Ligar tudo na ordem certa (1 minuto)
1. No celular Android: **Forçar parada do DJI Fly** e ligar o **Roteador Wi-Fi (Hotspot)**.
2. Conectar o **notebook** no Hotspot do celular.
3. Ligar o **DJI RC-N2** com a chave em **`N` (Normal)**.
4. Ligar o **DJI Mini 4 Pro** sobre o ponto `A` marcado com fita crepe no piso bem iluminado.
5. Conectar o cabo **USB-C** do RC-N2 no celular e abrir o app **PSI3442 DJI Bridge (RC-N2)**.
6. Conferir na tela do celular:
   - `MSDK v5 registrado : SIM`
   - `Controle RC-N2 USB : CONECTADO`
   - `Mini 4 Pro enlace  : CONECTADO`
   - Anotar o IP em azul (`ws://<IP>:8765`).

### 2. Pré-voo automático + auto-calibração HSV na luz da sala (~30 segundos, sem ligar motores)
- Se quiser apenas validar tudo (RC-N2, bateria, câmera) e atualizar o IP salvo:
  ```bash
  python -m src.projects.projeto2_baloes.quick_preflight --host <IP>
  ```
- **Recomendado se a iluminação da sala for diferente** (calibra a cor real das bexigas em 15 s e salva automaticamente):
  ```bash
  python -m src.projects.projeto2_baloes.quick_preflight --host <IP> --calibrate-colors red yellow
  ```
  *(Basta segurar cada bexiga na frente da câmera do drone quando pedido e apertar Enter. Se a banca usar outra cor, ex. azul, passe `--calibrate-colors blue`.)*

### 3. Executar Projeto 1 — Quadrado `1,50 m` a `1,80 m` (`4 × 60 s`)
```bash
python -m src.projects.projeto1_familiarizacao.run_square_mission --mode dji
```
*(O IP e os eixos já são carregados automaticamente! Logs salvos em `logs/real_flight/projeto1/`.)*

### 4. Executar Projeto 2 — Balões (`0 < d ≤ 0,05 m` por `≥ 60 s`)
- Posicionar a câmera/celular lateral + régua para registro independente dos `5 cm` (`R04`/`R05`).
- Rodar:
  ```bash
  python -m src.projects.projeto2_baloes.run_balloon_mission --mode dji
  ```
- Abrir no navegador do notebook **`http://127.0.0.1:8080`** para a banca acompanhar ao vivo (estado, alvo, distância ± incerteza, barra dos `60 s` e eventos).
- **Atalhos de emergência na hora (sem editar JSON):**
  - Se a banca pedir **outra cor-alvo** na hora: adicione `--target-colors blue` (ou `red`, `yellow`, `green`).
  - O **diâmetro real da bexiga é estimado automaticamente em voo** por paralaxe ativa (`--auto-diameter` já vem ligado por padrão no modo `dji`). Se quiser fixar um diâmetro medido manualmente, adicione `--balloon-diameter 0.22 --no-auto-diameter`.

---

## Parte C — Parada de Emergência (3 camadas independentes)

1. **Piloto no RC-N2 (instantâneo):** mexer nos sticks ou mudar a chave `N → S/C`.
2. **Tela do celular:** tocar em **HOVER IMEDIATO** ou **POUSO LOCAL**.
3. **Notebook:** apertar `Ctrl+C` (aciona `FAILSAFE` com pouso vertical suave local; sem RTH por GNSS).
