# Adaptador Android — DJI Mobile SDK v5 (`DJI Mini 4 Pro` + `DJI RC-N2 / RC-N3`)

Este módulo implementa a camada Android (`Mod_DjiAndroidAdapterKotlin`) descrita na Seção 6 do enunciado PSI3442 (v2.5) e nos modelos SysML 2.0 (`nivel1_arquitetura_funcional.sysml` e `nivel_n_implementacao.sysml`).

## 1. Caminho de Integração em Voo Real

```text
Aplicação de Missão Python (src/mission_core + src/adapters/dji_bridge)
   ↕  Wi-Fi local — WebSocket RFC 6455 JSON a 20 Hz + heartbeat ≤ 0,40 s
App Android arm64-v8a (dji_android_adapter — Kotlin + DJI MSDK v5.20.1)
   ↕  Cabo USB-C de dados (Android USB Accessory)
Controle Remoto DJI RC-N2 / RC-N3 (sem tela — override manual do piloto)
   ↕  Enlace de rádio proprietário DJI O4
Aeronave DJI Mini 4 Pro
```

> **Por que RC-N2 / RC-N3 (sem tela)?**  
> O **DJI RC 2** com tela embutida possui Android fechado e **não** suporta apps de terceiros com DJI Mobile SDK v5. O **DJI RC-N2** (ou **RC-N3**, suportado a partir do MSDK v5.17.0) atua como rádio-controle USB conectado a um celular Android físico `arm64-v8a`.

---

## 2. Versões e Dependências

| Item | Versão / Valor |
|---|---|
| DJI Mobile SDK v5 (`com.dji:dji-sdk-v5-aircraft`) | `5.20.1` |
| DJI Compile-only (`com.dji:dji-sdk-v5-aircraft-provided`) | `5.20.1` |
| Arquitetura suportada (`abiFilters`) | `arm64-v8a` (obrigatório MSDK v5) |
| Servidor WebSocket (`org.java-websocket:Java-WebSocket`) | `1.5.7` |
| Android `minSdk` / `compileSdk` / `targetSdk` | `24` / `34` / `34` |
| Kotlin / AGP / JDK | `1.9.24` / `8.5.2` / `JDK 17` |
| `applicationId` (para registro no DJI Developer Portal) | `br.usp.psi3442.djibridge` |

---

## 3. Correspondência entre Interfaces da Aplicação e APIs Oficiais DJI MSDK v5

| Contrato `DroneAdapter` (Python) | Mensagem WebSocket JSON | API Oficial DJI MSDK v5 (`DjiControllerBridge.kt`) |
|---|---|---|
| `connect()` | `hello` (`axis_mapping`) | `SDKManager.getInstance().init(...)` + `registerApp()` + `KeyManager.getInstance().listen(...)` |
| `takeoff()` | `takeoff` | `KeyManager.performAction(FlightControllerKey.KeyStartTakeoff)` + `VirtualStickManager.enableVirtualStick()` + `setVirtualStickAdvancedModeEnabled(true)` |
| `send_velocity(cmd)` | `velocity` (`vx_body_mps`, `vy_body_mps`, `vz_up_mps`, `yaw_rate_degps`) | `VirtualStickManager.sendVirtualStickAdvancedParam(VirtualStickFlightControlParam)` a 20 Hz (`BODY`, `VELOCITY`, `ANGULAR_VELOCITY`) |
| `stop_hover()` | `stop_hover` | `sendVirtualStickAdvancedParam` com `(0, 0, 0, 0)` |
| `land()` | `land` | `disableVirtualStick()` + `KeyManager.performAction(FlightControllerKey.KeyStartAutoLanding)` |
| `get_telemetry()` | `telemetry` (20 Hz) | `FlightControllerKey.KeyUltrasonicHeight` (dm → m), `KeyAltitude`, `KeyAircraftVelocity` (NED → BODY FLU), `KeyAircraftAttitude` (yaw CW → CCW), `KeyIsFlying`, `KeyAreMotorsOn`, `KeyFlightMode`, `BatteryKey.KeyChargeRemainingInPercent`, `RemoteControllerKey.KeyConnection` |
| `set_camera_stream()` *(P2)* | `set_camera_stream` → `camera_frame` | `MediaDataCenter.getInstance().cameraStreamManager.addFrameListener(LEFT_OR_MAIN, NV21, ...)` |

---

## 4. Instruções de Compilação e Instalação (Android Studio)

1. **Criar a `APP_KEY` no DJI Developer Portal:**
   - Acesse <https://developer.dji.com/> → *Developer Center* → *Apps* → *Create App*.
   - Escolha **Mobile SDK**, plataforma **Android**, e informe o Package Name exato:
     `br.usp.psi3442.djibridge`
   - Copie a chave gerada (`App Key`).

2. **Configurar `local.properties`:**
   - Copie [`local.properties.example`](local.properties.example) para `local.properties` nesta pasta (`dji_android_adapter/local.properties`).
   - Preencha `dji.appKey=<SUA_APP_KEY>` (e `sdk.dir` caso não abra pelo Android Studio).

3. **Compilar e instalar no celular Android `arm64-v8a`:**
   - Abra a pasta `dji_android_adapter/` no **Android Studio** (JDK 17).
   - Aguarde o *Gradle Sync* baixar `com.dji:dji-sdk-v5-aircraft:5.20.1`.
   - Conecte um celular Android físico `arm64-v8a` com *Depuração USB* habilitada e clique em **Run** (ou execute `./gradlew assembleDebug` e `adb install -r app/build/outputs/apk/debug/app-debug.apk`).
   - **Primeira abertura:** mantenha o celular conectado à internet na primeira vez para ativar a `APP_KEY` nos servidores da DJI (`MSDK v5 registrado: SIM`).

---

## 5. Procedimento de Bancada e Voo Real com o RC-N2

1. **Feche completamente o aplicativo DJI Fly** no celular (não pode disputar a interface `USB Accessory` nem a autoridade de `KeyStartTakeoff`).
2. Conecte o celular e o notebook na **mesma rede Wi-Fi local** (ou use o hotspot do próprio celular Android para menor latência).
3. Ligue o **DJI RC-N2** (chave de modo em **`N` — Normal**) e o **DJI Mini 4 Pro**.
4. Conecte o cabo USB-C superior do RC-N2 ao celular e aceite a permissão USB para o app **PSI3442 DJI Bridge (RC-N2)**.
5. Confira na tela do celular:
   - `MSDK v5 registrado: SIM`
   - `Controle RC-N2 USB: CONECTADO`
   - `Mini 4 Pro enlace: CONECTADO`
   - Anote o endereço exibido: `ws://<IP_DO_CELULAR>:8765`.
6. **Teste obrigatório de leitura de telemetria (sem voar):**
   ```bash
   python -m src.adapters.dji_bridge.bench_axis_check --host <IP_DO_CELULAR> --monitor-only
   ```
7. **Teste obrigatório de eixos a `0,10 m/s` (piloto com RC-N2 em mãos):**
   ```bash
   python -m src.adapters.dji_bridge.bench_axis_check --host <IP_DO_CELULAR> --allow-flight
   ```
   Se algum eixo se mover no sentido contrário ou trocado (`pitch`/`roll`), ajuste `--swap-pitch-roll`, `--forward-sign`, `--lateral-sign` ou `--yaw-sign` e anote a configuração validada.
8. **Execução do Projeto 1 em voo real:**
   ```bash
   python -m src.projects.projeto1_familiarizacao.run_square_mission --mode dji --host <IP_DO_CELULAR>
   ```

---

## 6. Latência e Perda de Comunicação (Segurança Indoor)

- **Latência da ponte Wi-Fi local:** comandos `velocity` e telemetria trafegam a `20 Hz` (`50 ms`) com `TCP_NODELAY` ativo.
- **Perda de enlace Python → Android (Watchdog independente no Android):**
  - Após **`0,35 s`** sem pacote do Python durante o voo: o Android muda para `WATCHDOG_HOVER` e zera imediatamente o `VirtualStickFlightControlParam` (freio/hover local).
  - Após **`2,00 s`** sem pacote do Python durante o voo: o Android muda para `WATCHDOG_LANDING`, desabilita o Virtual Stick e aciona `KeyStartAutoLanding` (pouso vertical suave local — **nunca** RTH por GNSS).
- **Perda de enlace Android → Python:** o `DjiBridgeAdapter` marca `link_ok = False` após `0,40 s` sem telemetria fresca, fazendo o `SquareMissionSupervisor` entrar em `FAILSAFE`.
- **Override humano:** a qualquer instante, o piloto no **RC-N2** pode mexer nos sticks físicos ou alternar a chave de modo de voo, assumindo controle manual imediato.
