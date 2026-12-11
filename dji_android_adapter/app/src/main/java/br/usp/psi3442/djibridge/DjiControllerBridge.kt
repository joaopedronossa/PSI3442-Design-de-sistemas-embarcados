package br.usp.psi3442.djibridge

import android.content.Context
import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import android.os.SystemClock
import android.util.Base64
import dji.open.pilot.client.manager.ServerState
import dji.sdk.keyvalue.key.BatteryKey
import dji.sdk.keyvalue.key.FlightControllerKey
import dji.sdk.keyvalue.key.KeyTools
import dji.sdk.keyvalue.key.RemoteControllerKey
import dji.sdk.keyvalue.value.common.ComponentIndexType
import dji.sdk.keyvalue.value.common.EmptyMsg
import dji.sdk.keyvalue.value.flightcontroller.FlightCoordinateSystem
import dji.sdk.keyvalue.value.flightcontroller.RollPitchControlMode
import dji.sdk.keyvalue.value.flightcontroller.VerticalControlMode
import dji.sdk.keyvalue.value.flightcontroller.VirtualStickFlightControlParam
import dji.sdk.keyvalue.value.flightcontroller.YawControlMode
import dji.v5.common.callback.CommonCallbacks
import dji.v5.common.error.IDJIError
import dji.v5.common.register.DJISDKInitEvent
import dji.v5.manager.KeyManager
import dji.v5.manager.SDKManager
import dji.v5.manager.aircraft.virtualstick.VirtualStickManager
import dji.v5.manager.datacenter.MediaDataCenter
import dji.v5.manager.interfaces.ICameraStreamManager
import dji.v5.manager.interfaces.SDKManagerCallback
import org.json.JSONObject
import java.io.ByteArrayOutputStream
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

/**
 * Núcleo de integração com o DJI Mobile SDK v5 para DJI Mini 4 Pro + RC-N2 / RC-N3.
 *
 * Responsabilidades (SysML Nível n — Mod_DjiAndroidAdapterKotlin):
 * - Inicialização/registro do SDKManager e monitoramento do enlace USB com RC-N2.
 * - Aquisição de telemetria indoor via KeyManager (ultrassom em decímetros, barômetro,
 *   velocidade NED -> BODY FLU, atitude yaw CW -> CCW, bateria, estado de voo).
 * - Envio contínuo a 20 Hz de VirtualStickFlightControlParam em modo VELOCITY + BODY.
 * - Watchdog independente de segurança:
 *     * > 0,35 s sem pacote do Python em voo -> zera Virtual Stick (hover imediato)
 *     * > 2,00 s sem pacote do Python em voo -> aciona pouso vertical local (sem GNSS RTH)
 * - Captura opcional de quadros da câmera via ICameraStreamManager (Projeto 2).
 */
class DjiControllerBridge(
    private val appContext: Context,
    private val onLog: (String) -> Unit,
    private val onTelemetryReady: (TelemetrySnapshot) -> Unit,
    private val onCameraFrameReady: (String) -> Unit
) {
    companion object {
        private const val LOOP_PERIOD_MS = 50L           // 20 Hz
        private const val WATCHDOG_HOVER_MS = 350L       // 0,35 s -> hover imediato
        private const val WATCHDOG_LAND_MS = 2000L       // 2,00 s -> pouso local sem GNSS RTH
        private const val HARD_MAX_VEL_XY_MPS = 0.60
        private const val HARD_MAX_VEL_Z_MPS = 0.50
        private const val HARD_MAX_YAW_DEGPS = 30.0
    }

    private val startElapsedMs = SystemClock.elapsedRealtime()
    private val scheduler: ScheduledExecutorService = Executors.newSingleThreadScheduledExecutor()

    private val sdkRegistered = AtomicBoolean(false)
    private val productConnected = AtomicBoolean(false)
    private val rcConnected = AtomicBoolean(false)
    private val fcConnected = AtomicBoolean(false)
    private val virtualStickEnabled = AtomicBoolean(false)
    private val keysRegistered = AtomicBoolean(false)
    private val pythonConnected = AtomicBoolean(false)
    private val autoLandingActive = AtomicBoolean(false)

    // Estado de telemetria mais recente (atualizado pelos callbacks do KeyManager)
    @Volatile private var isFlying: Boolean = false
    @Volatile private var motorsOn: Boolean = false
    @Volatile private var ultrasonicHeightM: Double? = null
    @Volatile private var baroAltitudeM: Double = 0.0
    @Volatile private var velNorthMps: Double = 0.0
    @Volatile private var velEastMps: Double = 0.0
    @Volatile private var velDownMps: Double = 0.0
    @Volatile private var yawNedDeg: Double = 0.0
    @Volatile private var batteryPct: Double = 0.0
    @Volatile private var flightModeStr: String = "DISCONNECTED"

    // Estado do controle Virtual Stick e do watchdog independente
    private val axisMappingRef = AtomicReference(AxisMapping())
    private val targetVelocityRef = AtomicReference(VelocityCmd())
    private val watchdogStateRef = AtomicReference(WatchdogState.IDLE)
    private val lastPythonRxMs = AtomicLong(0L)

    // Stream de câmera sob demanda para o Projeto 2 (ICameraStreamManager)
    private val cameraStreamEnabled = AtomicBoolean(false)
    @Volatile private var cameraMinIntervalMs: Long = 67L // ~15 fps
    @Volatile private var cameraJpegQuality: Int = 70
    private val lastCameraSentMs = AtomicLong(0L)

    private val cameraFrameListener = ICameraStreamManager.CameraFrameListener {
            frameData, _, _, width, height, format ->
        if (!cameraStreamEnabled.get() || !pythonConnected.get()) return@CameraFrameListener
        if (format != ICameraStreamManager.FrameFormat.NV21) return@CameraFrameListener

        val nowMs = SystemClock.elapsedRealtime()
        val prevMs = lastCameraSentMs.get()
        if (nowMs - prevMs < cameraMinIntervalMs) return@CameraFrameListener
        if (!lastCameraSentMs.compareAndSet(prevMs, nowMs)) return@CameraFrameListener

        try {
            val yuv = YuvImage(frameData, ImageFormat.NV21, width, height, null)
            val baos = ByteArrayOutputStream()
            yuv.compressToJpeg(Rect(0, 0, width, height), cameraJpegQuality, baos)
            val b64 = Base64.encodeToString(baos.toByteArray(), Base64.NO_WRAP)

            val payload = JSONObject().apply {
                put("type", "camera_frame")
                put("timestamp_s", elapsedSeconds())
                put("width", width)
                put("height", height)
                put("format", "JPEG_BASE64")
                put("data_b64", b64)
            }
            onCameraFrameReady(payload.toString())
        } catch (ex: Exception) {
            onLog("Erro ao codificar quadro da câmera: ${ex.message}")
        }
    }

    fun start() {
        onLog("Inicializando DJI Mobile SDK v5 (alvo: Mini 4 Pro + RC-N2/RC-N3)...")
        SDKManager.getInstance().init(appContext, object : SDKManagerCallback {
            override fun onInitProcess(event: DJISDKInitEvent?, totalProcess: Int) {
                onLog("MSDK init: ${event?.name ?: "?"} ($totalProcess%)")
                if (event == DJISDKInitEvent.INITIALIZE_COMPLETE) {
                    SDKManager.getInstance().registerApp()
                }
            }

            override fun onRegisterSuccess() {
                sdkRegistered.set(true)
                onLog("MSDK v5 registrado com sucesso.")
                registerTelemetryListeners()
            }

            override fun onRegisterFailure(error: IDJIError?) {
                sdkRegistered.set(false)
                onLog("Falha no registro MSDK v5: ${error?.errorCode()} - ${error?.description()}")
            }

            override fun onProductConnect(productId: Int) {
                productConnected.set(true)
                onLog("Produto DJI conectado (productId=$productId).")
                registerTelemetryListeners()
            }

            override fun onProductDisconnect(productId: Int) {
                productConnected.set(false)
                fcConnected.set(false)
                virtualStickEnabled.set(false)
                flightModeStr = "DISCONNECTED"
                onLog("Produto DJI desconectado (productId=$productId).")
            }

            override fun onProductChanged(productId: Int) {
                onLog("Produto DJI alterado (productId=$productId).")
            }

            override fun onDatabaseDownloadProgress(current: Long, total: Long) {
                // Opcional: banco FlySafe offline
            }

            override fun onRemoteServerStateUpdated(serverState: ServerState?) {
                // Aplicável apenas em modo plugin DJI Pilot; não usado com RC-N2 standalone
            }

            override fun onRemoteServerCompatibleError(error: IDJIError?) {
                // Aplicável apenas em modo plugin DJI Pilot; não usado com RC-N2 standalone
            }
        })

        // Loop fixo de 20 Hz: watchdog + Virtual Stick + publicação de telemetria
        scheduler.scheduleAtFixedRate(
            { tick20Hz() },
            LOOP_PERIOD_MS,
            LOOP_PERIOD_MS,
            TimeUnit.MILLISECONDS
        )
    }

    fun stop() {
        onLog("Encerrando DjiControllerBridge...")
        setCameraStream(enabled = false, targetFps = 15, jpegQuality = 70)
        stopHover()
        disableVirtualStick()
        scheduler.shutdownNow()
        if (keysRegistered.getAndSet(false)) {
            KeyManager.getInstance().cancelListen(this)
        }
    }

    fun onPythonClientConnected() {
        pythonConnected.set(true)
        lastPythonRxMs.set(SystemClock.elapsedRealtime())
        watchdogStateRef.set(WatchdogState.ACTIVE)
        onLog("Cliente Python conectado via WebSocket.")
    }

    fun onPythonClientDisconnected() {
        pythonConnected.set(false)
        onLog("Cliente Python desconectado — watchdog local assume proteção em voo.")
    }

    fun recordPythonHeartbeat() {
        lastPythonRxMs.set(SystemClock.elapsedRealtime())
        if (watchdogStateRef.get() == WatchdogState.WATCHDOG_HOVER) {
            watchdogStateRef.set(WatchdogState.ACTIVE)
        }
    }

    fun updateAxisMapping(mapping: AxisMapping) {
        axisMappingRef.set(mapping)
        onLog(
            "AxisMapping atualizado: fwd=${mapping.forwardSign}, lat=${mapping.lateralSign}, " +
                "vert=${mapping.verticalSign}, yaw=${mapping.yawSign}, swap=${mapping.swapPitchRoll}"
        )
    }

    fun takeoff(onResult: (Boolean, String) -> Unit) {
        recordPythonHeartbeat()
        autoLandingActive.set(false)
        targetVelocityRef.set(VelocityCmd())

        if (!productConnected.get()) {
            onResult(false, "Aeronave não conectada ao RC-N2.")
            return
        }

        val takeoffKey = KeyTools.createKey(FlightControllerKey.KeyStartTakeoff)
        KeyManager.getInstance().performAction(
            takeoffKey,
            object : CommonCallbacks.CompletionCallbackWithParam<EmptyMsg> {
                override fun onSuccess(t: EmptyMsg?) {
                    onLog("KeyStartTakeoff aceito pela aeronave. Habilitando Virtual Stick...")
                    enableVirtualStick { vsOk, vsMsg ->
                        onResult(vsOk, if (vsOk) "takeoff_and_virtual_stick_ok" else "takeoff_ok_vs_err:$vsMsg")
                    }
                }

                override fun onFailure(error: IDJIError) {
                    val msg = "KeyStartTakeoff falhou: ${error.errorCode()} - ${error.description()}"
                    onLog(msg)
                    onResult(false, msg)
                }
            }
        )
    }

    fun land(onResult: (Boolean, String) -> Unit) {
        recordPythonHeartbeat()
        triggerLocalAutoLanding("PYTHON_LAND", onResult)
    }

    fun applyVelocity(cmd: VelocityCmd) {
        recordPythonHeartbeat()
        if (autoLandingActive.get()) return

        // Garante Virtual Stick ativo caso o drone já esteja no ar
        if (isFlying && !virtualStickEnabled.get()) {
            enableVirtualStick { _, _ -> }
        }

        // Saturação física de segurança (defesa em profundidade no Android)
        var vx = cmd.vxBodyMps
        var vy = cmd.vyBodyMps
        val speedXy = hypot(vx, vy)
        if (speedXy > HARD_MAX_VEL_XY_MPS && speedXy > 1e-6) {
            val scale = HARD_MAX_VEL_XY_MPS / speedXy
            vx *= scale
            vy *= scale
        }
        val safeCmd = VelocityCmd(
            vxBodyMps = vx,
            vyBodyMps = vy,
            vzUpMps = cmd.vzUpMps.coerceIn(-HARD_MAX_VEL_Z_MPS, HARD_MAX_VEL_Z_MPS),
            yawRateDegps = cmd.yawRateDegps.coerceIn(-HARD_MAX_YAW_DEGPS, HARD_MAX_YAW_DEGPS)
        )
        targetVelocityRef.set(safeCmd)
    }

    fun stopHover() {
        targetVelocityRef.set(VelocityCmd(0.0, 0.0, 0.0, 0.0))
        if (virtualStickEnabled.get()) {
            sendVirtualStickPacket(VelocityCmd(0.0, 0.0, 0.0, 0.0))
        }
    }

    fun emergencyLocalLanding(reason: String) {
        onLog("EMERGÊNCIA [$reason]: zerando Virtual Stick e acionando pouso vertical local.")
        watchdogStateRef.set(WatchdogState.EMERGENCY_LANDING)
        triggerLocalAutoLanding(reason) { _, _ -> }
    }

    fun setCameraStream(enabled: Boolean, targetFps: Int, jpegQuality: Int) {
        val manager = MediaDataCenter.getInstance().cameraStreamManager ?: return
        cameraMinIntervalMs = (1000L / targetFps.coerceIn(1, 30))
        cameraJpegQuality = jpegQuality.coerceIn(30, 95)

        val wasEnabled = cameraStreamEnabled.getAndSet(enabled)
        if (enabled && !wasEnabled) {
            manager.addFrameListener(
                ComponentIndexType.LEFT_OR_MAIN,
                ICameraStreamManager.FrameFormat.NV21,
                cameraFrameListener
            )
            onLog("Stream de câmera ICameraStreamManager ativado (${targetFps} fps, q=$cameraJpegQuality).")
        } else if (!enabled && wasEnabled) {
            manager.removeFrameListener(cameraFrameListener)
            onLog("Stream de câmera ICameraStreamManager desativado.")
        }
    }

    fun latestSnapshot(): TelemetrySnapshot = buildSnapshot()

    private fun registerTelemetryListeners() {
        if (!keysRegistered.compareAndSet(false, true)) return
        val km = KeyManager.getInstance()

        km.listen(KeyTools.createKey(RemoteControllerKey.KeyConnection), this) { _, newVal ->
            rcConnected.set(newVal == true)
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyConnection), this) { _, newVal ->
            fcConnected.set(newVal == true)
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyIsFlying), this) { _, newVal ->
            val flying = newVal == true
            isFlying = flying
            if (!flying) {
                autoLandingActive.set(false)
            }
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyAreMotorsOn), this) { _, newVal ->
            motorsOn = newVal == true
        }
        // KeyUltrasonicHeight retorna Int em decímetros (1 dm = 0,1 m); faixa útil 0,30..12,0 m
        km.listen(KeyTools.createKey(FlightControllerKey.KeyUltrasonicHeight), this) { _, newVal ->
            val meters = newVal?.let { it * 0.1 }
            ultrasonicHeightM = if (meters != null && meters in 0.30..12.0) meters else null
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyAltitude), this) { _, newVal ->
            if (newVal != null) baroAltitudeM = newVal
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyAircraftVelocity), this) { _, newVal ->
            if (newVal != null) {
                velNorthMps = newVal.x
                velEastMps = newVal.y
                velDownMps = newVal.z
            }
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyAircraftAttitude), this) { _, newVal ->
            if (newVal != null) {
                yawNedDeg = newVal.yaw
            }
        }
        km.listen(KeyTools.createKey(FlightControllerKey.KeyFlightMode), this) { _, newVal ->
            flightModeStr = newVal?.name ?: "UNKNOWN"
        }
        km.listen(KeyTools.createKey(BatteryKey.KeyChargeRemainingInPercent), this) { _, newVal ->
            if (newVal != null) batteryPct = newVal.toDouble()
        }
        onLog("Listeners do KeyManager registrados (RC-N2 + Mini 4 Pro).")
    }

    private fun enableVirtualStick(onResult: (Boolean, String) -> Unit) {
        val vsManager = VirtualStickManager.getInstance()
        vsManager.enableVirtualStick(object : CommonCallbacks.CompletionCallback {
            override fun onSuccess() {
                vsManager.setVirtualStickAdvancedModeEnabled(true)
                virtualStickEnabled.set(true)
                onLog("Virtual Stick (modo avançado) habilitado.")
                onResult(true, "enabled")
            }

            override fun onFailure(error: IDJIError) {
                virtualStickEnabled.set(false)
                val msg = "${error.errorCode()} - ${error.description()}"
                onLog("Falha ao habilitar Virtual Stick: $msg")
                onResult(false, msg)
            }
        })
    }

    private fun disableVirtualStick() {
        if (!virtualStickEnabled.getAndSet(false)) return
        VirtualStickManager.getInstance().disableVirtualStick(object : CommonCallbacks.CompletionCallback {
            override fun onSuccess() {
                onLog("Virtual Stick desabilitado.")
            }

            override fun onFailure(error: IDJIError) {
                onLog("Aviso ao desabilitar Virtual Stick: ${error.description()}")
            }
        })
    }

    private fun triggerLocalAutoLanding(reason: String, onResult: (Boolean, String) -> Unit) {
        autoLandingActive.set(true)
        targetVelocityRef.set(VelocityCmd(0.0, 0.0, 0.0, 0.0))
        if (virtualStickEnabled.get()) {
            sendVirtualStickPacket(VelocityCmd(0.0, 0.0, 0.0, 0.0))
        }
        disableVirtualStick()

        val landKey = KeyTools.createKey(FlightControllerKey.KeyStartAutoLanding)
        KeyManager.getInstance().performAction(
            landKey,
            object : CommonCallbacks.CompletionCallbackWithParam<EmptyMsg> {
                override fun onSuccess(t: EmptyMsg?) {
                    onLog("Pouso vertical local iniciado ($reason).")
                    onResult(true, "landing_started")
                }

                override fun onFailure(error: IDJIError) {
                    val msg = "KeyStartAutoLanding falhou ($reason): ${error.errorCode()} - ${error.description()}"
                    onLog(msg)
                    onResult(false, msg)
                }
            }
        )
    }

    private fun tick20Hz() {
        val nowMs = SystemClock.elapsedRealtime()
        val lastRx = lastPythonRxMs.get()

        // 1. Watchdog independente de perda de enlace Python <-> Android
        if (isFlying && !autoLandingActive.get() && lastRx > 0L) {
            val silenceMs = nowMs - lastRx
            if (silenceMs >= WATCHDOG_LAND_MS) {
                if (watchdogStateRef.get() != WatchdogState.WATCHDOG_LANDING) {
                    watchdogStateRef.set(WatchdogState.WATCHDOG_LANDING)
                    onLog("WATCHDOG (>2,0 s sem Python): acionando pouso vertical local indoor!")
                    triggerLocalAutoLanding("WATCHDOG_LINK_LOSS_2S") { _, _ -> }
                }
            } else if (silenceMs >= WATCHDOG_HOVER_MS) {
                if (watchdogStateRef.get() != WatchdogState.WATCHDOG_HOVER) {
                    watchdogStateRef.set(WatchdogState.WATCHDOG_HOVER)
                    onLog("WATCHDOG (>0,35 s sem Python): zerando Virtual Stick (hover imediato).")
                }
                targetVelocityRef.set(VelocityCmd(0.0, 0.0, 0.0, 0.0))
            }
        }

        // 2. Reenvia continuamente o comando Virtual Stick a 20 Hz quando ativo
        if (isFlying && virtualStickEnabled.get() && !autoLandingActive.get()) {
            sendVirtualStickPacket(targetVelocityRef.get())
        }

        // 3. Publica telemetria consolidada (20 Hz)
        onTelemetryReady(buildSnapshot())
    }

    private fun sendVirtualStickPacket(cmd: VelocityCmd) {
        val map = axisMappingRef.get()
        val fwdVal = map.forwardSign * cmd.vxBodyMps
        val latVal = map.lateralSign * cmd.vyBodyMps

        val param = VirtualStickFlightControlParam().apply {
            rollPitchCoordinateSystem = FlightCoordinateSystem.BODY
            rollPitchControlMode = RollPitchControlMode.VELOCITY
            verticalControlMode = VerticalControlMode.VELOCITY
            yawControlMode = YawControlMode.ANGULAR_VELOCITY
            pitch = if (map.swapPitchRoll) latVal else fwdVal
            roll = if (map.swapPitchRoll) fwdVal else latVal
            verticalThrottle = map.verticalSign * cmd.vzUpMps
            yaw = map.yawSign * cmd.yawRateDegps
        }
        VirtualStickManager.getInstance().sendVirtualStickAdvancedParam(param)
    }

    private fun buildSnapshot(): TelemetrySnapshot {
        // Conversão NED (MSDK v5) -> BODY FLU (Python):
        //   yaw_ned aumenta no sentido horário (CW) a partir do Norte.
        //   yaw_enu_ccw = -yaw_ned
        //   vx_body (frente)   =  vN * cos(yaw_ned) + vE * sin(yaw_ned)
        //   vy_body (esquerda) =  vN * sin(yaw_ned) - vE * cos(yaw_ned)
        //   vz_up   (cima)     = -vD
        val yawRad = Math.toRadians(yawNedDeg)
        val c = cos(yawRad)
        val s = sin(yawRad)
        val vxBody = velNorthMps * c + velEastMps * s
        val vyBody = velNorthMps * s - velEastMps * c
        val vzUp = -velDownMps
        val yawCcw = wrapAngleDeg(-yawNedDeg)

        val linkOk = productConnected.get() && fcConnected.get()
        val vpsOk = linkOk && (ultrasonicHeightM != null || !isFlying)

        return TelemetrySnapshot(
            timestampS = elapsedSeconds(),
            linkOk = linkOk,
            sdkRegistered = sdkRegistered.get(),
            productConnected = productConnected.get(),
            rcConnected = rcConnected.get(),
            virtualStickEnabled = virtualStickEnabled.get(),
            watchdogState = watchdogStateRef.get(),
            isFlying = isFlying,
            motorsOn = motorsOn,
            vpsOk = vpsOk,
            ultrasonicHeightM = ultrasonicHeightM,
            baroRelativeAltitudeM = baroAltitudeM,
            vxBodyMps = vxBody,
            vyBodyMps = vyBody,
            vzUpMps = vzUp,
            yawDeg = yawCcw,
            batteryPct = batteryPct,
            flightMode = flightModeStr
        )
    }

    private fun elapsedSeconds(): Double =
        (SystemClock.elapsedRealtime() - startElapsedMs) / 1000.0

    private fun wrapAngleDeg(angle: Double): Double =
        (((angle + 180.0) % 360.0) + 360.0) % 360.0 - 180.0
}
