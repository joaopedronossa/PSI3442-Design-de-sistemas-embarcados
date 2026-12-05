package br.usp.psi3442.djibridge

import android.Manifest
import android.content.pm.PackageManager
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.widget.Button
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import java.net.Inet4Address
import java.net.NetworkInterface
import java.text.SimpleDateFormat
import java.util.ArrayDeque
import java.util.Date
import java.util.Locale

/**
 * Tela principal de observabilidade e segurança do adaptador Android (RC-N2 + Mini 4 Pro).
 */
class MainActivity : AppCompatActivity() {

    companion object {
        private const val BRIDGE_PORT = 8765
        private const val REQ_PERMISSIONS = 1001
        private const val MAX_LOG_LINES = 18
    }

    private lateinit var tvEndpoint: TextView
    private lateinit var tvStatus: TextView
    private lateinit var tvTelemetry: TextView
    private lateinit var tvLogs: TextView

    private lateinit var djiBridge: DjiControllerBridge
    private lateinit var wsServer: BridgeWebSocketServer

    private val mainHandler = Handler(Looper.getMainLooper())
    private val logBuffer = ArrayDeque<String>()
    private val timeFmt = SimpleDateFormat("HH:mm:ss", Locale.US)

    private val uiRefreshTask = object : Runnable {
        override fun run() {
            refreshDashboard()
            mainHandler.postDelayed(this, 200L) // 5 Hz na UI
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        tvEndpoint = findViewById(R.id.tvEndpoint)
        tvStatus = findViewById(R.id.tvStatus)
        tvTelemetry = findViewById(R.id.tvTelemetry)
        tvLogs = findViewById(R.id.tvLogs)

        findViewById<Button>(R.id.btnEmergencyHover).setOnClickListener {
            appendLog("Botão UI: HOVER IMEDIATO acionado.")
            djiBridge.stopHover()
        }
        findViewById<Button>(R.id.btnEmergencyLand).setOnClickListener {
            appendLog("Botão UI: POUSO LOCAL DE EMERGÊNCIA acionado.")
            djiBridge.emergencyLocalLanding("ANDROID_UI_BUTTON")
        }

        requestMissingPermissions()

        djiBridge = DjiControllerBridge(
            appContext = applicationContext,
            onLog = { msg -> appendLog(msg) },
            onTelemetryReady = { snap ->
                if (::wsServer.isInitialized) {
                    wsServer.publishTelemetry(snap)
                }
            },
            onCameraFrameReady = { frameJson ->
                if (::wsServer.isInitialized) {
                    wsServer.publishCameraFrame(frameJson)
                }
            }
        )

        wsServer = BridgeWebSocketServer(
            port = BRIDGE_PORT,
            controller = djiBridge,
            onLog = { msg -> appendLog(msg) }
        )

        wsServer.start()
        djiBridge.start()
        mainHandler.post(uiRefreshTask)
    }

    override fun onDestroy() {
        mainHandler.removeCallbacks(uiRefreshTask)
        try {
            djiBridge.stop()
        } catch (_: Exception) {
        }
        try {
            wsServer.stop(500)
        } catch (_: Exception) {
        }
        super.onDestroy()
    }

    private fun refreshDashboard() {
        val ip = detectWifiIpv4() ?: "0.0.0.0"
        tvEndpoint.text = "WebSocket: ws://$ip:$BRIDGE_PORT"

        val snap = djiBridge.latestSnapshot()
        tvStatus.text = buildString {
            appendLine("MSDK v5 registrado : ${if (snap.sdkRegistered) "SIM" else "AGUARDANDO"}")
            appendLine("Controle RC-N2 USB : ${if (snap.rcConnected) "CONECTADO" else "DESCONECTADO"}")
            appendLine("Mini 4 Pro enlace  : ${if (snap.productConnected) "CONECTADO" else "DESCONECTADO"}")
            appendLine("Cliente Python     : ${if (wsServer.isClientConnected) "CONECTADO" else "AGUARDANDO"}")
            appendLine("Virtual Stick      : ${if (snap.virtualStickEnabled) "ATIVO (20 Hz)" else "INATIVO"}")
            append("Watchdog local     : ${snap.watchdogState.name}")
        }

        val ultraStr = snap.ultrasonicHeightM?.let { String.format(Locale.US, "%.2f m", it) } ?: "N/D (<0,30 m)"
        tvTelemetry.text = buildString {
            appendLine("Modo de voo        : ${snap.flightMode} | Voando=${snap.isFlying} | Motores=${snap.motorsOn}")
            appendLine("Altura ultrassom   : $ultraStr | Baro=${String.format(Locale.US, "%.2f m", snap.baroRelativeAltitudeM)}")
            appendLine(
                String.format(
                    Locale.US,
                    "Vel BODY (m/s)     : vx=%+.2f  vy=%+.2f  vz=%+.2f",
                    snap.vxBodyMps,
                    snap.vyBodyMps,
                    snap.vzUpMps
                )
            )
            append(
                String.format(
                    Locale.US,
                    "Yaw CCW=%+.1f°  |  Bateria=%.0f%%",
                    snap.yawDeg,
                    snap.batteryPct
                )
            )
        }
    }

    private fun appendLog(message: String) {
        val line = "[${timeFmt.format(Date())}] $message"
        mainHandler.post {
            logBuffer.addLast(line)
            while (logBuffer.size > MAX_LOG_LINES) {
                logBuffer.removeFirst()
            }
            tvLogs.text = logBuffer.joinToString("\n")
        }
    }

    private fun requestMissingPermissions() {
        val required = arrayOf(
            Manifest.permission.ACCESS_FINE_LOCATION,
            Manifest.permission.ACCESS_COARSE_LOCATION
        )
        val missing = required.filter {
            ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
        }
        if (missing.isNotEmpty()) {
            ActivityCompat.requestPermissions(this, missing.toTypedArray(), REQ_PERMISSIONS)
        }
    }

    private fun detectWifiIpv4(): String? {
        return try {
            val interfaces = NetworkInterface.getNetworkInterfaces() ?: return null
            for (nif in interfaces) {
                if (!nif.isUp || nif.isLoopback) continue
                for (addr in nif.inetAddresses) {
                    if (addr is Inet4Address && !addr.isLoopbackAddress) {
                        return addr.hostAddress
                    }
                }
            }
            null
        } catch (_: Exception) {
            null
        }
    }
}
