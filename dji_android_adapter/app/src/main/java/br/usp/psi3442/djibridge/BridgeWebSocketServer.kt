package br.usp.psi3442.djibridge

import org.java_websocket.WebSocket
import org.java_websocket.handshake.ClientHandshake
import org.java_websocket.server.WebSocketServer
import org.json.JSONObject
import java.net.InetSocketAddress
import java.util.concurrent.atomic.AtomicReference

/**
 * Servidor WebSocket RFC 6455 embarcado no app Android (porta padrão 8765).
 * Implementa o contrato JSON de `InterfacePythonAndroid` com cliente único ativo.
 */
class BridgeWebSocketServer(
    port: Int,
    private val controller: DjiControllerBridge,
    private val authToken: String = "",
    private val onLog: (String) -> Unit
) : WebSocketServer(InetSocketAddress(port)) {

    private val activeClient = AtomicReference<WebSocket?>(null)

    init {
        isReuseAddr = true
        connectionLostTimeout = 10
    }

    val isClientConnected: Boolean
        get() = activeClient.get()?.isOpen == true

    override fun onStart() {
        onLog("Servidor WebSocket escutando na porta $port.")
    }

    override fun onOpen(conn: WebSocket, handshake: ClientHandshake) {
        val prev = activeClient.getAndSet(conn)
        if (prev != null && prev != conn && prev.isOpen) {
            prev.close(1000, "Substituído por nova conexão")
        }
        controller.onPythonClientConnected()
        onLog("Conexão WebSocket aberta de ${conn.remoteSocketAddress}.")
    }

    override fun onClose(conn: WebSocket, code: Int, reason: String, remote: Boolean) {
        if (activeClient.compareAndSet(conn, null)) {
            controller.onPythonClientDisconnected()
        }
        onLog("Conexão WebSocket fechada (code=$code, reason=$reason).")
    }

    override fun onError(conn: WebSocket?, ex: Exception) {
        onLog("Erro WebSocket: ${ex.message}")
    }

    override fun onMessage(conn: WebSocket, message: String) {
        if (conn != activeClient.get()) return
        val json = try {
            JSONObject(message)
        } catch (ex: Exception) {
            sendError(conn, "INVALID_JSON", ex.message ?: "JSON malformado")
            return
        }

        val type = json.optString("type", "")
        val seq = json.optInt("seq", 0)

        when (type) {
            "hello" -> {
                val token = json.optString("auth_token", "")
                if (authToken.isNotEmpty() && token != authToken) {
                    sendError(conn, "UNAUTHORIZED", "Token inválido")
                    conn.close(4001, "Unauthorized")
                    return
                }
                controller.recordPythonHeartbeat()
                controller.updateAxisMapping(AxisMapping.fromJson(json.optJSONObject("axis_mapping")))
                sendAck(conn, seq, type, true, "hello_ack")
            }

            "heartbeat" -> {
                controller.recordPythonHeartbeat()
            }

            "takeoff" -> {
                controller.takeoff { ok, msg ->
                    sendAck(conn, seq, type, ok, msg)
                }
            }

            "land" -> {
                controller.land { ok, msg ->
                    sendAck(conn, seq, type, ok, msg)
                }
            }

            "stop_hover" -> {
                controller.recordPythonHeartbeat()
                controller.stopHover()
                sendAck(conn, seq, type, true, "hover_zeroed")
            }

            "emergency_stop" -> {
                val reason = json.optString("reason", "PYTHON_EMERGENCY_STOP")
                controller.emergencyLocalLanding(reason)
                sendAck(conn, seq, type, true, "emergency_landing")
            }

            "velocity" -> {
                val cmd = VelocityCmd(
                    vxBodyMps = json.optDouble("vx_body_mps", 0.0),
                    vyBodyMps = json.optDouble("vy_body_mps", 0.0),
                    vzUpMps = json.optDouble("vz_up_mps", 0.0),
                    yawRateDegps = json.optDouble("yaw_rate_degps", 0.0)
                )
                controller.applyVelocity(cmd)
            }

            "set_camera_stream" -> {
                controller.recordPythonHeartbeat()
                val enabled = json.optBoolean("enabled", false)
                val fps = json.optInt("target_fps", 15)
                val quality = json.optInt("jpeg_quality", 70)
                controller.setCameraStream(enabled, fps, quality)
                sendAck(conn, seq, type, true, "camera_stream_updated")
            }

            else -> {
                sendError(conn, "UNKNOWN_CMD", "Comando desconhecido: $type")
            }
        }
    }

    fun publishTelemetry(snapshot: TelemetrySnapshot) {
        val client = activeClient.get() ?: return
        if (!client.isOpen) return
        try {
            client.send(snapshot.toJsonString())
        } catch (_: Exception) {
            // Conexão será encerrada e detectada pelo watchdog
        }
    }

    fun publishCameraFrame(jsonPayload: String) {
        val client = activeClient.get() ?: return
        if (!client.isOpen) return
        try {
            client.send(jsonPayload)
        } catch (_: Exception) {
            // Descarta quadro se buffer estiver congestionado
        }
    }

    private fun sendAck(conn: WebSocket, seq: Int, cmdType: String, ok: Boolean, message: String) {
        if (!conn.isOpen) return
        val ack = JSONObject().apply {
            put("type", "ack")
            put("seq", seq)
            put("cmd_type", cmdType)
            put("ok", ok)
            put("message", message)
        }
        try {
            conn.send(ack.toString())
        } catch (_: Exception) {
        }
    }

    private fun sendError(conn: WebSocket, code: String, message: String) {
        if (!conn.isOpen) return
        val err = JSONObject().apply {
            put("type", "error")
            put("code", code)
            put("message", message)
        }
        try {
            conn.send(err.toString())
        } catch (_: Exception) {
        }
    }
}
