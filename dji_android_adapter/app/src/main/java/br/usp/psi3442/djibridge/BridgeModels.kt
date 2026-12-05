package br.usp.psi3442.djibridge

import org.json.JSONObject

/**
 * Mapeamento configurável entre referencial BODY FLU (protocolo Python)
 * e os campos de VirtualStickFlightControlParam (DJI MSDK v5).
 */
data class AxisMapping(
    val forwardSign: Double = 1.0,
    val lateralSign: Double = -1.0,
    val verticalSign: Double = 1.0,
    val yawSign: Double = -1.0,
    val swapPitchRoll: Boolean = false
) {
    companion object {
        fun fromJson(obj: JSONObject?): AxisMapping {
            if (obj == null) return AxisMapping()
            return AxisMapping(
                forwardSign = obj.optDouble("forward_sign", 1.0),
                lateralSign = obj.optDouble("lateral_sign", -1.0),
                verticalSign = obj.optDouble("vertical_sign", 1.0),
                yawSign = obj.optDouble("yaw_sign", -1.0),
                swapPitchRoll = obj.optBoolean("swap_pitch_roll", false)
            )
        }
    }
}

/** Comando de velocidade no referencial BODY FLU recebido do Python. */
data class VelocityCmd(
    val vxBodyMps: Double = 0.0,
    val vyBodyMps: Double = 0.0,
    val vzUpMps: Double = 0.0,
    val yawRateDegps: Double = 0.0
)

enum class WatchdogState {
    IDLE,
    ACTIVE,
    WATCHDOG_HOVER,
    WATCHDOG_LANDING,
    EMERGENCY_LANDING
}

/** Fotografia imutável da telemetria publicada a 20 Hz para o Python. */
data class TelemetrySnapshot(
    val timestampS: Double,
    val linkOk: Boolean,
    val sdkRegistered: Boolean,
    val productConnected: Boolean,
    val rcConnected: Boolean,
    val virtualStickEnabled: Boolean,
    val watchdogState: WatchdogState,
    val isFlying: Boolean,
    val motorsOn: Boolean,
    val vpsOk: Boolean,
    val ultrasonicHeightM: Double?,
    val baroRelativeAltitudeM: Double,
    val vxBodyMps: Double,
    val vyBodyMps: Double,
    val vzUpMps: Double,
    val yawDeg: Double,
    val batteryPct: Double,
    val flightMode: String
) {
    fun toJsonString(): String {
        val obj = JSONObject()
        obj.put("type", "telemetry")
        obj.put("timestamp_s", timestampS)
        obj.put("link_ok", linkOk)
        obj.put("sdk_registered", sdkRegistered)
        obj.put("product_connected", productConnected)
        obj.put("rc_connected", rcConnected)
        obj.put("virtual_stick_enabled", virtualStickEnabled)
        obj.put("watchdog_state", watchdogState.name)
        obj.put("is_flying", isFlying)
        obj.put("motors_on", motorsOn)
        obj.put("vps_ok", vpsOk)
        if (ultrasonicHeightM != null) {
            obj.put("ultrasonic_height_m", ultrasonicHeightM)
        } else {
            obj.put("ultrasonic_height_m", JSONObject.NULL)
        }
        obj.put("baro_relative_altitude_m", baroRelativeAltitudeM)
        obj.put("vx_body_mps", vxBodyMps)
        obj.put("vy_body_mps", vyBodyMps)
        obj.put("vz_up_mps", vzUpMps)
        obj.put("yaw_deg", yawDeg)
        obj.put("battery_pct", batteryPct)
        obj.put("flight_mode", flightMode)
        return obj.toString()
    }
}
