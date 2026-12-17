package com.audiros.control

import android.app.Application
import android.os.Bundle
import android.os.SystemClock
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.DirectionsCar
import androidx.compose.material.icons.filled.Info
import androidx.compose.material.icons.filled.Lightbulb
import androidx.compose.material.icons.filled.Link
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.input.PasswordVisualTransformation
import androidx.compose.ui.unit.dp
import androidx.lifecycle.DefaultLifecycleObserver
import androidx.lifecycle.LifecycleOwner
import kotlinx.coroutines.*
import kotlinx.coroutines.asCoroutineDispatcher
import org.json.JSONObject
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.max

enum class ConnectionHealth { DISCONNECTED, CONNECTING, LIVE, STALE }
enum class LightRequestState { IDLE, PENDING, ACKNOWLEDGED, REJECTED, UNAVAILABLE }
data class SeriesSample(val values: List<Float>)
data class BackendLights(val mask: Int? = null, val lastResult: String? = null)
data class BackendCommand(
    val throttlePercent: Double? = null,
    val steeringPercent: Double? = null,
    val deadmanActive: Boolean? = null,
)
data class BackendLimits(
    val throttlePercent: Double? = null,
    val steeringPercent: Double? = null,
    val units: String? = null,
)
data class BackendSteering(
    val outputPercent: Double? = null,
    val angleEstimateDeg: Double? = null,
    val angleEstimateRad: Double? = null,
    val calibrationStatus: String? = null,
    val angleCommandsEnabled: Boolean = false,
    val ageS: Double? = null,
)
data class BackendSpeed(
    val vehicleMps: Double? = null,
    val leftMps: Double? = null,
    val rightMps: Double? = null,
)
internal data class DriveInput(
    val throttlePercent: Float = 0f,
    val steeringPercent: Float = 0f,
)
private const val STALE_TELEMETRY_MS = 2_500L

data class DashboardTelemetry(
    val throttleLocked: Boolean = true, val actuationState: String = "unavailable",
    val connection: Map<String, Boolean> = emptyMap(), val frequencies: Map<String, Double> = emptyMap(),
    val battery: Map<String, Double> = emptyMap(), val ultrasonic: Map<String, Double> = emptyMap(),
    val accel: List<Double> = emptyList(), val gyro: List<Double> = emptyList(), val wheel: Map<String, String> = emptyMap(),
    val diagnostics: List<String> = emptyList(), val cameraFront: String = "unavailable", val cameraRear: String = "unavailable", val lidar: String = "unavailable",
    val actuationReason: String? = null, val commandSource: String = "none", val batteryMonitoring: Map<String, String> = emptyMap(), val lights: BackendLights = BackendLights(),
    val command: BackendCommand = BackendCommand(), val systemMetrics: Map<String, String> = emptyMap(),
    val limits: BackendLimits = BackendLimits(), val steering: BackendSteering? = null,
    val telemetryAgeS: Map<String, Double?> = emptyMap(),
    val speed: BackendSpeed = BackendSpeed(),
) {
    companion object {
        private fun JSONObject.doubleMap(name: String): Map<String, Double> = optJSONObject(name)?.let { obj -> obj.keys().asSequence().associateWith { obj.optDouble(it) } } ?: emptyMap()
        private fun JSONObject.nullableDouble(name: String): Double? =
            if (has(name) && !isNull(name)) optDouble(name).takeIf { it.isFinite() } else null
        private fun JSONObject.nullableDoubleMap(name: String): Map<String, Double?> =
            optJSONObject(name)?.let { obj -> obj.keys().asSequence().associateWith { key -> obj.nullableDouble(key) } } ?: emptyMap()
        private fun JSONObject.boolMap(name: String): Map<String, Boolean> = optJSONObject(name)?.let { obj -> obj.keys().asSequence().associateWith { obj.optBoolean(it) } } ?: emptyMap()
        private fun flattenMetrics(obj: JSONObject, prefix: String = ""): Map<String, String> {
            val out = linkedMapOf<String, String>()
            obj.keys().forEach { key ->
                val label = if (prefix.isEmpty()) key else "$prefix.$key"
                when (val value = obj.opt(key)) {
                    is JSONObject -> out += flattenMetrics(value, label)
                    else -> out[label] = value?.toString() ?: "unavailable"
                }
            }
            return out
        }
        fun from(value: JSONObject): DashboardTelemetry {
            val imu = value.optJSONObject("imu") ?: JSONObject(); val wheelObj = value.optJSONObject("wheel") ?: JSONObject(); val lightsObj = value.optJSONObject("lights"); val commandObj = value.optJSONObject("command") ?: JSONObject(); val batteryMonitoringObj = value.optJSONObject("battery_monitoring") ?: JSONObject()
            val limitsObj = value.optJSONObject("limits") ?: JSONObject(); val steeringObj = value.optJSONObject("steering"); val speedObj = value.optJSONObject("speed_mps") ?: JSONObject()
            fun array(name: String) = imu.optJSONArray(name)?.let { values -> (0 until values.length()).map { values.optDouble(it) } } ?: emptyList()
            val diagnostics = value.optJSONArray("diagnostics")?.let { array -> (0 until array.length()).mapNotNull { array.optJSONObject(it)?.let { s -> "${s.optString("name")}: ${s.optString("message")}" } } } ?: emptyList()
            val metrics = value.optJSONObject("system")?.let(::flattenMetrics) ?: emptyMap()
            return DashboardTelemetry(
                throttleLocked = value.optBoolean("throttle_locked", true), actuationState = value.optString("actuation_state", "unavailable"),
                connection = value.boolMap("connection"), frequencies = value.doubleMap("frequency_hz"), battery = value.doubleMap("battery"), ultrasonic = value.doubleMap("ultrasonic_m"), accel = array("accel_mps2"), gyro = array("gyro_rps"),
                wheel = wheelObj.keys().asSequence().associateWith { wheelObj.opt(it)?.toString() ?: "null" }, diagnostics = diagnostics,
                cameraFront = value.optJSONObject("camera")?.optString("front", "unavailable") ?: "unavailable", cameraRear = value.optJSONObject("camera")?.optString("rear", "unavailable") ?: "unavailable", lidar = value.optString("lidar", "unavailable"),
                actuationReason = value.optString("actuation_reason").ifBlank { null }, commandSource = value.optString("command_source", "none"),
                batteryMonitoring = batteryMonitoringObj.keys().asSequence().associateWith { batteryMonitoringObj.optString(it, "unavailable") },
                lights = BackendLights(lightsObj?.takeIf { it.has("mask") && !it.isNull("mask") }?.optInt("mask"), lightsObj?.optString("last_result")?.ifBlank { null }),
                command = BackendCommand(
                    if (commandObj.has("throttle_percent")) commandObj.optDouble("throttle_percent") else null,
                    if (commandObj.has("steering_percent")) commandObj.optDouble("steering_percent") else null,
                    if (commandObj.has("deadman_active")) commandObj.optBoolean("deadman_active") else null,
                ),
                systemMetrics = metrics,
                limits = BackendLimits(
                    limitsObj.nullableDouble("throttle_percent"),
                    limitsObj.nullableDouble("steering_percent"),
                    limitsObj.optString("units").ifBlank { null },
                ),
                steering = steeringObj?.let {
                    BackendSteering(
                        outputPercent = it.nullableDouble("output_percent") ?: it.nullableDouble("output_raw_percent"),
                        angleEstimateDeg = it.nullableDouble("angle_est_deg"),
                        angleEstimateRad = it.nullableDouble("angle_est_rad"),
                        calibrationStatus = it.optString("calibration_status").ifBlank { null },
                        angleCommandsEnabled = it.optBoolean("angle_commands_enabled", false),
                        ageS = it.nullableDouble("age_s"),
                    )
                },
                telemetryAgeS = value.nullableDoubleMap("telemetry_age_s"),
                speed = BackendSpeed(
                    vehicleMps = speedObj.nullableDouble("vehicle"),
                    leftMps = speedObj.nullableDouble("left"),
                    rightMps = speedObj.nullableDouble("right"),
                ),
            )
        }
    }
}

class MainActivity : ComponentActivity() {
    private lateinit var vehicle: VehicleModel
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState); enableEdgeToEdge(); vehicle = VehicleModel(application)
        lifecycle.addObserver(object : DefaultLifecycleObserver { override fun onStop(owner: LifecycleOwner) { vehicle.safeBackgroundStop() } })
        setContent { AudiApp(vehicle) }
    }
    override fun onDestroy() { vehicle.close(); super.onDestroy() }
}

class VehicleModel(application: Application) {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.IO)
    private val commandDispatcher = Executors.newSingleThreadExecutor { runnable ->
        Thread(runnable, "audi-android-command").apply { isDaemon = true }
    }.asCoroutineDispatcher()
    private val client = SshDashboardClient(application.filesDir)
    private val profiles = ConnectionProfileStore(application)
    private var commandJob: Job? = null
    private var reconnectJob: Job? = null
    private var recoveryJob: Job? = null
    private val recoveryLock = Any()
    private val recoverySupervisor = application.assets.open("controller_recovery.py").bufferedReader().use { it.readText() }
    private var activeConfig: ConnectionConfig? = null
    private var autoReconnect = false
    @Volatile private var driveInput = DriveInput()
    private var rampedThrottle = 0f
    private var throttleRampAtMs = 0L
    private var lastMotionSuccessAtMs = 0L
    private var reversalNeutralPending = false
    private var neutralHandshakePending = true
    private var freshTouchRequired = true

    var savedProfile by mutableStateOf(profiles.load()); private set
    var connectionHealth by mutableStateOf(ConnectionHealth.DISCONNECTED); private set
    var status by mutableStateOf("Disconnected"); var telemetry by mutableStateOf(DashboardTelemetry()); private set
    var imuHistory by mutableStateOf<List<SeriesSample>>(emptyList()); private set
    var wheelHistory by mutableStateOf<List<SeriesSample>>(emptyList()); private set
    var lastTelemetryAtMs by mutableLongStateOf(0L); private set
    var lightRequestState by mutableStateOf(LightRequestState.IDLE); private set
    var eStopStatus by mutableStateOf("No emergency-stop request sent.")
    var motionStatus by mutableStateOf("No motion request sent.")
    var emergencyStopActive by mutableStateOf(false); private set
    var recoveryInProgress by mutableStateOf(false); private set
    var recoveryStatus by mutableStateOf(""); private set
    var motionGeneration by mutableIntStateOf(0); private set

    private val throttleLimit: Float
        get() = telemetry.limits.throttlePercent?.toFloat()?.coerceAtLeast(0f) ?: 0f
    private val steeringLimit: Float
        get() = telemetry.limits.steeringPercent?.toFloat()?.coerceIn(0f, 100f) ?: 0f
    val controllerReady: Boolean
        get() = connectionHealth == ConnectionHealth.LIVE &&
            telemetry.actuationState.equals("ready", ignoreCase = true) &&
            !recoveryInProgress &&
            !neutralHandshakePending

    fun hostKeyPreview(lines: String) = runCatching {
        parseVerifiedKnownHosts(lines).joinToString("\n") { "${it.hosts}  ${it.algorithm}  ${it.sha256Fingerprint}" }
    }.getOrElse { "Host-key entry error: ${it.message}" }

    fun connect(config: ConnectionConfig, rememberPassword: Boolean) {
        cancelControllerRecovery("Connection changed")
        reconnectJob?.cancel(); autoReconnect = true; activeConfig = config
        scope.launch {
            clearMotion("Connecting; a fresh touch is required after telemetry returns.")
            if (client.connected()) runCatching { client.postSafety("/api/neutral") }
            client.disconnect()
            connectionHealth = ConnectionHealth.CONNECTING
            status = "Connecting with strict host-key verification…"
            runCatching {
                client.connect(config)
                profiles.saveVerified(config, rememberPassword); savedProfile = profiles.load()
                connectionHealth = ConnectionHealth.STALE
                completeNeutralHandshake("Connection neutral")
                status = "SSH tunnel established; waiting for dashboard telemetry…"
                poll()
            }.onFailure { error ->
                connectionHealth = ConnectionHealth.DISCONNECTED
                status = "SSH connection failed: ${error.message}"
                if (error !is DashboardTransportException) autoReconnect = false
            }
        }
    }

    private suspend fun poll() {
        while (client.connected()) {
            runCatching {
                val snapshot = DashboardTelemetry.from(client.getStatus())
                telemetry = snapshot; lastTelemetryAtMs = System.currentTimeMillis()
                connectionHealth = ConnectionHealth.LIVE
                status = "Dashboard telemetry live • controller ${snapshot.actuationState} • throttle lock=${snapshot.throttleLocked}"
                appendHistory(snapshot)
            }.onFailure { error ->
                when (error) {
                    is DashboardTransportException -> {
                        cancelControllerRecovery("SSH connection lost")
                        connectionHealth = ConnectionHealth.DISCONNECTED
                        clearMotion("SSH ${error.stage} failure; commands cleared. A fresh touch is required after reconnect.")
                        client.disconnect(); scheduleReconnect(error.stage); return
                    }
                    is DashboardApiException -> {
                        connectionHealth = ConnectionHealth.STALE
                        status = "Dashboard API failure ${error.statusCode}/${error.apiCode ?: "unknown"}: ${error.message}"
                    }
                    else -> {
                        connectionHealth = ConnectionHealth.STALE
                        status = "Dashboard telemetry parse failure: ${error.message}"
                    }
                }
            }
            delay(750)
            if (lastTelemetryAtMs > 0 && System.currentTimeMillis() - lastTelemetryAtMs > STALE_TELEMETRY_MS) {
                connectionHealth = ConnectionHealth.STALE
            }
        }
        clearMotion("SSH tunnel disconnected; a fresh touch is required after reconnect.")
        connectionHealth = ConnectionHealth.DISCONNECTED
    }

    private fun scheduleReconnect(stage: String) {
        if (!autoReconnect || activeConfig == null || reconnectJob?.isActive == true) return
        reconnectJob = scope.launch {
            var backoffMs = 1_000L
            while (autoReconnect && activeConfig != null && !client.connected()) {
                status = "SSH $stage failure; reconnecting in ${backoffMs / 1000}s. Motion remains neutral."
                delay(backoffMs); connectionHealth = ConnectionHealth.CONNECTING
                val config = activeConfig ?: return@launch
                val connected = runCatching { client.connect(config) }
                if (connected.isSuccess) {
                    freshTouchRequired = true; motionGeneration++
                    connectionHealth = ConnectionHealth.STALE
                    completeNeutralHandshake("Reconnect neutral")
                    status = "SSH tunnel reconnected; waiting for telemetry. Touch a control again before driving."
                    poll(); return@launch
                }
                status = "SSH reconnect failed: ${connected.exceptionOrNull()?.message}"
                backoffMs = (backoffMs * 2).coerceAtMost(15_000L)
            }
        }
    }

    fun disconnectManually() {
        cancelControllerRecovery("Disconnected by operator")
        autoReconnect = false; reconnectJob?.cancel()
        clearMotion("Disconnected by operator.")
        scope.launch {
            if (client.connected()) {
                runCatching { client.postSafety("/api/neutral") }
                    .onSuccess { motionStatus = "Disconnect neutral acknowledged by host. Physical stopping is not confirmed by the API." }
                    .onFailure { error -> motionStatus = "Disconnect neutral failed: ${error.message}. Physical stopping is unconfirmed; backend watchdog remains active." }
            } else {
                motionStatus = "Disconnected before neutral delivery. Physical stopping is unconfirmed; backend watchdog remains active."
            }
            client.disconnect(); connectionHealth = ConnectionHealth.DISCONNECTED
        }
    }

    private fun appendHistory(snapshot: DashboardTelemetry) {
        fun append(old: List<SeriesSample>, sample: SeriesSample) = (old + sample).takeLast(90)
        if (snapshot.accel.size >= 3 && snapshot.gyro.size >= 3) {
            imuHistory = append(imuHistory, SeriesSample((snapshot.accel + snapshot.gyro).map { it.toFloat() }))
        }
        val left = snapshot.wheel["left_tach"]?.toFloatOrNull()
        val right = snapshot.wheel["right_tach"]?.toFloatOrNull()
        if (left != null && right != null) wheelHistory = append(wheelHistory, SeriesSample(listOf(left, right)))
    }

    fun setThrottle(throttle: Float) = updateDriveInput(throttle = throttle)

    fun setSteering(steering: Float) = updateDriveInput(steering = steering)

    private fun updateDriveInput(throttle: Float? = null, steering: Float? = null) {
        val next = mergeDriveInput(
            current = driveInput,
            throttle = throttle,
            steering = steering,
            throttleLimit = throttleLimit,
            steeringLimit = steeringLimit,
            throttleLocked = telemetry.throttleLocked,
        )
        driveInput = next
        if (next.throttlePercent != 0f && rampedThrottle != 0f && kotlin.math.sign(next.throttlePercent) != kotlin.math.sign(rampedThrottle)) {
            reversalNeutralPending = true
        }
        // Releasing throttle is a safety action, not a gradual deceleration request.
        if (next.throttlePercent == 0f) {
            rampedThrottle = 0f
            throttleRampAtMs = SystemClock.elapsedRealtime()
            reversalNeutralPending = false
        }
        if (!controllerReady || emergencyStopActive) return
        if (next.throttlePercent == 0f && next.steeringPercent == 0f) {
            releaseMotion(); return
        }
        // Every nonzero command originated in an active touch gesture. It is never replayed after reconnect.
        freshTouchRequired = false
        if (commandJob?.isActive != true) commandJob = scope.launch(commandDispatcher) {
            while (isActive && controllerReady && !emergencyStopActive && !freshTouchRequired) {
                val requested = driveInput
                if (requested.throttlePercent == 0f && requested.steeringPercent == 0f) return@launch
                val now = SystemClock.elapsedRealtime()
                if (lastMotionSuccessAtMs != 0L && now - lastMotionSuccessAtMs > 200L) {
                    clearMotion("Command renewal gap exceeded 200 ms. Neutral requested; touch again to resume.")
                    sendPriorityNeutral("Dropout neutral")
                    return@launch
                }
                val outputThrottle = nextRampedThrottle(requested.throttlePercent)
                val sent = runCatching {
                    client.postMotion("/api/command", JSONObject()
                        .put("client", "android")
                        .put("throttle_percent", outputThrottle)
                        .put("steering_percent", requested.steeringPercent))
                }
                if (sent.isFailure) {
                    handleCommandFailure(sent.exceptionOrNull() ?: IllegalStateException("Unknown command failure"))
                    return@launch
                }
                // A successful both-axes-zero command is the neutral handshake before an opposite
                // throttle direction can be ramped. Never jump directly through zero.
                if (reversalNeutralPending && outputThrottle == 0f) {
                    reversalNeutralPending = false
                    throttleRampAtMs = SystemClock.elapsedRealtime()
                }
                lastMotionSuccessAtMs = SystemClock.elapsedRealtime()
                delay(50)
            }
        }
    }

    fun releaseMotion() {
        cancelControllerRecovery("Neutral or leaving Drive")
        clearMotion("Neutral requested.")
        motionStatus = "Neutral requested; awaiting host acknowledgement. Physical stopping is not confirmed by the API."
        sendPriorityNeutral("Neutral")
    }

    fun setLight(mask: Int) = scope.launch(commandDispatcher) {
        lightRequestState = LightRequestState.PENDING
        runCatching { client.post("/api/light", JSONObject().put("mask", mask)) }.onSuccess { response ->
            lightRequestState = LightRequestState.ACKNOWLEDGED
            telemetry = telemetry.copy(lights = BackendLights(response.optInt("light_mask", mask), response.optString("result").ifBlank { null }))
        }.onFailure { error ->
            lightRequestState = when ((error as? DashboardApiException)?.statusCode) {
                409 -> LightRequestState.REJECTED; 503 -> LightRequestState.UNAVAILABLE; else -> LightRequestState.REJECTED
            }
            handleApiFailure(error, "Light request")
        }
    }

    fun emergencyStop() {
        cancelControllerRecovery("Emergency stop pressed")
        clearMotion("Emergency-stop requested; controller latch must be verified.")
        emergencyStopActive = true
        motionStatus = "Emergency-stop requested; controller latch acknowledgement is pending."
        // This deliberately does not use commandDispatcher: an E-stop must not wait for a slow drive POST.
        scope.launch {
            runCatching { client.postSafety("/api/estop") }.onSuccess { response ->
                eStopStatus = "Host request acknowledged. Controller latched=${response.optBoolean("controller_latched", false)}. Physical stopping confirmed=${response.optBoolean("physical_stop_confirmed", false)} (host API does not prove physical stop)."
                motionStatus = "Emergency stop acknowledged by host. Recovery requires a controller restart; physical stopping is not confirmed by the API."
            }.onFailure { error ->
                eStopStatus = "E-stop request failed: ${error.message}. Use independent physical cutoff."
                motionStatus = "Emergency-stop request unconfirmed. Use the independent physical cutoff."
            }
        }
    }

    /** Called only by the explicit safety-confirmation dialog; never by reconnect/polling. */
    fun reactivateController() = synchronized(recoveryLock) {
        if (recoveryInProgress || !client.connected() ||
            !(emergencyStopActive || telemetry.actuationState.equals("stopped", true))) return@synchronized
        clearMotion("Operator confirmed propulsion OFF; controller recovery requested.")
        emergencyStopActive = true
        recoveryInProgress = true
        recoveryStatus = "Preparing authenticated SSH controller recovery…"
        recoveryJob = scope.launch {
            val ownJob = currentCoroutineContext().job
            fun progress(text: String) {
                recoveryStatus = (recoveryStatus + "\n" + text).takeLast(6000)
            }
            try {
                // Clear any retained dashboard input before a fresh controller subscribes.
                check(client.postSafety("/api/neutral").optBoolean("ok")) { "Initial neutral was not acknowledged." }
                ensureActive()
                client.recoverController(recoverySupervisor, ::progress) {
                    progress("Startup script completed. Waiting for fresh controller-ready telemetry…")
                    withTimeout(20_000) {
                        while (true) {
                            ensureActive()
                            val snapshot = DashboardTelemetry.from(client.getStatus())
                            val age = snapshot.steering?.ageS
                            if (snapshot.actuationState.equals("stopped", true))
                                error("Controller stopped during recovery: ${snapshot.actuationReason}")
                            if (snapshot.actuationState.equals("ready", true) &&
                                snapshot.connection["actuation"] == true && age != null && age in 0.0..0.5) {
                                check(snapshot.commandSource == "none") {
                                    "Another command source is active (${snapshot.commandSource}); close it before recovery."
                                }
                                break
                            }
                            delay(250)
                        }
                        progress("Fresh ready state received. Requesting priority neutral handshake…")
                        check(client.postSafety("/api/neutral").optBoolean("ok")) { "Recovery neutral was not acknowledged." }
                        ensureActive()
                        val snapshot = DashboardTelemetry.from(client.getStatus())
                        check(snapshot.actuationState.equals("ready", true) &&
                            snapshot.connection["actuation"] == true &&
                            snapshot.steering?.ageS?.let { it in 0.0..0.5 } == true &&
                            snapshot.commandSource == "none" &&
                            snapshot.command.throttlePercent == 0.0 &&
                            snapshot.command.steeringPercent == 0.0 &&
                            snapshot.command.deadmanActive == false) {
                            "Ready/neutral state changed or another source is active; recovery refused."
                        }
                        telemetry = snapshot
                        lastTelemetryAtMs = System.currentTimeMillis()
                        connectionHealth = ConnectionHealth.LIVE
                    }
                }
                synchronized(recoveryLock) {
                    // E-stop/background/disconnect may cancel even while a blocking HTTP call returns.
                    ownJob.ensureActive()
                    clearMotion("Controller reactivated at neutral.")
                    emergencyStopActive = false
                    neutralHandshakePending = false
                    eStopStatus = "Controller restarted by explicit operator request; neutral acknowledged. Physical stopping is not confirmed by the API."
                    motionStatus = "Controller ready at neutral. Release all touches, then use a fresh deliberate touch."
                    progress("Recovery complete. Both axes neutral; fresh touch required. Keep propulsion OFF until separately ready.")
                }
            } catch (error: CancellationException) {
                progress("Recovery cancelled; remote graceful cleanup requested. Keep propulsion OFF; stopping is unconfirmed.")
                throw error
            } catch (error: Exception) {
                progress("Recovery failed: ${error.message}\nControls remain locked. Keep propulsion OFF.")
                motionStatus = "Controller recovery failed; see recovery details. No automatic retry."
            } finally {
                synchronized(recoveryLock) { recoveryInProgress = false }
            }
        }
    }

    private fun cancelControllerRecovery(reason: String) = synchronized(recoveryLock) {
        if (recoveryInProgress) {
            recoveryJob?.cancel(CancellationException(reason))
            emergencyStopActive = true
            neutralHandshakePending = true
        }
    }

    fun safeBackgroundStop() {
        cancelControllerRecovery("App backgrounded")
        autoReconnect = false; reconnectJob?.cancel()
        clearMotion("App backgrounded; motion cleared.")
        sendPriorityNeutral("Background neutral")
    }

    private suspend fun completeNeutralHandshake(name: String) {
        if (emergencyStopActive) {
            motionStatus = "Emergency-stop recovery is required before a neutral handshake can enable controls."
            return
        }
        motionStatus = "$name requested; waiting for host acknowledgement."
        runCatching { client.postSafety("/api/neutral") }.onSuccess {
            neutralHandshakePending = false
            motionStatus = "$name acknowledged by host. Fresh touch is required before driving."
        }.onFailure { error ->
            neutralHandshakePending = true
            motionStatus = "$name failed: ${error.message}. Controls remain disabled; physical stopping is unconfirmed."
        }
    }

    private fun sendPriorityNeutral(name: String) = scope.launch {
        if (!client.connected()) {
            motionStatus = "$name unavailable: SSH tunnel is disconnected. Backend watchdog protection remains active; physical stopping is unconfirmed."
            return@launch
        }
        runCatching { client.postSafety("/api/neutral") }.onSuccess {
            status = "$name accepted."
            if (!emergencyStopActive) neutralHandshakePending = false
            motionStatus = "$name acknowledged by host. Physical stopping is not confirmed by the API."
        }.onFailure { error ->
            status = "$name failed: ${error.message}"
            motionStatus = "$name failed: ${error.message}. Physical stopping is unconfirmed."
        }
    }

    private fun handleApiFailure(error: Throwable, operation: String) {
        val api = error as? DashboardApiException
        when (api?.statusCode) {
            409 -> clearMotion("$operation busy: ${api.message}. Wait for the active operator, then touch again.")
            423 -> {
                driveInput = driveInput.copy(throttlePercent = 0f)
                rampedThrottle = 0f
                status = "$operation locked: ${api.message}"
                motionStatus = "Throttle locked by backend; steering may remain available."
            }
            503 -> { clearMotion("$operation unavailable: ${api.message}") }
            else -> status = "$operation failed: ${error.message}"
        }
    }

    private fun handleCommandFailure(error: Throwable) {
        val api = error as? DashboardApiException
        when (api?.statusCode) {
            409 -> clearMotion("Drive command busy: ${api.message}. Wait for the active source, then touch again.")
            423 -> clearMotion("Drive command locked: ${api.message}.")
            503 -> clearMotion("Drive command unavailable: ${api.message}")
            else -> clearMotion("Drive command transport failure: ${error.message}. Neutral requested; touch again after recovery.")
        }
        // A command gap or delayed request requires a neutral handshake before another touch can move.
        if (api?.statusCode != 409) sendPriorityNeutral("Dropout neutral")
    }

    private fun nextRampedThrottle(targetThrottle: Float): Float {
        val now = SystemClock.elapsedRealtime()
        if (targetThrottle == 0f) {
            rampedThrottle = 0f; throttleRampAtMs = now; return 0f
        }
        if (throttleRampAtMs == 0L) throttleRampAtMs = now
        val step = 10f * ((now - throttleRampAtMs).coerceAtLeast(0L) / 1000f)
        throttleRampAtMs = now
        rampedThrottle = throttleRampStep(rampedThrottle, targetThrottle, step, reversalNeutralPending)
        return rampedThrottle
    }

    private fun clearMotion(reason: String) {
        driveInput = DriveInput(); rampedThrottle = 0f; throttleRampAtMs = 0L; lastMotionSuccessAtMs = 0L; reversalNeutralPending = false; freshTouchRequired = true
        neutralHandshakePending = true
        client.cancelMotionRequests()
        commandJob?.cancel(); motionGeneration++; status = reason
    }

    fun close() {
        safeBackgroundStop()
        scope.launch(commandDispatcher) { delay(80); client.disconnect(); commandDispatcher.close(); scope.cancel() }
    }
}

/** Pure signed ramp primitive: a requested direction change can be held at neutral explicitly. */
internal fun throttleRampStep(current: Float, target: Float, maxStep: Float, forceNeutral: Boolean): Float {
    val step = maxStep.coerceAtLeast(0f)
    if (forceNeutral) {
        val remaining = (kotlin.math.abs(current) - step).coerceAtLeast(0f)
        return if (remaining == 0f) 0f else kotlin.math.sign(current) * remaining
    }
    return when {
        target > current -> minOf(target, current + step)
        target < current -> maxOf(target, current - step)
        else -> current
    }
}

/** Atomic two-axis update used by independent pointer callbacks and the single command stream. */
internal fun mergeDriveInput(
    current: DriveInput,
    throttle: Float? = null,
    steering: Float? = null,
    throttleLimit: Float,
    steeringLimit: Float,
    throttleLocked: Boolean,
): DriveInput = DriveInput(
    throttlePercent = if (throttleLocked) 0f else (throttle ?: current.throttlePercent).coerceIn(-throttleLimit, throttleLimit),
    steeringPercent = (steering ?: current.steeringPercent).coerceIn(-steeringLimit, steeringLimit),
)

@Composable fun AudiApp(vehicle: VehicleModel) {
    var tab by remember { mutableIntStateOf(0) }
    val items = listOf("Connect" to Icons.Default.Link, "Drive" to Icons.Default.DirectionsCar, "Telemetry" to Icons.Default.Info, "Lights" to Icons.Default.Lightbulb, "System" to Icons.Default.Settings)
    MaterialTheme(colorScheme = darkColorScheme(primary = AudiBlue, secondary = Color(0xff9DE6B7), surface = AudiPanel)) {
        Scaffold(topBar = { AppHeader(vehicle) }, bottomBar = { NavigationBar(containerColor = AudiPanel) { items.forEachIndexed { index, (label, icon) -> NavigationBarItem(selected = tab == index, onClick = {
            if (tab == 1 && index != 1) vehicle.releaseMotion()
            tab = index
        }, icon = { Icon(icon, label) }, label = { Text(label) }) } } }) { pad ->
            Box(Modifier.fillMaxSize().padding(pad).background(AudiBackground)) { when (tab) { 0 -> ConnectionScreen(vehicle); 1 -> DriveScreen(vehicle); 2 -> TelemetryScreen(vehicle); 3 -> LightsScreen(vehicle); else -> SystemScreen(vehicle) } }
        }
    }
}
@Composable private fun AppHeader(vehicle: VehicleModel) = Surface(color = AudiPanel, tonalElevation = 4.dp) { Row(Modifier.fillMaxWidth().statusBarsPadding().padding(horizontal = 14.dp, vertical = 8.dp), verticalAlignment = Alignment.CenterVertically) { Column(Modifier.weight(1f)) { Text("Audi ROS Control", style = MaterialTheme.typography.titleLarge); Row(verticalAlignment = Alignment.CenterVertically) { StatusDot(vehicle.connectionHealth); Spacer(Modifier.width(6.dp)); Text(connectionLabel(vehicle.connectionHealth), style = MaterialTheme.typography.labelMedium) } }; Button(onClick = vehicle::emergencyStop, colors = ButtonDefaults.buttonColors(containerColor = AudiRed, contentColor = Color.White)) { Text("E-STOP") } } }
private fun connectionLabel(health: ConnectionHealth) = when (health) { ConnectionHealth.DISCONNECTED -> "Disconnected"; ConnectionHealth.CONNECTING -> "Connecting securely…"; ConnectionHealth.LIVE -> "Live telemetry • safety gates active"; ConnectionHealth.STALE -> "Tunnel / stale telemetry" }
@Composable private fun StatusDot(health: ConnectionHealth) = Surface(modifier = Modifier.size(10.dp), shape = MaterialTheme.shapes.extraLarge, color = when (health) { ConnectionHealth.LIVE -> AudiGreen; ConnectionHealth.CONNECTING, ConnectionHealth.STALE -> AudiAmber; ConnectionHealth.DISCONNECTED -> Color(0xff8A9099) }) {}

@Composable private fun ConnectionScreen(vehicle: VehicleModel) {
    val initial = vehicle.savedProfile; var host by remember(initial.host) { mutableStateOf(initial.host) }; var port by remember(initial.port) { mutableStateOf(initial.port.toString()) }; var user by remember(initial.user) { mutableStateOf(initial.user) }; var password by remember(initial.password) { mutableStateOf(initial.password) }; var knownHosts by remember(initial.knownHostLines) { mutableStateOf(initial.knownHostLines) }; var rememberPassword by remember { mutableStateOf(initial.password.isNotEmpty()) }
    Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        Text("Secure Jetson connection", style = MaterialTheme.typography.headlineSmall); Text("Strict host-key verification is required. Enter the current hotspot address and independently verified OpenSSH known_hosts entries.")
        Field("Jetson IP / hostname", host) { host = it }; Field("SSH port", port) { port = it }; Field("SSH user", user) { user = it }
        OutlinedTextField(password, { password = it }, label = { Text("SSH password (required)") }, visualTransformation = PasswordVisualTransformation(), modifier = Modifier.fillMaxWidth())
        Row(verticalAlignment = Alignment.CenterVertically) { Checkbox(checked = rememberPassword, onCheckedChange = { rememberPassword = it }); Text("Save password securely with Android Keystore (optional)") }
        OutlinedTextField(knownHosts, { knownHosts = it }, label = { Text("Verified known_hosts entries (one per line)") }, modifier = Modifier.fillMaxWidth().heightIn(min = 130.dp))
        Text(vehicle.hostKeyPreview(knownHosts), style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.secondary)
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Button(onClick = { vehicle.connect(ConnectionConfig(host, port.toIntOrNull() ?: 22, user, password, knownHosts), rememberPassword) }, modifier = Modifier.weight(1f), enabled = vehicle.connectionHealth != ConnectionHealth.CONNECTING) { Text("Connect through SSH tunnel") }
            OutlinedButton(onClick = vehicle::disconnectManually, modifier = Modifier.weight(1f), enabled = vehicle.connectionHealth != ConnectionHealth.DISCONNECTED) { Text("Disconnect") }
        }
        ConnectionHealthCard(vehicle)
    }
}
@Composable private fun Field(label: String, value: String, set: (String) -> Unit) = OutlinedTextField(value, set, label = { Text(label) }, singleLine = true, modifier = Modifier.fillMaxWidth())
@Composable private fun ConnectionHealthCard(vehicle: VehicleModel) { val detail = when (vehicle.connectionHealth) { ConnectionHealth.LIVE -> "Fresh telemetry received."; ConnectionHealth.STALE -> "Tunnel existence is not proof of fresh dashboard telemetry."; ConnectionHealth.CONNECTING -> "Host-key verification and SSH handshake in progress."; ConnectionHealth.DISCONNECTED -> "No tunnel." }; StatusCard("Connection", "${vehicle.status}\n$detail", vehicle.connectionHealth == ConnectionHealth.LIVE) }

@Composable private fun DriveScreen(vehicle: VehicleModel) {
    DisposableEffect(Unit) {
        onDispose { vehicle.releaseMotion() }
    }
    var throttle by remember(vehicle.motionGeneration) { mutableFloatStateOf(0f) }
    var steering by remember(vehicle.motionGeneration) { mutableFloatStateOf(0f) }
    val throttleLimit = vehicle.telemetry.limits.throttlePercent?.toFloat()?.coerceAtLeast(0f) ?: 0f
    val steeringLimit = vehicle.telemetry.limits.steeringPercent?.toFloat()?.coerceIn(0f, 100f) ?: 0f
    val steeringEnabled = vehicle.controllerReady && !vehicle.emergencyStopActive && steeringLimit > 0f
    val throttleEnabled = vehicle.controllerReady && !vehicle.emergencyStopActive && !vehicle.telemetry.throttleLocked && throttleLimit > 0f
    RcDriveDashboard(
        throttle = throttle, steering = steering, throttleLimit = throttleLimit, steeringLimit = steeringLimit,
        steeringEnabled = steeringEnabled, throttleEnabled = throttleEnabled,
        state = vehicle.telemetry.actuationState, reason = vehicle.telemetry.actuationReason,
        drivingReady = vehicle.controllerReady,
        motionStatus = vehicle.motionStatus, emergencyStopActive = vehicle.emergencyStopActive, eStopStatus = vehicle.eStopStatus,
        throttleLocked = vehicle.telemetry.throttleLocked, command = vehicle.telemetry.command,
        steeringState = vehicle.telemetry.steering, speed = vehicle.telemetry.speed, ages = vehicle.telemetry.telemetryAgeS,
        onThrottle = { next -> throttle = next.coerceIn(-throttleLimit, throttleLimit); vehicle.setThrottle(throttle) },
        onSteering = { next -> steering = next.coerceIn(-steeringLimit, steeringLimit); vehicle.setSteering(steering) },
        onNeutral = { throttle = 0f; steering = 0f; vehicle.releaseMotion() },
        recoveryInProgress = vehicle.recoveryInProgress,
        recoveryStatus = vehicle.recoveryStatus,
        recoveryAvailable = vehicle.connectionHealth == ConnectionHealth.LIVE,
        onReactivateController = vehicle::reactivateController,
        onEmergencyStop = vehicle::emergencyStop,
    )
}

@Composable private fun TelemetryScreen(vehicle: VehicleModel) { val data = vehicle.telemetry; Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) { Text("Live telemetry", style = MaterialTheme.typography.headlineSmall); ConnectionHealthCard(vehicle); StatusCard("Controller", "State: ${data.actuationState}${data.actuationReason?.let { "\nReason: $it" }.orEmpty()}", data.actuationState.equals("ready", true)); UltrasonicVehicleCard(data.ultrasonic, data.telemetryAgeS["ultrasonic"]); BatteryCards(data.battery, data.batteryMonitoring); ImuInstrumentCard(data); WheelMonitorCard(data); LineGraphCard("IMU acceleration (m/s²)", vehicle.imuHistory, listOf(AudiRed, AudiGreen, AudiBlue), 0..2); LineGraphCard("IMU angular velocity (rad/s)", vehicle.imuHistory, listOf(AudiRed, AudiGreen, AudiBlue), 3..5); LineGraphCard("Raw wheel tach counts", vehicle.wheelHistory, listOf(AudiBlue, Color(0xffFFD180)), 0..1); DataGroup("Connection / frequency", data.connection.map { (key, value) -> "$key: ${if (value) "online" else "waiting"} • ${"%.1f".format(data.frequencies[key] ?: 0.0)} Hz • age ${data.telemetryAgeS[key]?.let { "%.2fs".format(it) } ?: "unavailable"}" }); if (data.diagnostics.isNotEmpty()) DataGroup("Diagnostics", data.diagnostics) } }
@Composable private fun LightsScreen(vehicle: VehicleModel) = Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState())) { Text("Lights", style = MaterialTheme.typography.headlineSmall); Spacer(Modifier.height(10.dp)); AutomotiveLightsCard(vehicle.telemetry.lights, vehicle.lightRequestState, vehicle.controllerReady, vehicle::setLight) }
@Composable private fun SystemScreen(vehicle: VehicleModel) {
    val data = vehicle.telemetry
    Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        Text("System monitoring", style = MaterialTheme.typography.headlineSmall)
        ConnectionHealthCard(vehicle)
        StatusCard("Controller", "State: ${data.actuationState}${data.actuationReason?.let { "\nReason: $it" }.orEmpty()}\nCommand source: ${data.commandSource}", data.actuationState.equals("ready", true))
        StatusCard("Emergency stop", vehicle.eStopStatus, false)
        if (data.systemMetrics.isNotEmpty()) DataGroup("Jetson metrics", data.systemMetrics.map { (key, value) -> "$key: $value" })
        else DataGroup("Jetson metrics", listOf("CPU: unavailable", "GPU: unavailable", "RAM: unavailable", "Temperature: unavailable", "Storage: unavailable"))
        DataGroup("Availability", listOf("Front camera: ${data.cameraFront}", "Rear camera: ${data.cameraRear}", "LiDAR: ${data.lidar}"))
    }
}
