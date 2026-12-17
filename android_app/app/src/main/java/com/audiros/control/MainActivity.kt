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
data class BackendControl(val owner: String? = null, val sessionId: String? = null, val leaseRemainingS: Double? = null, val lastSeq: Long? = null, val armedByOwner: Boolean = false, val controllerSource: String? = null, val lastEvent: String? = null)
data class Lease(val token: String, val sessionId: String, val leaseS: Double, var nextSeq: Long = 1)
private const val STALE_TELEMETRY_MS = 2_500L

data class DashboardTelemetry(
    val throttleLocked: Boolean = true, val actuationState: String = "unavailable",
    val connection: Map<String, Boolean> = emptyMap(), val frequencies: Map<String, Double> = emptyMap(),
    val battery: Map<String, Double> = emptyMap(), val ultrasonic: Map<String, Double> = emptyMap(),
    val accel: List<Double> = emptyList(), val gyro: List<Double> = emptyList(), val wheel: Map<String, String> = emptyMap(),
    val diagnostics: List<String> = emptyList(), val cameraFront: String = "unavailable", val cameraRear: String = "unavailable", val lidar: String = "unavailable",
    val control: BackendControl = BackendControl(), val lights: BackendLights = BackendLights(),
    val command: BackendCommand = BackendCommand(), val systemMetrics: Map<String, String> = emptyMap(),
    val limits: BackendLimits = BackendLimits(), val steering: BackendSteering? = null,
    val telemetryAgeS: Map<String, Double?> = emptyMap(),
    val speed: BackendSpeed = BackendSpeed(),
) {
    val controllerFault: Boolean get() = actuationState.contains("fault", ignoreCase = true)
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
            val imu = value.optJSONObject("imu") ?: JSONObject(); val wheelObj = value.optJSONObject("wheel") ?: JSONObject(); val controlObj = value.optJSONObject("control") ?: JSONObject(); val lightsObj = value.optJSONObject("lights"); val commandObj = value.optJSONObject("command") ?: JSONObject()
            val limitsObj = value.optJSONObject("limits") ?: JSONObject(); val steeringObj = value.optJSONObject("steering"); val speedObj = value.optJSONObject("speed_mps") ?: JSONObject()
            fun array(name: String) = imu.optJSONArray(name)?.let { values -> (0 until values.length()).map { values.optDouble(it) } } ?: emptyList()
            val diagnostics = value.optJSONArray("diagnostics")?.let { array -> (0 until array.length()).mapNotNull { array.optJSONObject(it)?.let { s -> "${s.optString("name")}: ${s.optString("message")}" } } } ?: emptyList()
            val metrics = value.optJSONObject("system")?.let(::flattenMetrics) ?: emptyMap()
            return DashboardTelemetry(
                throttleLocked = value.optBoolean("throttle_locked", true), actuationState = value.optString("actuation_state", "unavailable"),
                connection = value.boolMap("connection"), frequencies = value.doubleMap("frequency_hz"), battery = value.doubleMap("battery"), ultrasonic = value.doubleMap("ultrasonic_m"), accel = array("accel_mps2"), gyro = array("gyro_rps"),
                wheel = wheelObj.keys().asSequence().associateWith { wheelObj.opt(it)?.toString() ?: "null" }, diagnostics = diagnostics,
                cameraFront = value.optJSONObject("camera")?.optString("front", "unavailable") ?: "unavailable", cameraRear = value.optJSONObject("camera")?.optString("rear", "unavailable") ?: "unavailable", lidar = value.optString("lidar", "unavailable"),
                control = BackendControl(controlObj.optString("owner").ifBlank { null }, controlObj.optString("session_id").ifBlank { null }, if (controlObj.has("lease_remaining_s")) controlObj.optDouble("lease_remaining_s") else null, if (controlObj.has("last_seq")) controlObj.optLong("last_seq") else null, controlObj.optBoolean("armed_by_owner", false), controlObj.optString("controller_command_source").ifBlank { null }, controlObj.optString("last_event").ifBlank { null }),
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
    private val authDispatcher = Executors.newSingleThreadExecutor { runnable -> Thread(runnable, "audi-android-auth").apply { isDaemon = true } }.asCoroutineDispatcher()
    private val client = SshDashboardClient(application.filesDir); private val profiles = ConnectionProfileStore(application)
    private var lease: Lease? = null; private var renewJob: Job? = null; private var commandJob: Job? = null
    private var reconnectJob: Job? = null; private var activeConfig: ConnectionConfig? = null
    private var autoReconnect = false
    private var desiredThrottle = 0f; private var desiredSteering = 0f
    var savedProfile by mutableStateOf(profiles.load()); private set
    var connectionHealth by mutableStateOf(ConnectionHealth.DISCONNECTED); private set
    var status by mutableStateOf("Disconnected"); var telemetry by mutableStateOf(DashboardTelemetry()); private set
    var imuHistory by mutableStateOf<List<SeriesSample>>(emptyList()); private set; var wheelHistory by mutableStateOf<List<SeriesSample>>(emptyList()); private set
    var lastTelemetryAtMs by mutableLongStateOf(0L); private set; var lightRequestState by mutableStateOf(LightRequestState.IDLE); private set
    var eStopStatus by mutableStateOf("No emergency-stop request sent."); var armedInThisSession by mutableStateOf(false); private set
    val hasLease get() = lease != null
    private val steeringLimit: Float
        get() = telemetry.limits.steeringPercent?.toFloat()?.coerceIn(0f, 100f) ?: 0f

    fun hostKeyPreview(lines: String) = runCatching { parseVerifiedKnownHosts(lines).joinToString("\n") { "${it.hosts}  ${it.algorithm}  ${it.sha256Fingerprint}" } }.getOrElse { "Host-key entry error: ${it.message}" }
    fun connect(config: ConnectionConfig, rememberPassword: Boolean) {
        reconnectJob?.cancel(); autoReconnect = true; activeConfig = config
        scope.launch {
            safeStopAndRelease()
            connectionHealth = ConnectionHealth.CONNECTING; status = "Connecting with strict host-key verification…"
            runCatching {
                client.connect(config); profiles.saveVerified(config, rememberPassword); savedProfile = profiles.load()
                connectionHealth = ConnectionHealth.STALE; status = "SSH tunnel established; waiting for dashboard telemetry…"; poll()
            }.onFailure { error ->
                connectionHealth = ConnectionHealth.DISCONNECTED
                status = "SSH connection failed: ${error.message}"
                // Never retry host-key/authentication failures automatically.
                if (error !is DashboardTransportException) autoReconnect = false
            }
        }
    }
    private suspend fun poll() {
        while (client.connected()) {
            runCatching {
                val snapshot = DashboardTelemetry.from(client.getStatus()); telemetry = snapshot; lastTelemetryAtMs = System.currentTimeMillis(); connectionHealth = ConnectionHealth.LIVE; status = "Dashboard telemetry live; throttle lock=${snapshot.throttleLocked}"; appendHistory(snapshot)
                if (lease != null && snapshot.control.sessionId != lease?.sessionId) clearLease("Lease no longer active on backend.")
            }.onFailure { error ->
                when (error) {
                    is DashboardTransportException -> {
                        connectionHealth = ConnectionHealth.DISCONNECTED
                        clearLease("SSH ${error.stage} failure: ${error.message}")
                        client.disconnect()
                        scheduleReconnect(error.stage)
                        return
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
            delay(750); if (lastTelemetryAtMs > 0 && System.currentTimeMillis() - lastTelemetryAtMs > STALE_TELEMETRY_MS) connectionHealth = ConnectionHealth.STALE
        }
        clearLease("SSH tunnel disconnected."); connectionHealth = ConnectionHealth.DISCONNECTED
    }
    private fun scheduleReconnect(stage: String) {
        if (!autoReconnect || activeConfig == null || reconnectJob?.isActive == true) return
        reconnectJob = scope.launch {
            var backoffMs = 1_000L
            while (autoReconnect && activeConfig != null && !client.connected()) {
                status = "SSH $stage failure; reconnecting in ${backoffMs / 1000}s. Control remains released."
                delay(backoffMs)
                connectionHealth = ConnectionHealth.CONNECTING
                val config = activeConfig ?: return@launch
                val connected = runCatching { client.connect(config) }
                if (connected.isSuccess) {
                    connectionHealth = ConnectionHealth.STALE
                    status = "SSH tunnel reconnected; waiting for fresh dashboard telemetry. Acquire and arm again if needed."
                    poll()
                    return@launch
                }
                status = "SSH reconnect failed: ${connected.exceptionOrNull()?.message}"
                backoffMs = (backoffMs * 2).coerceAtMost(15_000L)
            }
        }
    }
    fun disconnectManually() {
        autoReconnect = false; reconnectJob?.cancel(); safeStopAndRelease()
        scope.launch { client.disconnect(); connectionHealth = ConnectionHealth.DISCONNECTED; status = "Disconnected by operator." }
    }
    private fun appendHistory(snapshot: DashboardTelemetry) {
        fun append(old: List<SeriesSample>, sample: SeriesSample) = (old + sample).takeLast(90)
        if (snapshot.accel.size >= 3 && snapshot.gyro.size >= 3) imuHistory = append(imuHistory, SeriesSample((snapshot.accel + snapshot.gyro).map { it.toFloat() }))
        val left = snapshot.wheel["left_tach"]?.toFloatOrNull(); val right = snapshot.wheel["right_tach"]?.toFloatOrNull(); if (left != null && right != null) wheelHistory = append(wheelHistory, SeriesSample(listOf(left, right)))
    }

    fun takeControl() = scope.launch(authDispatcher) {
        if (lease != null) return@launch
        runCatching {
            val response = client.post("/api/control/acquire", JSONObject().put("client", "android").put("client_time_ms", SystemClock.elapsedRealtime()))
            Lease(response.getString("token"), response.getString("session_id"), response.getDouble("lease_s"))
        }.onSuccess { obtained ->
            lease = obtained; armedInThisSession = false; status = "Control lease acquired (${obtained.sessionId}). Explicit arm required."; startRenewLoop()
        }.onFailure { handleApiFailure(it, "Take control") }
    }
    private fun startRenewLoop() {
        renewJob?.cancel(); renewJob = scope.launch(authDispatcher) {
            while (isActive && lease != null) { delay(150); if (desiredThrottle == 0f && desiredSteering == 0f) runCatching { authenticatedPost("/api/control/renew") }.onFailure { handleApiFailure(it, "Lease renewal") } }
        }
    }
    private fun authenticatedPost(path: String, extra: JSONObject = JSONObject()): JSONObject {
        val current = lease ?: throw IllegalStateException("No active Android control lease.")
        val body = extra.put("token", current.token).put("seq", current.nextSeq++).put("client_time_ms", SystemClock.elapsedRealtime())
        return client.post(path, body)
    }
    fun arm() = scope.launch(authDispatcher) {
        runCatching { authenticatedPost("/api/arm", JSONObject().put("enable", true)) }.onSuccess { armedInThisSession = true; status = "Arm accepted. Hold a steering control to command; throttle remains backend-locked." }.onFailure { handleApiFailure(it, "Arm") }
    }
    fun resetFault() = scope.launch(authDispatcher) { runCatching { authenticatedPost("/api/reset_fault") }.onSuccess { status = "Reset-fault request accepted; explicit fresh arm remains required."; armedInThisSession = false }.onFailure { handleApiFailure(it, "Reset fault") } }
    fun disarm() = safePost("/api/disarm", "Disarm") { armedInThisSession = false; desiredThrottle = 0f; desiredSteering = 0f }
    fun setDrive(throttle: Float, steering: Float) {
        desiredThrottle = if (telemetry.throttleLocked) 0f else throttle.coerceIn(-20f, 20f)
        desiredSteering = steering.coerceIn(-steeringLimit, steeringLimit)
        if (!armedInThisSession || lease == null || telemetry.controllerFault) return
        if (desiredThrottle == 0f && desiredSteering == 0f) { releaseMotion(); return }
        if (commandJob?.isActive != true) commandJob = scope.launch(authDispatcher) {
            while (isActive && lease != null && armedInThisSession && (desiredThrottle != 0f || desiredSteering != 0f)) {
                runCatching { authenticatedPost("/api/command", JSONObject().put("throttle_percent", desiredThrottle).put("steering_percent", desiredSteering)) }.onFailure { handleApiFailure(it, "Drive command"); cancel() }
                delay(50)
            }
        }
    }
    fun releaseMotion() { desiredThrottle = 0f; desiredSteering = 0f; commandJob?.cancel(); safePost("/api/neutral", "Neutral") }
    fun releaseControl() {
        desiredThrottle = 0f; desiredSteering = 0f; commandJob?.cancel(); renewJob?.cancel()
        scope.launch(authDispatcher) { val token = lease?.token; runCatching { client.post("/api/neutral") }; if (token != null) runCatching { client.post("/api/control/release", JSONObject().put("token", token)) }; clearLease("Control lease released.") }
    }
    fun setLight(mask: Int) = scope.launch(authDispatcher) {
        lightRequestState = LightRequestState.PENDING
        runCatching { client.post("/api/light", JSONObject().put("mask", mask)) }.onSuccess { response -> lightRequestState = LightRequestState.ACKNOWLEDGED; telemetry = telemetry.copy(lights = BackendLights(response.optInt("light_mask", mask), response.optString("result").ifBlank { null })) }.onFailure { error ->
            when ((error as? DashboardApiException)?.statusCode) { 409 -> lightRequestState = LightRequestState.REJECTED; 503 -> lightRequestState = LightRequestState.UNAVAILABLE; else -> lightRequestState = LightRequestState.REJECTED }
            handleApiFailure(error, "Light request")
        }
    }
    fun emergencyStop() {
        desiredThrottle = 0f; desiredSteering = 0f; commandJob?.cancel(); renewJob?.cancel()
        scope.launch(authDispatcher) {
            runCatching { client.post("/api/estop") }.onSuccess { response ->
                val latched = response.optBoolean("controller_latched", false); val physical = response.optBoolean("physical_stop_confirmed", false)
                eStopStatus = "Host request acknowledged. Controller latched=$latched. Physical stopping confirmed=$physical (host API does not prove physical stop)."; clearLease("E-stop revoked Android lease.")
            }.onFailure { error -> eStopStatus = "E-stop request failed: ${error.message}. Use independent physical cutoff."; clearLease("E-stop attempted; lease cleared locally.") }
        }
    }
    fun safeStopAndRelease() { if (!client.connected()) { clearLease("No tunnel."); return }; releaseControl() }
    /** Backgrounding is fail-safe: neutral/release plus the documented latched E-stop request. */
    fun safeBackgroundStop() {
        autoReconnect = false
        reconnectJob?.cancel()
        desiredThrottle = 0f; desiredSteering = 0f; commandJob?.cancel(); renewJob?.cancel()
        scope.launch(authDispatcher) {
            val token = lease?.token
            runCatching { client.post("/api/neutral") }
            if (token != null) runCatching { client.post("/api/control/release", JSONObject().put("token", token)) }
            runCatching { client.post("/api/estop") }
                .onSuccess { response -> eStopStatus = "Background E-stop requested. Controller latched=${response.optBoolean("controller_latched", false)}; physical stopping remains unverified." }
                .onFailure { error -> eStopStatus = "Background E-stop request failed: ${error.message}. Use independent physical cutoff." }
            clearLease("App backgrounded; control released and E-stop requested.")
        }
    }
    private fun safePost(path: String, name: String, after: () -> Unit = {}) = scope.launch(authDispatcher) { runCatching { client.post(path) }.onSuccess { after(); status = "$name accepted." }.onFailure { handleApiFailure(it, name) } }
    private fun handleApiFailure(error: Throwable, operation: String) {
        val api = error as? DashboardApiException
        when (api?.statusCode) {
            401 -> clearLease("$operation unauthorized; acquire a fresh lease.")
            409 -> status = "$operation conflict: ${api.message}"
            423 -> status = "$operation locked: ${api.message}"
            503 -> status = "$operation unavailable: ${api.message}"
            else -> status = "$operation failed: ${error.message}"
        }
    }
    private fun clearLease(reason: String) { lease = null; armedInThisSession = false; desiredThrottle = 0f; desiredSteering = 0f; commandJob?.cancel(); renewJob?.cancel(); status = reason }
    fun close() { safeBackgroundStop(); scope.launch(authDispatcher) { delay(80); client.disconnect(); authDispatcher.close(); scope.cancel() } }
}

@Composable fun AudiApp(vehicle: VehicleModel) {
    var tab by remember { mutableIntStateOf(0) }
    val items = listOf("Connect" to Icons.Default.Link, "Drive" to Icons.Default.DirectionsCar, "Telemetry" to Icons.Default.Info, "Lights" to Icons.Default.Lightbulb, "System" to Icons.Default.Settings)
    MaterialTheme(colorScheme = darkColorScheme(primary = AudiBlue, secondary = Color(0xff9DE6B7), surface = AudiPanel)) {
        Scaffold(topBar = { AppHeader(vehicle) }, bottomBar = { NavigationBar(containerColor = AudiPanel) { items.forEachIndexed { index, (label, icon) -> NavigationBarItem(selected = tab == index, onClick = { tab = index }, icon = { Icon(icon, label) }, label = { Text(label) }) } } }) { pad ->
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
        Text("Secure Jetson connection", style = MaterialTheme.typography.headlineSmall); Text("Strict host-key verification is required. Paste independently verified OpenSSH known_hosts entries.")
        Field("Jetson IP / hostname", host) { host = it }; Field("SSH port", port) { port = it }; Field("SSH user", user) { user = it }
        OutlinedTextField(password, { password = it }, label = { Text("Password") }, visualTransformation = PasswordVisualTransformation(), modifier = Modifier.fillMaxWidth())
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
    var throttle by remember { mutableFloatStateOf(0f) }
    var steering by remember { mutableFloatStateOf(0f) }
    val steeringLimit = vehicle.telemetry.limits.steeringPercent?.toFloat()?.coerceIn(0f, 100f) ?: 0f
    val controllerArmed = vehicle.telemetry.actuationState.equals("ARMED", ignoreCase = true)
    val driveEnabled = vehicle.connectionHealth == ConnectionHealth.LIVE && vehicle.hasLease &&
        vehicle.armedInThisSession && controllerArmed && !vehicle.telemetry.controllerFault
    val throttleEnabled = driveEnabled && !vehicle.telemetry.throttleLocked
    fun update(throttleNext: Float = throttle, steeringNext: Float = steering) {
        throttle = if (vehicle.telemetry.throttleLocked) 0f else throttleNext.coerceIn(-20f, 20f)
        steering = steeringNext.coerceIn(-steeringLimit, steeringLimit)
        vehicle.setDrive(throttle, steering)
    }
    BoxWithConstraints(Modifier.fillMaxSize().padding(18.dp)) {
        val compact = maxWidth < 560.dp
        Column(Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(12.dp)) {
            Text("RC Driving", style = MaterialTheme.typography.headlineSmall)
            StatusCard(
                "Control",
                "Owner: ${vehicle.telemetry.control.owner ?: "none"} • source: ${vehicle.telemetry.control.controllerSource ?: "unknown"}\n" +
                    "Lease: ${if (vehicle.hasLease) "active" else "not acquired"} • armed by this app: ${vehicle.armedInThisSession}\n" +
                    "Controller: ${vehicle.telemetry.actuationState} • throttle: ${if (vehicle.telemetry.throttleLocked) "LOCKED by backend" else "available"} • steering limit: ${if (steeringLimit > 0f) "%.0f%%".format(steeringLimit) else "waiting for status"}",
                driveEnabled
            )
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(onClick = vehicle::takeControl, enabled = vehicle.connectionHealth == ConnectionHealth.LIVE && !vehicle.hasLease, modifier = Modifier.weight(1f)) { Text("Take control") }
                OutlinedButton(onClick = vehicle::releaseControl, enabled = vehicle.hasLease, modifier = Modifier.weight(1f)) { Text("Release") }
            }
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button(onClick = vehicle::arm, enabled = vehicle.hasLease && !vehicle.armedInThisSession && !vehicle.telemetry.controllerFault, modifier = Modifier.weight(1f)) { Text("Arm") }
                OutlinedButton(onClick = vehicle::disarm, enabled = vehicle.connectionHealth != ConnectionHealth.DISCONNECTED, modifier = Modifier.weight(1f)) { Text("Disarm") }
                OutlinedButton(onClick = { update(0f, 0f); vehicle.releaseMotion() }, modifier = Modifier.weight(1f)) { Text("Neutral") }
            }
            RequestedAcceptedCard(throttle, steering, vehicle.telemetry.command, vehicle.telemetry.steering)
            if (compact) {
                Row(Modifier.fillMaxWidth().weight(1f), horizontalArrangement = Arrangement.spacedBy(14.dp), verticalAlignment = Alignment.CenterVertically) {
                    VerticalThrottleStick(throttle, throttleEnabled, Modifier.weight(.42f).fillMaxHeight()) { update(throttleNext = it) }
                    HorizontalSteeringStick(steering, driveEnabled && steeringLimit > 0f, steeringLimit, Modifier.weight(.58f).fillMaxHeight()) { update(steeringNext = it) }
                }
            } else {
                Row(Modifier.fillMaxWidth().weight(1f), horizontalArrangement = Arrangement.spacedBy(28.dp), verticalAlignment = Alignment.CenterVertically) {
                    VerticalThrottleStick(throttle, throttleEnabled, Modifier.weight(.38f).fillMaxHeight()) { update(throttleNext = it) }
                    HorizontalSteeringStick(steering, driveEnabled && steeringLimit > 0f, steeringLimit, Modifier.weight(.62f).fillMaxHeight()) { update(steeringNext = it) }
                }
            }
            Text("Hold a control to send fresh commands every 50 ms. Releasing one axis returns only that axis to zero; releasing both requests neutral. + steering is right. Throttle remains zero while locked.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
        }
    }
}

@Composable private fun RequestedAcceptedCard(throttle: Float, steering: Float, backend: BackendCommand, steeringState: BackendSteering?) = Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
    Column(Modifier.padding(12.dp)) {
        Text("Command state", style = MaterialTheme.typography.titleSmall)
        Text("Requested: throttle ${"%.1f".format(throttle)}% • normalized steering ${"%.1f".format(steering)}%")
        Text("Backend status: throttle ${backend.throttlePercent?.let { "%.1f%%".format(it) } ?: "unavailable"} • steering ${backend.steeringPercent?.let { "%.1f%%".format(it) } ?: "unavailable"} • deadman ${backend.deadmanActive?.toString() ?: "unavailable"}", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
        Text(
            steeringState?.let { state ->
                val estimate = if (state.angleEstimateDeg != null && state.angleEstimateRad != null) {
                    "Estimated angle: %.1f° / %.3f rad".format(state.angleEstimateDeg, state.angleEstimateRad)
                } else {
                    "Estimated angle: unavailable outside the preliminary calibrated range"
                }
                "$estimate • ${state.calibrationStatus ?: "preliminary calibration"} • output ${state.outputPercent?.let { "%.1f%%".format(it) } ?: "unavailable"}"
            } ?: "Steering status unavailable.",
            style = MaterialTheme.typography.bodySmall, color = AudiMuted
        )
        Text("Command + is right; estimated angle + is left (REP-103). Angle commands are unavailable.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
    }
}

@Composable private fun VerticalThrottleStick(value: Float, enabled: Boolean, modifier: Modifier = Modifier, change: (Float) -> Unit) = Column(modifier, horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.Center) {
    Text("Throttle", style = MaterialTheme.typography.titleMedium)
    Text(if (enabled) "Forward ▲ / Reverse ▼" else "${if (value == 0f) "Disabled or locked" else "Neutralizing"}", style = MaterialTheme.typography.bodySmall, color = if (enabled) AudiMuted else AudiAmber)
    Canvas(Modifier.widthIn(max = 150.dp).fillMaxHeight(.82f).width(118.dp).pointerInput(enabled) {
        if (enabled) detectDragGestures(
            onDragStart = { point -> change(((size.height / 2f - point.y) / (size.height / 2f) * 20f).coerceIn(-20f, 20f)) },
            onDragEnd = { change(0f) }, onDragCancel = { change(0f) },
        ) { pointer, _ -> pointer.consume(); change(((size.height / 2f - pointer.position.y) / (size.height / 2f) * 20f).coerceIn(-20f, 20f)) }
    }) {
        val center = size.height / 2f; val trackX = size.width / 2f; val knobY = center - value / 20f * size.height * .36f
        drawRoundRect(Color(0xff303743), Offset(trackX - 17f, size.height * .07f), androidx.compose.ui.geometry.Size(34f, size.height * .86f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(17f, 17f))
        drawLine(AudiMuted.copy(alpha = .6f), Offset(trackX - 32f, center), Offset(trackX + 32f, center), 2f)
        drawCircle(if (enabled) AudiBlue else Color.Gray, 29f, Offset(trackX, knobY))
    }
    Text("${"%.1f".format(value)}%", style = MaterialTheme.typography.titleMedium)
}

@Composable private fun HorizontalSteeringStick(value: Float, enabled: Boolean, limit: Float, modifier: Modifier = Modifier, change: (Float) -> Unit) = Column(modifier, horizontalAlignment = Alignment.CenterHorizontally, verticalArrangement = Arrangement.Center) {
    Text("Steering", style = MaterialTheme.typography.titleMedium)
    Text(if (enabled) "Left ◀ / Right ▶ • ±${"%.0f".format(limit)}%" else "Disabled until live limit, lease + explicit arm", style = MaterialTheme.typography.bodySmall, color = if (enabled) AudiMuted else AudiAmber)
    Canvas(Modifier.fillMaxWidth(.94f).height(132.dp).pointerInput(enabled) {
        if (enabled) detectDragGestures(
            onDragStart = { point -> change(((point.x - size.width / 2f) / (size.width / 2f) * limit).coerceIn(-limit, limit)) },
            onDragEnd = { change(0f) }, onDragCancel = { change(0f) },
        ) { pointer, _ -> pointer.consume(); change(((pointer.position.x - size.width / 2f) / (size.width / 2f) * limit).coerceIn(-limit, limit)) }
    }) {
        val center = size.width / 2f; val trackY = size.height / 2f; val knobX = center + if (limit > 0f) value / limit * size.width * .40f else 0f
        drawRoundRect(Color(0xff303743), Offset(size.width * .07f, trackY - 17f), androidx.compose.ui.geometry.Size(size.width * .86f, 34f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(17f, 17f))
        drawLine(AudiMuted.copy(alpha = .6f), Offset(center, trackY - 32f), Offset(center, trackY + 32f), 2f)
        drawCircle(if (enabled) AudiGreen else Color.Gray, 29f, Offset(knobX, trackY))
    }
    Text("${"%.1f".format(value)}%", style = MaterialTheme.typography.titleMedium)
}

@Composable private fun TelemetryScreen(vehicle: VehicleModel) { val data = vehicle.telemetry; Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) { Text("Live telemetry", style = MaterialTheme.typography.headlineSmall); ConnectionHealthCard(vehicle); StatusCard("Controller", if (data.controllerFault) "FAULT reported: ${data.actuationState}" else "State: ${data.actuationState}", !data.controllerFault && data.connection["actuation"] == true); UltrasonicVehicleCard(data.ultrasonic, data.telemetryAgeS["ultrasonic"]); BatteryCards(data.battery); ImuInstrumentCard(data); WheelMonitorCard(data); LineGraphCard("IMU acceleration (m/s²)", vehicle.imuHistory, listOf(AudiRed, AudiGreen, AudiBlue), 0..2); LineGraphCard("IMU angular velocity (rad/s)", vehicle.imuHistory, listOf(AudiRed, AudiGreen, AudiBlue), 3..5); LineGraphCard("Raw wheel tach counts", vehicle.wheelHistory, listOf(AudiBlue, Color(0xffFFD180)), 0..1); DataGroup("Connection / frequency", data.connection.map { (key, value) -> "$key: ${if (value) "online" else "waiting"} • ${"%.1f".format(data.frequencies[key] ?: 0.0)} Hz • age ${data.telemetryAgeS[key]?.let { "%.2fs".format(it) } ?: "unavailable"}" }); if (data.diagnostics.isNotEmpty()) DataGroup("Diagnostics", data.diagnostics) } }
@Composable private fun LightsScreen(vehicle: VehicleModel) = Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState())) { Text("Lights", style = MaterialTheme.typography.headlineSmall); Spacer(Modifier.height(10.dp)); AutomotiveLightsCard(vehicle.telemetry.lights, vehicle.lightRequestState, vehicle::setLight) }
@Composable private fun SystemScreen(vehicle: VehicleModel) { val data = vehicle.telemetry; Column(Modifier.fillMaxSize().padding(18.dp).verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) { Text("System monitoring", style = MaterialTheme.typography.headlineSmall); ConnectionHealthCard(vehicle); StatusCard("Controller fault", if (data.controllerFault) "FAULT: ${data.actuationState}" else "No controller FAULT reported in latest telemetry", !data.controllerFault); StatusCard("Emergency stop", vehicle.eStopStatus, false); DataGroup("Control lease", listOf("owner: ${data.control.owner ?: "none"}", "session: ${data.control.sessionId ?: "none"}", "lease remaining: ${data.control.leaseRemainingS ?: "unavailable"}", "last sequence: ${data.control.lastSeq ?: "unavailable"}", "controller source: ${data.control.controllerSource ?: "unavailable"}", "last event: ${data.control.lastEvent ?: "unavailable"}")); if (data.systemMetrics.isNotEmpty()) DataGroup("Jetson metrics", data.systemMetrics.map { (key, value) -> "$key: $value" }) else DataGroup("Jetson metrics", listOf("CPU: unavailable", "GPU: unavailable", "RAM: unavailable", "Temperature: unavailable", "Storage: unavailable", "Network latency: unavailable")); DataGroup("Availability", listOf("Front camera: ${data.cameraFront}", "Rear camera: ${data.cameraRear}", "LiDAR: ${data.lidar}")); OutlinedButton(onClick = vehicle::resetFault, enabled = vehicle.hasLease && data.controllerFault, modifier = Modifier.fillMaxWidth()) { Text("Reset recoverable fault (operator action)") } } }
