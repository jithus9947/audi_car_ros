package com.audiros.control

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.input.pointer.changedToUpIgnoreConsumed
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sign
import kotlin.math.sin

private const val THROTTLE_DEAD_ZONE = .03f
private const val STEERING_DEAD_ZONE = .02f

/**
 * The drive page deliberately has no scrolling. Both touch canvases are placed in a parent with a
 * measured height, so their input geometry cannot collapse when the page is embedded in Scaffold.
 */
@Composable
fun RcDriveDashboard(
    throttle: Float,
    steering: Float,
    throttleLimit: Float,
    steeringLimit: Float,
    steeringEnabled: Boolean,
    throttleEnabled: Boolean,
    state: String,
    reason: String?,
    drivingReady: Boolean,
    motionStatus: String,
    emergencyStopActive: Boolean,
    eStopStatus: String,
    throttleLocked: Boolean,
    command: BackendCommand,
    steeringState: BackendSteering?,
    speed: BackendSpeed,
    ages: Map<String, Double?>,
    onThrottle: (Float) -> Unit,
    onSteering: (Float) -> Unit,
    onNeutral: () -> Unit,
    recoveryInProgress: Boolean,
    recoveryStatus: String,
    recoveryAvailable: Boolean,
    onReactivateController: () -> Unit,
    onEmergencyStop: () -> Unit,
) {
    BoxWithConstraints(Modifier.fillMaxSize().padding(horizontal = 12.dp, vertical = 10.dp)) {
        val landscape = maxWidth > maxHeight
        val twoColumn = maxWidth >= 350.dp
        val reserved = if (landscape) 158.dp else 184.dp
        val controlHeight = (maxHeight - reserved).coerceAtMost(440.dp)
        val usable = twoColumn && controlHeight >= if (landscape) 190.dp else 280.dp
        val controllerReady = drivingReady

        Column(Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Row(Modifier.fillMaxWidth().heightIn(min = 68.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                RcSummaryCard(
                    title = "MEASURED SPEED",
                    value = measuredSpeedText(speed.vehicleMps, ages["speed_vehicle"]),
                    detail = measuredSpeedDetail(speed.vehicleMps, ages["speed_vehicle"]),
                    modifier = Modifier.weight(1f),
                )
                RcSummaryCard(
                    title = "THROTTLE LIMIT",
                    value = if (throttleLimit > 0f) "±${"%.1f".format(throttleLimit)}%" else "—",
                    detail = when {
                        emergencyStopActive -> "Recovery required"
                        !controllerReady -> reason ?: "Controller unavailable"
                        throttleLocked -> "Backend throttle lock active"
                        else -> "Dynamic backend limit"
                    },
                    healthy = controllerReady && !throttleLocked && !emergencyStopActive,
                    modifier = Modifier.weight(.78f),
                )
            }
            Text(
                when {
                    emergencyStopActive -> "Emergency stop active — driving controls remain disabled until confirmed controller recovery."
                    !controllerReady -> reason ?: "Controller is not ready or neutral handshake is pending; driving controls are disabled."
                    throttleLocked -> "Steering is available. Backend throttle lock remains active."
                    else -> "Ready for fresh touch input • controller timeout protections active"
                },
                style = MaterialTheme.typography.labelMedium,
                color = if (controllerReady) AudiMuted else AudiAmber,
                maxLines = 1,
            )
            Text(motionStatus, style = MaterialTheme.typography.bodySmall, color = if (emergencyStopActive) AudiRed else AudiMuted, maxLines = 2)

            if (emergencyStopActive || state.equals("stopped", ignoreCase = true)) {
                EmergencyRecoveryCard(
                    eStopStatus, recoveryStatus, recoveryInProgress, recoveryAvailable,
                    onReactivateController, onEmergencyStop,
                )
            }

            if (usable) {
                Row(
                    Modifier.fillMaxWidth().height(controlHeight),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                ) {
                    RcThrottlePanel(
                        value = throttle,
                        limit = throttleLimit,
                        enabled = throttleEnabled && !emergencyStopActive,
                        modifier = Modifier.weight(.34f).fillMaxHeight(),
                        onChange = onThrottle,
                    )
                    RcSteeringPanel(
                        value = steering,
                        limit = steeringLimit,
                        enabled = steeringEnabled && !emergencyStopActive,
                        steering = steeringState,
                        command = command,
                        modifier = Modifier.weight(.66f).fillMaxHeight(),
                        onChange = onSteering,
                    )
                }
            } else {
                Card(
                    modifier = Modifier.fillMaxWidth().weight(1f),
                    colors = CardDefaults.cardColors(containerColor = AudiPanelRaised),
                ) {
                    Column(
                        Modifier.fillMaxSize().padding(18.dp),
                        horizontalAlignment = Alignment.CenterHorizontally,
                        verticalArrangement = Arrangement.Center,
                    ) {
                        Text("Driving controls need more display space", style = MaterialTheme.typography.titleMedium)
                        Text(
                            "Rotate the device or reduce display/font scaling. Motion controls stay disabled rather than shrinking into unsafe touch targets.",
                            style = MaterialTheme.typography.bodyMedium,
                            color = AudiMuted,
                        )
                    }
                }
            }

            Button(
                onClick = onNeutral,
                modifier = Modifier.fillMaxWidth().padding(top = 8.dp).heightIn(min = 50.dp),
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xff465A78), contentColor = Color.White),
            ) { Text("NEUTRAL", style = MaterialTheme.typography.titleMedium) }
            Text(
                "Each axis springs back independently. + steering is right; estimated road-wheel angle + is left (REP-103).",
                style = MaterialTheme.typography.bodySmall,
                color = AudiMuted,
                maxLines = 1,
            )
        }
    }
}

@Composable
private fun RcSummaryCard(title: String, value: String, detail: String, modifier: Modifier, healthy: Boolean? = null) = Card(
    modifier = modifier,
    colors = CardDefaults.cardColors(containerColor = AudiPanelRaised),
) {
    Column(Modifier.padding(horizontal = 12.dp, vertical = 8.dp), verticalArrangement = Arrangement.spacedBy(1.dp)) {
        Text(title, style = MaterialTheme.typography.labelLarge, color = AudiMuted, maxLines = 1)
        Text(
            value,
            style = MaterialTheme.typography.titleLarge,
            color = when (healthy) { true -> AudiGreen; false -> AudiAmber; null -> Color.White },
            maxLines = 1,
        )
        Text(detail, style = MaterialTheme.typography.bodySmall, color = AudiMuted, maxLines = 1)
    }
}

@Composable
private fun EmergencyRecoveryCard(
    status: String,
    progress: String,
    running: Boolean,
    connected: Boolean,
    onReactivate: () -> Unit,
    onEmergencyStop: () -> Unit,
) {
    var showConfirmation by remember { mutableStateOf(false) }
    if (showConfirmation) {
        var propulsionOff by remember { mutableStateOf(false) }
        var stationary by remember { mutableStateOf(false) }
        var areaSafe by remember { mutableStateOf(false) }
        var otherProgramsClosed by remember { mutableStateOf(false) }
        AlertDialog(
            onDismissRequest = { showConfirmation = false },
            title = { Text("Reactivate Controller") },
            text = {
                Column(Modifier.heightIn(max = 400.dp).verticalScroll(rememberScrollState()),
                    verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text("This phone will stop and restart only the actuator controller over authenticated SSH. Keep propulsion OFF throughout recovery.")
                    listOf(
                        Triple("Physical propulsion switch is OFF", propulsionOff, { value: Boolean -> propulsionOff = value }),
                        Triple("Vehicle is stationary", stationary, { value: Boolean -> stationary = value }),
                        Triple("Area is safe and physical cutoff accessible", areaSafe, { value: Boolean -> areaSafe = value }),
                        Triple("Other driving programs are closed", otherProgramsClosed, { value: Boolean -> otherProgramsClosed = value }),
                    ).forEach { (label, checked, change) ->
                        Row(verticalAlignment = Alignment.CenterVertically) {
                            Checkbox(checked, change, enabled = !running)
                            Text(label, style = MaterialTheme.typography.bodyMedium, modifier = Modifier.weight(1f))
                        }
                    }
                    if (running) LinearProgressIndicator(Modifier.fillMaxWidth())
                    Text(progress.ifBlank { status }, style = MaterialTheme.typography.bodySmall)
                    Text("Ready/neutral acknowledgement is not proof of physical stopping. No motion resumes automatically.",
                        style = MaterialTheme.typography.bodySmall, color = AudiAmber)
                }
            },
            confirmButton = {
                Button(
                    enabled = connected && !running && propulsionOff && stationary && areaSafe && otherProgramsClosed,
                    onClick = {
                        onReactivate()
                        // Any retry requires explicit safety confirmation again.
                        propulsionOff = false; stationary = false; areaSafe = false; otherProgramsClosed = false
                    },
                ) { Text(if (running) "Recovering…" else "Reactivate Controller") }
            },
            dismissButton = {
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    // Always outside the scrolling content: the modal cannot hide E-stop.
                    Button(onClick = onEmergencyStop,
                        colors = ButtonDefaults.buttonColors(containerColor = AudiRed, contentColor = Color.White)) {
                        Text("E-STOP")
                    }
                    TextButton(onClick = { showConfirmation = false }) { Text("Close") }
                }
            },
        )
    }
    Card(
    colors = CardDefaults.cardColors(containerColor = Color(0xff4A2025)),
) {
    Column(Modifier.padding(12.dp), verticalArrangement = Arrangement.spacedBy(5.dp)) {
        Text("E-STOP RECOVERY REQUIRED", style = MaterialTheme.typography.titleSmall, color = Color.White)
        Text(
            if (running) progress.lineSequence().lastOrNull().orEmpty()
            else "Propulsion OFF and vehicle stationary. Confirm safety to restart the controller from this phone.",
            style = MaterialTheme.typography.bodySmall,
            color = Color(0xffF1D7D8),
        )
        Button(
            onClick = { showConfirmation = true },
            enabled = connected || running || progress.isNotBlank(),
            colors = ButtonDefaults.buttonColors(containerColor = Color(0xff7A3A40), contentColor = Color.White),
        ) { Text(if (running) "View recovery progress" else "Reactivate Controller") }
        if (!connected) Text("Reconnect SSH to enable recovery.", style = MaterialTheme.typography.bodySmall)
    }
    }
}

@Composable
private fun RcThrottlePanel(
    value: Float,
    limit: Float,
    enabled: Boolean,
    modifier: Modifier,
    onChange: (Float) -> Unit,
) = Card(modifier = modifier, colors = CardDefaults.cardColors(containerColor = AudiPanelRaised)) {
    val density = LocalDensity.current
    val handleWidth = with(density) { 56.dp.toPx() }
    val handleHeight = with(density) { 44.dp.toPx() }
    val handleRadius = with(density) { 12.dp.toPx() }
    Column(Modifier.fillMaxSize().padding(horizontal = 10.dp, vertical = 9.dp), horizontalAlignment = Alignment.CenterHorizontally) {
        Text("THROTTLE", style = MaterialTheme.typography.titleMedium)
        Text("${"%.1f".format(value)}%", style = MaterialTheme.typography.headlineMedium)
        Text(
            if (enabled) "SPRING-CENTRED • BACKEND LIMIT ACTIVE" else if (limit <= 0f) "WAITING FOR DYNAMIC LIMIT" else "LOCKED / DISABLED",
            style = MaterialTheme.typography.labelSmall,
            color = if (enabled) AudiMuted else AudiAmber,
            maxLines = 1,
        )
        Text("FORWARD", style = MaterialTheme.typography.labelMedium, color = AudiGreen)
        Canvas(
            Modifier
                .fillMaxWidth()
                .weight(1f, fill = true)
                .clipToBounds()
                .axisPointerInput(enabled, limit, onChange) { point, canvasSize ->
                    throttleFromPoint(point.y, canvasSize.height.toFloat(), limit, handleHeight)
                },
        ) {
            val geometry = throttleGeometry(size.width, size.height, handleWidth, handleHeight)
            val trackWidth = geometry.trackRight - geometry.trackLeft
            val normalized = if (limit > 0f) (value / limit).coerceIn(-1f, 1f) else 0f
            val knobCenterY = geometry.centerY - normalized * geometry.halfTravel
            drawRoundRect(
                color = Color(0xff0D1219),
                topLeft = Offset(geometry.trackLeft, geometry.trackTop),
                size = Size(trackWidth, geometry.trackBottom - geometry.trackTop),
                cornerRadius = CornerRadius(trackWidth / 2f, trackWidth / 2f),
            )
            drawRoundRect(
                color = Color(0xff516177),
                topLeft = Offset(geometry.trackLeft, geometry.trackTop),
                size = Size(trackWidth, geometry.trackBottom - geometry.trackTop),
                cornerRadius = CornerRadius(trackWidth / 2f, trackWidth / 2f),
                style = Stroke(2f),
            )
            repeat(5) { index ->
                val y = geometry.trackTop + (geometry.trackBottom - geometry.trackTop) * index / 4f
                val tickColor = if (index == 2) Color(0xffD4E1F8) else AudiMuted.copy(alpha = .65f)
                drawLine(tickColor, Offset(geometry.trackLeft - handleWidth * .36f, y), Offset(geometry.trackLeft - 8f, y), if (index == 2) 3.5f else 2f)
                drawLine(tickColor, Offset(geometry.trackRight + 8f, y), Offset(geometry.trackRight + handleWidth * .36f, y), if (index == 2) 3.5f else 2f)
            }
            drawLine(Color(0xffD4E1F8), Offset(geometry.trackLeft - handleWidth * .46f, geometry.centerY), Offset(geometry.trackRight + handleWidth * .46f, geometry.centerY), 3f)
            val handleColor = when {
                !enabled -> Color(0xff606A78)
                value < 0f -> Color(0xffC58A4F)
                else -> Color(0xff85AAF1)
            }
            drawRoundRect(
                color = handleColor,
                topLeft = Offset(size.width / 2f - handleWidth / 2f, knobCenterY - handleHeight / 2f),
                size = Size(handleWidth, handleHeight),
                cornerRadius = CornerRadius(handleRadius, handleRadius),
            )
            drawRoundRect(
                color = Color(0xffDDE8FF),
                topLeft = Offset(size.width / 2f - handleWidth / 2f, knobCenterY - handleHeight / 2f),
                size = Size(handleWidth, handleHeight),
                cornerRadius = CornerRadius(handleRadius, handleRadius),
                style = Stroke(2f),
            )
            repeat(3) { line ->
                val y = knobCenterY + (line - 1) * handleHeight * .19f
                drawLine(Color(0xff334663), Offset(size.width / 2f - handleWidth * .24f, y), Offset(size.width / 2f + handleWidth * .24f, y), 2.5f)
            }
        }
        Text("REVERSE", style = MaterialTheme.typography.labelMedium, color = Color(0xffEAB56B))
        Text(
            if (enabled) "±${"%.1f".format(limit)}% • releases to neutral" else "Throttle remains backend-controlled",
            style = MaterialTheme.typography.bodySmall,
            color = AudiMuted,
            maxLines = 1,
        )
    }
}

@Composable
private fun RcSteeringPanel(
    value: Float,
    limit: Float,
    enabled: Boolean,
    steering: BackendSteering?,
    command: BackendCommand,
    modifier: Modifier,
    onChange: (Float) -> Unit,
) = Card(modifier = modifier, colors = CardDefaults.cardColors(containerColor = AudiPanelRaised)) {
    Column(Modifier.fillMaxSize().padding(horizontal = 12.dp, vertical = 9.dp), horizontalAlignment = Alignment.CenterHorizontally) {
        Text("STEERING", style = MaterialTheme.typography.titleMedium)
        Text("${"%.1f".format(value)}%", style = MaterialTheme.typography.headlineMedium)
        Text(if (enabled) "LEFT   ←     →   RIGHT" else "DISABLED UNTIL CONTROLLER READY", style = MaterialTheme.typography.labelSmall, color = if (enabled) AudiMuted else AudiAmber)
        Canvas(
            Modifier
                .fillMaxWidth()
                .weight(1f, fill = true)
                .clipToBounds()
                .axisPointerInput(enabled, limit, onChange) { point, canvasSize ->
                    steeringFromPoint(point.x, canvasSize.width.toFloat(), limit)
                },
        ) {
            val center = Offset(size.width / 2f, size.height / 2f)
            val radius = (min(size.width, size.height) * .42f).coerceAtLeast(1f)
            val rimWidth = radius * .16f
            val hubRadius = radius * .30f
            val rotation = if (limit > 0f) (value / limit).coerceIn(-1f, 1f) * 120f else 0f
            drawCircle(Color(0xff10161F), radius + rimWidth * .55f, center)
            rotate(rotation, center) {
                drawCircle(if (enabled) Color(0xff768398) else Color(0xff596474), radius, center, style = Stroke(rimWidth))
                val spokeLength = radius * .75f
                listOf(-90f, 30f, 150f).forEach { degrees ->
                    val radians = Math.toRadians(degrees.toDouble())
                    val end = Offset(center.x + cos(radians).toFloat() * spokeLength, center.y + sin(radians).toFloat() * spokeLength)
                    drawLine(if (enabled) Color(0xff8493A9) else Color(0xff606A78), center, end, rimWidth * .60f)
                }
                drawRoundRect(AudiBlue, Offset(center.x - rimWidth * .38f, center.y - radius - rimWidth * .48f), Size(rimWidth * .76f, rimWidth * .36f), CornerRadius(rimWidth * .18f, rimWidth * .18f))
            }
            drawCircle(Color(0xff344156), hubRadius, center)
            drawCircle(Color(0xffB3C4DE), hubRadius, center, style = Stroke(3f))
            drawCircle(if (enabled) AudiBlue else AudiMuted, hubRadius * .23f, center)
        }
        val angle = steering?.takeIf { it.angleEstimateDeg != null && it.angleEstimateRad != null }
        Text(
            angle?.let { "Estimated ${"%.1f".format(it.angleEstimateDeg)}° / ${"%.3f".format(it.angleEstimateRad)} rad" }
                ?: "Estimated angle unavailable outside preliminary range",
            style = MaterialTheme.typography.bodySmall,
            color = AudiMuted,
            maxLines = 1,
        )
        Text(
            "Requested ${"%.1f".format(value)}% • backend ${command.steeringPercent?.let { "%.1f%%".format(it) } ?: "—"}",
            style = MaterialTheme.typography.bodySmall,
            color = AudiMuted,
            maxLines = 1,
        )
    }
}

/**
 * Each Canvas owns exactly one pointer ID. A second finger landing on the other Canvas therefore
 * cannot replace this axis, and releasing either pointer neutralizes only its own axis.
 */
private fun Modifier.axisPointerInput(
    enabled: Boolean,
    limit: Float,
    onChange: (Float) -> Unit,
    mapPoint: (Offset, IntSize) -> Float,
): Modifier = pointerInput(enabled, limit) {
    if (!enabled || limit <= 0f) return@pointerInput
    awaitEachGesture {
        val down = awaitFirstDown(requireUnconsumed = false)
        val activePointerId = down.id
        try {
            onChange(mapPoint(down.position, size))
            while (true) {
                val event = awaitPointerEvent()
                val change = event.changes.firstOrNull { it.id == activePointerId } ?: continue
                if (change.changedToUpIgnoreConsumed()) break
                onChange(mapPoint(change.position, size))
            }
        } finally {
            onChange(0f)
        }
    }
}

private data class ThrottleGeometry(
    val trackLeft: Float,
    val trackRight: Float,
    val trackTop: Float,
    val trackBottom: Float,
    val centerY: Float,
    val halfTravel: Float,
)

private fun throttleGeometry(width: Float, height: Float, handleWidth: Float, handleHeight: Float): ThrottleGeometry {
    val safeHeight = max(height, 1f)
    val trackWidth = min(width * .36f, handleWidth * .56f).coerceAtLeast(1f)
    val top = safeHeight * .08f
    val bottom = (safeHeight * .92f).coerceAtLeast(top + 1f)
    val left = width / 2f - trackWidth / 2f
    return ThrottleGeometry(left, left + trackWidth, top, bottom, (top + bottom) / 2f, max((bottom - top - handleHeight) / 2f, 1f))
}

/** Same signed mapping used for pointer input and rendering; a 3% centre dead zone is rescaled. */
internal fun throttleFromPoint(y: Float, height: Float, limit: Float, handleHeight: Float = 0f): Float {
    if (height <= 1f || limit <= 0f) return 0f
    val trackTop = height * .08f
    val trackBottom = height * .92f
    val centerY = (trackTop + trackBottom) / 2f
    val halfTravel = max((trackBottom - trackTop - handleHeight) / 2f, 1f)
    val raw = ((centerY - y) / halfTravel).coerceIn(-1f, 1f)
    return rescaleDeadZone(raw, THROTTLE_DEAD_ZONE) * limit
}

internal fun steeringFromPoint(x: Float, width: Float, limit: Float): Float {
    if (width <= 1f || limit <= 0f) return 0f
    val raw = ((x - width / 2f) / max(width / 2f, 1f)).coerceIn(-1f, 1f)
    return rescaleDeadZone(raw, STEERING_DEAD_ZONE) * limit
}

private fun rescaleDeadZone(raw: Float, deadZone: Float): Float {
    val magnitude = abs(raw)
    if (magnitude <= deadZone) return 0f
    return raw.sign * ((magnitude - deadZone) / (1f - deadZone)).coerceIn(0f, 1f)
}

private fun commandValue(value: Double?): String = value?.let { "%.1f%%".format(it) } ?: "—"

private fun measuredSpeedText(value: Double?, ageS: Double?): String = when {
    value == null || !value.isFinite() || ageS == null || ageS > .5 -> "—"
    else -> "%.2f m/s • %.2f km/h".format(value, value * 3.6)
}
private fun measuredSpeedDetail(value: Double?, ageS: Double?): String = when {
    value == null || !value.isFinite() -> "No valid encoder measurement"
    ageS == null || ageS > .5 -> "Stale measurement — last value hidden"
    abs(value) <= .001 -> "Measured stationary state"
    value > 0.0 -> "Measured forward motion"
    else -> "Measured reverse motion"
}
