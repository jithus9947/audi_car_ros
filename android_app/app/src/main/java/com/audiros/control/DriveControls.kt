package com.audiros.control

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.detectDragGestures
import androidx.compose.foundation.layout.*
import androidx.compose.material3.*
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.unit.dp
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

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
    throttleLocked: Boolean,
    command: BackendCommand,
    steeringState: BackendSteering?,
    speed: BackendSpeed,
    ages: Map<String, Double?>,
    onThrottle: (Float) -> Unit,
    onSteering: (Float) -> Unit,
    onNeutral: () -> Unit,
) {
    BoxWithConstraints(Modifier.fillMaxSize().padding(14.dp)) {
        val landscape = maxWidth > maxHeight
        val controllerReady = state.equals("ready", ignoreCase = true)
        Column(Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                RcSummaryCard(
                    title = "Measured speed",
                    value = measuredSpeedText(speed.vehicleMps, ages["speed_vehicle"]),
                    detail = measuredSpeedDetail(speed.vehicleMps, ages["speed_vehicle"]),
                    modifier = Modifier.weight(1f),
                )
                RcSummaryCard(
                    title = "Controller",
                    value = state.replaceFirstChar { it.uppercase() },
                    detail = reason ?: when {
                        !controllerReady -> "Driving unavailable"
                        throttleLocked -> "Steering ready • throttle locked"
                        else -> "Ready for fresh touch input"
                    },
                    healthy = controllerReady,
                    modifier = Modifier.weight(1f),
                )
            }
            if (landscape) {
                Row(Modifier.fillMaxWidth().weight(1f), horizontalArrangement = Arrangement.spacedBy(14.dp)) {
                    RcThrottlePanel(throttle, throttleLimit, throttleEnabled, Modifier.weight(.47f).fillMaxHeight(), onThrottle)
                    RcSteeringPanel(steering, steeringLimit, steeringEnabled, steeringState, command, Modifier.weight(.53f).fillMaxHeight(), onSteering)
                }
            } else {
                Column(Modifier.fillMaxWidth().weight(1f), verticalArrangement = Arrangement.spacedBy(12.dp)) {
                    RcThrottlePanel(throttle, throttleLimit, throttleEnabled, Modifier.fillMaxWidth().weight(1f), onThrottle)
                    RcSteeringPanel(steering, steeringLimit, steeringEnabled, steeringState, command, Modifier.fillMaxWidth().weight(1f), onSteering)
                }
            }
            Button(
                onClick = onNeutral,
                modifier = Modifier.fillMaxWidth().height(54.dp),
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xff3B495E), contentColor = Color.White),
            ) { Text("NEUTRAL", style = MaterialTheme.typography.titleMedium) }
            Text(
                "Each touch axis springs back independently. Release both axes to send neutral. + steering is right; estimated angle + is left (REP-103).",
                style = MaterialTheme.typography.bodySmall, color = AudiMuted,
            )
        }
    }
}

@Composable
private fun RcSummaryCard(title: String, value: String, detail: String, modifier: Modifier, healthy: Boolean? = null) = Card(
    modifier = modifier,
    colors = CardDefaults.cardColors(containerColor = AudiPanelRaised),
) {
    Column(Modifier.padding(horizontal = 13.dp, vertical = 10.dp), verticalArrangement = Arrangement.spacedBy(3.dp)) {
        Text(title, style = MaterialTheme.typography.labelLarge, color = AudiMuted)
        Text(value, style = MaterialTheme.typography.titleLarge, color = when (healthy) { true -> AudiGreen; false -> AudiAmber; null -> Color.White })
        Text(detail, style = MaterialTheme.typography.bodySmall, color = AudiMuted, maxLines = 2)
    }
}

@Composable
private fun RcThrottlePanel(value: Float, limit: Float, enabled: Boolean, modifier: Modifier, onChange: (Float) -> Unit) = Card(
    modifier = modifier,
    colors = CardDefaults.cardColors(containerColor = AudiPanelRaised),
) {
    Column(Modifier.fillMaxSize().padding(14.dp), horizontalAlignment = Alignment.CenterHorizontally) {
        Text("THROTTLE", style = MaterialTheme.typography.titleLarge)
        Text("${"%.1f".format(value)}%", style = MaterialTheme.typography.displayMedium)
        Text(if (enabled) "FORWARD" else if (limit <= 0f) "WAITING FOR LIMIT" else "LOCKED / DISABLED", color = if (enabled) AudiMuted else AudiAmber)
        Canvas(
            Modifier.fillMaxWidth().weight(1f).heightIn(min = 190.dp).pointerInput(enabled, limit) {
                if (enabled && limit > 0f) detectDragGestures(
                    onDragStart = { point -> onChange(throttleFromPoint(point.y, size.height.toFloat(), limit)) },
                    onDragEnd = { onChange(0f) }, onDragCancel = { onChange(0f) },
                ) { pointer, _ -> onChange(throttleFromPoint(pointer.position.y, size.height.toFloat(), limit)) }
            },
        ) {
            val centerY = size.height / 2f
            val trackWidth = min(size.width * .30f, 96f)
            val trackLeft = size.width / 2f - trackWidth / 2f
            val trackTop = size.height * .08f
            val trackHeight = size.height * .84f
            val knobY = centerY - if (limit > 0f) value / limit * trackHeight * .42f else 0f
            drawRoundRect(Color(0xff090D13), Offset(trackLeft, trackTop), Size(trackWidth, trackHeight), cornerRadius = androidx.compose.ui.geometry.CornerRadius(trackWidth / 2f, trackWidth / 2f))
            repeat(5) { index ->
                val y = trackTop + trackHeight * (.10f + index * .20f)
                drawLine(AudiMuted.copy(alpha = .65f), Offset(trackLeft - 32f, y), Offset(trackLeft - 12f, y), 4f)
                drawLine(AudiMuted.copy(alpha = .65f), Offset(trackLeft + trackWidth + 12f, y), Offset(trackLeft + trackWidth + 32f, y), 4f)
            }
            drawLine(AudiMuted.copy(alpha = .8f), Offset(trackLeft - 42f, centerY), Offset(trackLeft + trackWidth + 42f, centerY), 3f)
            val knobHeight = min(trackHeight * .26f, 74f)
            drawRoundRect(if (enabled) Color(0xff9BA9BF) else Color(0xff626A77), Offset(trackLeft - trackWidth * .36f, knobY - knobHeight / 2f), Size(trackWidth * 1.72f, knobHeight), cornerRadius = androidx.compose.ui.geometry.CornerRadius(22f, 22f))
            drawRoundRect(Color(0xffCBD7EB), Offset(trackLeft - trackWidth * .36f, knobY - knobHeight / 2f), Size(trackWidth * 1.72f, knobHeight), cornerRadius = androidx.compose.ui.geometry.CornerRadius(22f, 22f), style = Stroke(3f))
            repeat(3) { line -> drawLine(Color(0xff425068), Offset(trackLeft - trackWidth * .08f, knobY - 12f + line.toFloat() * 12f), Offset(trackLeft + trackWidth * 1.08f, knobY - 12f + line.toFloat() * 12f), 4f) }
        }
        Text("REVERSE", color = AudiMuted)
        Text(if (enabled) "Requested ${"%.1f".format(value)}% / limit ±${"%.1f".format(limit)}%" else "Throttle remains backend-controlled", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
    }
}

@Composable
private fun RcSteeringPanel(value: Float, limit: Float, enabled: Boolean, steering: BackendSteering?, command: BackendCommand, modifier: Modifier, onChange: (Float) -> Unit) = Card(
    modifier = modifier,
    colors = CardDefaults.cardColors(containerColor = AudiPanelRaised),
) {
    Column(Modifier.fillMaxSize().padding(14.dp), horizontalAlignment = Alignment.CenterHorizontally) {
        Text("STEERING", style = MaterialTheme.typography.titleLarge)
        Text("${"%.1f".format(value)}%", style = MaterialTheme.typography.displayMedium)
        Text(if (enabled) "LEFT  ←   →  RIGHT" else "DISABLED UNTIL CONTROLLER READY", color = if (enabled) AudiMuted else AudiAmber)
        Canvas(
            Modifier.fillMaxWidth().weight(1f).heightIn(min = 190.dp).pointerInput(enabled, limit) {
                if (enabled && limit > 0f) detectDragGestures(
                    onDragStart = { point -> onChange(steeringFromPoint(point.x, size.width.toFloat(), limit)) },
                    onDragEnd = { onChange(0f) }, onDragCancel = { onChange(0f) },
                ) { pointer, _ -> onChange(steeringFromPoint(pointer.position.x, size.width.toFloat(), limit)) }
            },
        ) {
            val center = Offset(size.width / 2f, size.height / 2f)
            val radius = min(size.width, size.height) * .38f
            val wheelColor = if (enabled) Color(0xff8996AA) else Color(0xff606A78)
            drawCircle(Color(0xff111720), radius, center)
            drawCircle(wheelColor, radius, center, style = Stroke(radius * .18f))
            val turn = if (limit > 0f) value / limit * .62f else 0f
            val spokeLength = radius * .72f
            val spokeEnd = listOf(-1.57f + turn, .52f + turn, 2.62f + turn).map { angle ->
                Offset(center.x + kotlin.math.cos(angle) * spokeLength, center.y + kotlin.math.sin(angle) * spokeLength)
            }
            spokeEnd.forEach { end -> drawLine(wheelColor, center, end, radius * .13f) }
            drawCircle(Color(0xff354154), radius * .25f, center)
            drawCircle(Color(0xffB8C6DD), radius * .25f, center, style = Stroke(3f))
            val markerX = center.x + turn / .62f * radius * .72f
            drawRoundRect(AudiBlue, Offset(markerX - 24f, center.y - radius - 6f), Size(48f, 13f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(7f, 7f))
        }
        val angle = steering?.takeIf { it.angleEstimateDeg != null && it.angleEstimateRad != null }
        Text(
            angle?.let { "Estimated ${"%.1f".format(it.angleEstimateDeg)}° / ${"%.3f".format(it.angleEstimateRad)} rad" }
                ?: "Estimated angle unavailable outside preliminary range",
            style = MaterialTheme.typography.bodySmall, color = AudiMuted,
        )
        Text("Requested ${"%.1f".format(value)}% • backend ${command.steeringPercent?.let { "%.1f%%".format(it) } ?: "—"}", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
    }
}

private fun throttleFromPoint(y: Float, height: Float, limit: Float): Float =
    ((height / 2f - y) / max(height / 2f, 1f) * limit).coerceIn(-limit, limit)
private fun steeringFromPoint(x: Float, width: Float, limit: Float): Float =
    ((x - width / 2f) / max(width / 2f, 1f) * limit).coerceIn(-limit, limit)

private fun measuredSpeedText(value: Double?, ageS: Double?): String = when {
    value == null || !value.isFinite() || ageS == null || ageS > .5 -> "—"
    else -> "%.3f m/s • %.2f km/h".format(value, value * 3.6)
}
private fun measuredSpeedDetail(value: Double?, ageS: Double?): String = when {
    value == null || !value.isFinite() -> "No valid encoder measurement"
    ageS == null || ageS > .5 -> "Stale measurement — last value hidden"
    abs(value) <= .001 -> "Measured stationary state"
    value > 0.0 -> "Measured forward motion"
    else -> "Measured reverse motion"
}
