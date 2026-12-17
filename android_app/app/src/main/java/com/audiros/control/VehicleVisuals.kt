package com.audiros.control

import androidx.compose.animation.core.FastOutSlowInEasing
import androidx.compose.animation.core.RepeatMode
import androidx.compose.animation.core.animateFloat
import androidx.compose.animation.core.infiniteRepeatable
import androidx.compose.animation.core.rememberInfiniteTransition
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.*
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.FlashOn
import androidx.compose.material.icons.filled.KeyboardArrowLeft
import androidx.compose.material.icons.filled.KeyboardArrowRight
import androidx.compose.material.icons.filled.Lightbulb
import androidx.compose.material.icons.filled.PowerSettingsNew
import androidx.compose.material.icons.filled.Warning
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.unit.dp
import kotlin.math.abs
import kotlin.math.max

private enum class LightZone { HEADLIGHT, BRAKE, REVERSE, LEFT_INDICATOR, RIGHT_INDICATOR }

@Composable
fun AutomotiveLightsCard(lights: BackendLights, request: LightRequestState, controllerReady: Boolean, onLight: (Int) -> Unit) {
    val mask = lights.mask
    val blink = rememberInfiniteTransition(label = "indicatorBlink").animateFloat(
        initialValue = 1f, targetValue = .18f,
        animationSpec = infiniteRepeatable(tween(520, easing = FastOutSlowInEasing), RepeatMode.Reverse), label = "indicatorAlpha"
    ).value
    val ready = controllerReady && mask != null
    fun active(bit: Int) = mask?.let { it and bit != 0 } ?: false
    fun toggle(bit: Int) { if (mask != null) onLight(mask xor bit) }
    fun hazard() { if (mask != null) onLight(if ((mask and 0x18) == 0x18) mask and 0x18.inv() else mask or 0x18) }
    Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
        Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text("Vehicle lights", style = MaterialTheme.typography.titleMedium)
            Text("The illuminated mask is authoritative backend state. Controller acknowledgement is a host write, not physical lamp feedback.", style = MaterialTheme.typography.bodySmall)
            AutomotiveVehicleCanvas(active(0x01), active(0x04), active(0x20), active(0x08), active(0x10), blink) { zone ->
                when (zone) {
                    LightZone.HEADLIGHT -> toggle(0x01)
                    LightZone.BRAKE -> toggle(0x04)
                    LightZone.REVERSE -> toggle(0x20)
                    LightZone.LEFT_INDICATOR -> toggle(0x08)
                    LightZone.RIGHT_INDICATOR -> toggle(0x10)
                }
            }
            LightControls(
                enabled = ready, head = active(0x01), brake = active(0x04), reverse = active(0x20), left = active(0x08), right = active(0x10),
                onHeadlights = { toggle(0x01) }, onBrakes = { toggle(0x04) }, onReverse = { toggle(0x20) }, onLeft = { toggle(0x08) }, onRight = { toggle(0x10) }, onHazard = ::hazard, onOff = { onLight(0) }
            )
            val requestText = when (request) {
                LightRequestState.IDLE -> "No pending request."
                LightRequestState.PENDING -> "Light request pending controller acknowledgement…"
                LightRequestState.ACKNOWLEDGED -> "Controller host-write acknowledged: ${lights.lastResult ?: "OK"}"
                LightRequestState.REJECTED -> "Light request rejected: ${lights.lastResult ?: "unknown reason"}"
                LightRequestState.UNAVAILABLE -> "Light controller unavailable: ${lights.lastResult ?: "no acknowledgement"}"
            }
            StatusCard("Light state", "Backend mask: ${mask?.let { "0x%02X".format(it) } ?: "unknown"}\n$requestText\nPhysical lamp confirmation: unavailable.", request == LightRequestState.ACKNOWLEDGED)
        }
    }
}

@Composable
private fun LightControls(
    enabled: Boolean, head: Boolean, brake: Boolean, reverse: Boolean, left: Boolean, right: Boolean,
    onHeadlights: () -> Unit, onBrakes: () -> Unit, onReverse: () -> Unit,
    onLeft: () -> Unit, onRight: () -> Unit, onHazard: () -> Unit, onOff: () -> Unit,
) {
    val controls: List<LightControl> = listOf(
        LightControl("Headlights", head, Icons.Default.Lightbulb, onHeadlights), LightControl("Brake", brake, Icons.Default.Warning, onBrakes),
        LightControl("Reverse", reverse, Icons.Default.FlashOn, onReverse), LightControl("Left", left, Icons.Default.KeyboardArrowLeft, onLeft),
        LightControl("Right", right, Icons.Default.KeyboardArrowRight, onRight), LightControl("Hazard", left && right, Icons.Default.Warning, onHazard),
        LightControl("All off", false, Icons.Default.PowerSettingsNew, onOff),
    )
    controls.chunked(2).forEach { row ->
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            row.forEach { item ->
                Button(onClick = item.action, enabled = enabled, modifier = Modifier.weight(1f), colors = ButtonDefaults.buttonColors(containerColor = if (item.active) AudiAmber else Color(0xff294C76), contentColor = Color.White)) {
                    Icon(item.icon, item.label); Spacer(Modifier.width(6.dp)); Text(item.label)
                }
            }
            if (row.size == 1) Spacer(Modifier.weight(1f))
        }
    }
    if (!enabled) Text("Lights require a ready controller and authoritative /api/status lights.mask; controls stay disabled to avoid optimistic state.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
}
private data class LightControl(val label: String, val active: Boolean, val icon: ImageVector, val action: () -> Unit)

@Composable
private fun AutomotiveVehicleCanvas(
    headlights: Boolean, brakes: Boolean, reverse: Boolean, left: Boolean, right: Boolean,
    blink: Float, onTap: (LightZone) -> Unit,
) = Canvas(Modifier.fillMaxWidth().heightIn(min = 260.dp, max = 320.dp).pointerInput(Unit) {
    detectTapGestures { point ->
        val width = size.width; val height = size.height; val leftSide = point.x < width * .5f
        when {
            point.y < height * .17f && leftSide -> onTap(LightZone.LEFT_INDICATOR)
            point.y < height * .17f && !leftSide -> onTap(LightZone.RIGHT_INDICATOR)
            point.y < height * .34f -> onTap(LightZone.HEADLIGHT)
            point.y > height * .83f && leftSide -> onTap(LightZone.LEFT_INDICATOR)
            point.y > height * .83f && !leftSide -> onTap(LightZone.RIGHT_INDICATOR)
            point.y > height * .67f && (point.x in width * .25f..width * .42f || point.x in width * .58f..width * .75f) -> onTap(LightZone.BRAKE)
            point.y > height * .67f -> onTap(LightZone.REVERSE)
        }
    }
}) {
    val cx = size.width / 2
    val bodyW = minOf(size.width * .52f, size.height * .46f)
    val bodyH = minOf(size.height * .70f, bodyW * 1.68f)
    val leftX = cx - bodyW / 2
    val topY = (size.height - bodyH) / 2f
    drawRoundRect(Color(0xff343B47), Offset(leftX, topY), Size(bodyW, bodyH), cornerRadius = androidx.compose.ui.geometry.CornerRadius(55f, 55f), style = Stroke(7f))
    drawRoundRect(Color(0xff202630), Offset(leftX + 20f, topY + 50f), Size(bodyW - 40f, bodyH * .40f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(30f, 30f))
    listOf(topY + bodyH * .22f, topY + bodyH * .68f).forEach { y ->
        drawRoundRect(Color(0xff0A0C10), Offset(leftX - 16f, y), Size(24f, bodyH * .14f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(8f, 8f)); drawRoundRect(Color(0xff0A0C10), Offset(leftX + bodyW - 8f, y), Size(24f, bodyH * .14f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(8f, 8f))
    }
    fun lamp(rect: Rect, color: Color, active: Boolean, alpha: Float = 1f) { drawRoundRect(color.copy(alpha = if (active) alpha else .16f), rect.topLeft, rect.size, cornerRadius = androidx.compose.ui.geometry.CornerRadius(12f, 12f)) }
    lamp(Rect(leftX + bodyW * .13f, topY + 14f, leftX + bodyW * .36f, topY + 38f), Color.White, headlights); lamp(Rect(leftX + bodyW * .64f, topY + 14f, leftX + bodyW * .87f, topY + 38f), Color.White, headlights)
    lamp(Rect(leftX + 2f, topY, leftX + bodyW * .14f, topY + 19f), AudiAmber, left, blink); lamp(Rect(leftX + bodyW * .86f, topY, leftX + bodyW - 2f, topY + 19f), AudiAmber, right, blink)
    val rear = topY + bodyH - 46f
    lamp(Rect(leftX + bodyW * .10f, rear, leftX + bodyW * .31f, rear + 23f), AudiRed, brakes); lamp(Rect(leftX + bodyW * .69f, rear, leftX + bodyW * .90f, rear + 23f), AudiRed, brakes)
    lamp(Rect(leftX + bodyW * .37f, rear, leftX + bodyW * .47f, rear + 23f), Color.White, reverse); lamp(Rect(leftX + bodyW * .53f, rear, leftX + bodyW * .63f, rear + 23f), Color.White, reverse)
    lamp(Rect(leftX, rear + 20f, leftX + bodyW * .13f, rear + 38f), AudiAmber, left, blink); lamp(Rect(leftX + bodyW * .87f, rear + 20f, leftX + bodyW, rear + 38f), AudiAmber, right, blink)
}

private enum class UltrasonicState { VALID, INVALID, OUT_OF_RANGE, STALE, UNAVAILABLE }
private data class UltrasonicReading(val valueM: Double?, val state: UltrasonicState)

@Composable
fun UltrasonicVehicleCard(distances: Map<String, Double>, ageS: Double?) = Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
    val installed = listOf("side_left", "side_right", "rear_center_left", "rear_center", "rear_center_right")
    val readings = installed.associateWith { name -> classifyUltrasonic(distances[name], ageS) }
    Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Text("Installed ultrasonic sensors — top view", style = MaterialTheme.typography.titleMedium)
        Text("Five verified rear/side channels only • ${ageS?.let { "age %.2f s".format(it) } ?: "no received sample"}. Sectors are distance-scaled visual aids, not calibrated collision-warning geometry.", style = MaterialTheme.typography.bodySmall)
        Canvas(Modifier.fillMaxWidth().heightIn(min = 250.dp, max = 300.dp).clipToBounds()) {
            val cx = size.width / 2f
            val bodyW = minOf(size.width * .42f, size.height * .42f)
            val bodyH = minOf(size.height * .56f, bodyW * 1.65f)
            val left = cx - bodyW / 2f
            val top = size.height * .10f
            drawRoundRect(Color(0xff343B47), Offset(left, top), Size(bodyW, bodyH), cornerRadius = androidx.compose.ui.geometry.CornerRadius(44f, 44f), style = Stroke(6f))
            drawRoundRect(Color(0xff202630), Offset(left + bodyW * .13f, top + bodyH * .07f), Size(bodyW * .74f, bodyH * .33f), cornerRadius = androidx.compose.ui.geometry.CornerRadius(26f, 26f))
            // Front is at the top. The arrow is an orientation marker only.
            drawLine(AudiBlue.copy(alpha = .8f), Offset(cx, top - 18f), Offset(cx, top + 15f), 5f)
            drawLine(AudiBlue.copy(alpha = .8f), Offset(cx, top - 18f), Offset(cx - 9f, top - 7f), 5f)
            drawLine(AudiBlue.copy(alpha = .8f), Offset(cx, top - 18f), Offset(cx + 9f, top - 7f), 5f)
            val sensors = mapOf(
                "side_left" to Offset(left, top + bodyH * .50f),
                "side_right" to Offset(left + bodyW, top + bodyH * .50f),
                "rear_center_left" to Offset(left + bodyW * .18f, top + bodyH),
                "rear_center" to Offset(cx, top + bodyH),
                "rear_center_right" to Offset(left + bodyW * .82f, top + bodyH),
            )
            sensors.forEach { (name, point) ->
                val reading = readings.getValue(name)
                val color = ultrasonicColor(reading.state, reading.valueM)
                val desiredRadius = if (reading.state == UltrasonicState.VALID) {
                    (reading.valueM!!.toFloat() / 4f).coerceIn(.04f, 1f) * minOf(size.width, size.height) * .34f
                } else 18f
                // Canvas angles are clockwise from the right: left=180°, right=0°, rear=90°.
                val (startAngle, maxRadius) = when (name) {
                    "side_left" -> 145f to (point.x - 16f)
                    "side_right" -> -35f to (size.width - point.x - 16f)
                    else -> 55f to (size.height - point.y - 16f)
                }
                val radius = minOf(desiredRadius, maxRadius.coerceAtLeast(14f))
                drawArc(
                    color.copy(alpha = if (reading.state == UltrasonicState.VALID) .22f else .10f),
                    startAngle,
                    70f,
                    true,
                    point - Offset(radius, radius),
                    Size(radius * 2f, radius * 2f),
                )
                drawCircle(color, 12f, point)
            }
        }
        // Numerical values live outside the Canvas so distance text never intersects a sector.
        installed.chunked(2).forEach { row ->
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                row.forEach { name ->
                    val reading = readings.getValue(name)
                    val display = ultrasonicText(reading)
                    Text(
                        "${name.replace('_', ' ')}: ${display.first} ${display.second}",
                        color = ultrasonicColor(reading.state, reading.valueM),
                        style = MaterialTheme.typography.bodySmall,
                        modifier = Modifier.weight(1f),
                    )
                }
                if (row.size == 1) Spacer(Modifier.weight(1f))
            }
        }
        Text("Valid range reference: 0.05–4.00 m. Negative/raw sentinel, missing, stale, and out-of-range samples are not presented as obstacle distances.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
    }
}

private fun classifyUltrasonic(value: Double?, ageS: Double?): UltrasonicReading = when {
    ageS == null || ageS > .5 -> UltrasonicReading(value, UltrasonicState.STALE)
    value == null || !value.isFinite() -> UltrasonicReading(value, UltrasonicState.UNAVAILABLE)
    value < 0.0 -> UltrasonicReading(value, UltrasonicState.INVALID)
    value < .05 || value > 4.0 -> UltrasonicReading(value, UltrasonicState.OUT_OF_RANGE)
    else -> UltrasonicReading(value, UltrasonicState.VALID)
}
private fun ultrasonicColor(state: UltrasonicState, value: Double?): Color = when (state) {
    UltrasonicState.VALID -> when { value!! < .30 -> AudiRed; value < .80 -> AudiAmber; else -> AudiGreen }
    UltrasonicState.INVALID -> AudiRed
    UltrasonicState.OUT_OF_RANGE -> AudiAmber
    UltrasonicState.STALE -> Color(0xff9A8CFF)
    UltrasonicState.UNAVAILABLE -> Color.Gray
}
private fun ultrasonicText(reading: UltrasonicReading): Pair<String, String> = when (reading.state) {
    UltrasonicState.VALID -> "%.2f m".format(reading.valueM!!) to "%.0f cm".format(reading.valueM * 100.0)
    UltrasonicState.INVALID -> "invalid" to "raw ${reading.valueM}"
    UltrasonicState.OUT_OF_RANGE -> "out of range" to "raw ${reading.valueM} m"
    UltrasonicState.STALE -> "stale" to reading.valueM?.let { "last %.2f m".format(it) }.orEmpty()
    UltrasonicState.UNAVAILABLE -> "unavailable" to "no sample"
}

@Composable
fun BatteryCards(values: Map<String, Double>, monitoring: Map<String, String>) = Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
    BatteryCard("Actuator battery", "2S nominal 7.4 V • ESC / wheel motor", "actuator", listOf("actuator_cell1", "actuator_cell2"), values, monitoring["actuator"] ?: "externally_monitored")
    BatteryCard("System battery", "6S nominal 22.2 V • Jetson / vehicle electronics", "sensors", (1..6).map { "sensors_cell$it" }, values, monitoring["system"] ?: "unavailable")
}

@Composable
private fun BatteryCard(title: String, description: String, totalKey: String, cellKeys: List<String>, values: Map<String, Double>, monitoring: String) = Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
    val cells = cellKeys.map { values[it] }
    val known = cells.filterNotNull().filter { it.isFinite() && it > 0.0 }
    val imbalance = if (known.size == cellKeys.size) known.max() - known.min() else null
    Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(7.dp)) {
        Text(title, style = MaterialTheme.typography.titleMedium); Text(description, style = MaterialTheme.typography.bodySmall)
        if (monitoring == "externally_monitored") {
            Text("Measurement: externally monitored / unavailable in dashboard telemetry.", color = AudiMuted)
            Text("No voltage, cells, or battery percentage is fabricated.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
        } else {
            Text("Total raw reading: ${values[totalKey]?.let { "%.3f V".format(it) } ?: "waiting / unavailable"}")
            cellKeys.forEachIndexed { index, key -> CellVoltageBar("Cell ${index + 1}", values[key]) }
            Text("Raw cell imbalance: ${imbalance?.let { "%.3f V".format(it) } ?: "unavailable"}")
            Text("Measurement status: $monitoring. ${if (known.size == cellKeys.size) "Raw values present" else "Incomplete / unavailable"}. No battery percentage is calculated.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
        }
    }
}

@Composable
private fun CellVoltageBar(label: String, value: Double?) {
    val validRaw = value != null && value.isFinite() && value > 0.0
    val fill = if (validRaw) AudiBlue else AudiRed
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text(label, modifier = Modifier.width(52.dp), style = MaterialTheme.typography.bodySmall)
        LinearProgressIndicator(
            progress = { if (validRaw) (value!! / 5.0).toFloat().coerceIn(0f, 1f) else 0f },
            modifier = Modifier.weight(1f).height(11.dp), color = fill, trackColor = Color(0xff343A46)
        )
        Spacer(Modifier.width(8.dp)); Text(if (value == null) "—" else "%.3f V".format(value), modifier = Modifier.width(62.dp), style = MaterialTheme.typography.bodySmall)
    }
}

@Composable
fun ImuInstrumentCard(data: DashboardTelemetry) = Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
    val accel = data.accel.padToThree(); val gyro = data.gyro.padToThree()
    val scale = max(1f, accel.maxOf { abs(it) })
    Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text("IMU acceleration instrument", style = MaterialTheme.typography.titleMedium)
        Text("Acceleration vector only — this is not an orientation, roll, pitch, or yaw display.", style = MaterialTheme.typography.bodySmall)
        Canvas(Modifier.fillMaxWidth().height(220.dp)) {
            val c = Offset(size.width / 2, size.height / 2); val radius = minOf(size.width, size.height) * .36f
            drawCircle(Color(0xff11151C), radius, c); drawCircle(AudiMuted.copy(alpha = .5f), radius, c, style = Stroke(2f))
            drawLine(AudiMuted.copy(alpha = .55f), Offset(c.x - radius, c.y), Offset(c.x + radius, c.y), 1.5f)
            drawLine(AudiMuted.copy(alpha = .55f), Offset(c.x, c.y - radius), Offset(c.x, c.y + radius), 1.5f)
            val marker = Offset(c.x + (accel[1] / scale * radius * .75f), c.y - (accel[0] / scale * radius * .75f))
            drawLine(AudiBlue, c, marker, 5f); drawCircle(AudiBlue, 11f, marker); drawCircle(AudiGreen, 6f, c)
        }
        Text("accel m/s²: [${accel.joinToString { "%.3f".format(it) }}]")
        Text("gyro rad/s: [${gyro.joinToString { "%.3f".format(it) }}]")
        Text("Instrument scale: ±${"%.2f".format(scale)} m/s² (auto-scaled from current raw vector)", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
    }
}
private fun List<Double>.padToThree() = (this + listOf(0.0, 0.0, 0.0)).take(3).map { it.toFloat() }

@Composable
fun WheelMonitorCard(data: DashboardTelemetry) = Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
    val leftCount = data.wheel["left_tach"] ?: "unavailable"; val rightCount = data.wheel["right_tach"] ?: "unavailable"
    val vehicleSpeed = classifySpeed(data.speed.vehicleMps, data.telemetryAgeS["speed_vehicle"])
    val leftSpeed = classifySpeed(data.speed.leftMps, data.telemetryAgeS["speed_left"])
    val rightSpeed = classifySpeed(data.speed.rightMps, data.telemetryAgeS["speed_right"])
    Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(7.dp)) {
        Text("Wheel encoders — raw", style = MaterialTheme.typography.titleMedium)
        Canvas(Modifier.fillMaxWidth().height(150.dp)) {
            val axleY = size.height * .52f; val leftX = size.width * .24f; val rightX = size.width * .76f
            drawLine(AudiMuted, Offset(leftX, axleY), Offset(rightX, axleY), 8f)
            listOf(leftX, rightX).forEach { x -> drawCircle(Color(0xff2E3541), 42f, Offset(x, axleY)); drawCircle(AudiBlue, 42f, Offset(x, axleY), style = Stroke(5f)); drawLine(AudiMuted, Offset(x - 25f, axleY), Offset(x + 25f, axleY), 4f) }
        }
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) { Text("Left count: $leftCount"); Text("Right count: $rightCount") }
        Text("Left direction: ${data.wheel["left_direction"] ?: "unavailable"} • timestamp: ${data.wheel["left_timestamp_us"] ?: "unavailable"}")
        Text("Right direction: ${data.wheel["right_direction"] ?: "unavailable"} • timestamp: ${data.wheel["right_timestamp_us"] ?: "unavailable"}")
        MeasuredSpeedLine("Measured vehicle speed", vehicleSpeed, includeKph = true)
        MeasuredSpeedLine("Left wheel speed", leftSpeed)
        MeasuredSpeedLine("Right wheel speed", rightSpeed)
        Text("Measured encoder speed only — this is not requested throttle. Positive is forward; negative is reverse; 0 is stationary.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
        Text("Wheel rotation animation is intentionally disabled; raw counts and backend measurements remain the source of truth.", style = MaterialTheme.typography.bodySmall, color = AudiMuted)
    }
}

private enum class SpeedState { VALID, STALE, UNAVAILABLE }
private data class SpeedReading(val mps: Double?, val ageS: Double?, val state: SpeedState)

private fun classifySpeed(valueMps: Double?, ageS: Double?): SpeedReading = when {
    valueMps == null || !valueMps.isFinite() -> SpeedReading(valueMps, ageS, SpeedState.UNAVAILABLE)
    ageS == null || ageS > .5 -> SpeedReading(valueMps, ageS, SpeedState.STALE)
    else -> SpeedReading(valueMps, ageS, SpeedState.VALID)
}

@Composable
private fun MeasuredSpeedLine(label: String, reading: SpeedReading, includeKph: Boolean = false) {
    val text = when (reading.state) {
        SpeedState.VALID -> {
            val direction = when {
                reading.mps!! > 0.001 -> "forward"
                reading.mps < -0.001 -> "reverse"
                else -> "stationary"
            }
            val metric = "%.3f m/s".format(reading.mps)
            if (includeKph) "$metric • %.2f km/h".format(reading.mps * 3.6) else metric
        }
        SpeedState.STALE -> "stale${reading.mps?.let { ": last %.3f m/s".format(it) }.orEmpty()}${reading.ageS?.let { " • age %.2f s".format(it) }.orEmpty()}"
        SpeedState.UNAVAILABLE -> "unavailable"
    }
    val color = when (reading.state) {
        SpeedState.VALID -> AudiGreen
        SpeedState.STALE -> AudiAmber
        SpeedState.UNAVAILABLE -> AudiMuted
    }
    Text("$label: $text", style = MaterialTheme.typography.bodyMedium, color = color)
}

@Composable
fun LineGraphCard(title: String, history: List<SeriesSample>, colors: List<Color>, indexes: IntRange) = Card(colors = CardDefaults.cardColors(containerColor = AudiPanel)) {
    Column(Modifier.padding(14.dp)) {
        Text(title, style = MaterialTheme.typography.titleMedium)
        if (history.isEmpty()) Text("Waiting for live samples", color = Color.LightGray)
        Canvas(Modifier.fillMaxWidth().height(140.dp).padding(top = 8.dp)) {
            drawRect(Color(0xff111318)); drawLine(Color(0xff50555F), Offset(0f, size.height / 2), Offset(size.width, size.height / 2), 1f)
            val entries = history.map { sample -> indexes.map { sample.values.getOrElse(it) { 0f } } }
            val magnitude = entries.flatten().maxOfOrNull { abs(it) }?.coerceAtLeast(.001f) ?: 1f
            indexes.forEachIndexed { series, _ ->
                val points = entries.mapIndexed { i, values -> Offset(if (entries.size <= 1) 0f else i.toFloat() / (entries.size - 1) * size.width, size.height / 2 - (values[series] / magnitude) * size.height * .42f) }
                points.zipWithNext().forEach { (a, b) -> drawLine(colors[series % colors.size], a, b, 3f) }
            }
        }
    }
}
