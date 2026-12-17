package com.audiros.control

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp

val AudiBackground = Color(0xff0B0D11)
val AudiPanel = Color(0xff171B22)
val AudiPanelRaised = Color(0xff202630)
val AudiBlue = Color(0xff9EC5FF)
val AudiGreen = Color(0xff39B96D)
val AudiAmber = Color(0xffFFB300)
val AudiRed = Color(0xffD84040)
val AudiMuted = Color(0xff99A2B1)

@Composable
fun StatusCard(title: String, value: String, healthy: Boolean) = Card(
    colors = CardDefaults.cardColors(containerColor = if (healthy) Color(0xff153725) else Color(0xff422326))
) {
    Column(Modifier.padding(14.dp)) {
        Text(title, style = MaterialTheme.typography.titleMedium)
        Text(value, style = MaterialTheme.typography.bodyMedium)
    }
}

@Composable
fun DataGroup(title: String, values: Collection<String>) = Card(
    colors = CardDefaults.cardColors(containerColor = AudiPanel)
) {
    Column(Modifier.padding(14.dp)) {
        Text(title, style = MaterialTheme.typography.titleMedium)
        if (values.isEmpty()) Text("Waiting for data", color = Color.LightGray)
        else values.forEach { Text(it, style = MaterialTheme.typography.bodySmall) }
    }
}
