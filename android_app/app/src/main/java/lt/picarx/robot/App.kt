package lt.picarx.robot

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Battery5Bar
import androidx.compose.material.icons.filled.BatteryAlert
import androidx.compose.material.icons.filled.Map
import androidx.compose.material.icons.filled.Mic
import androidx.compose.material.icons.filled.PhotoCamera
import androidx.compose.material.icons.filled.PowerSettingsNew
import androidx.compose.material.icons.filled.Sensors
import androidx.compose.material.icons.filled.Settings
import androidx.compose.material.icons.filled.SportsEsports
import androidx.compose.material.icons.filled.Stop
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Icon
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.NavigationBar
import androidx.compose.material3.NavigationBarItem
import androidx.compose.material3.NavigationRail
import androidx.compose.material3.NavigationRailItem
import androidx.compose.material3.SnackbarHost
import androidx.compose.material3.SnackbarHostState
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.runtime.snapshotFlow
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlinx.coroutines.flow.collectLatest
import kotlinx.coroutines.flow.filterNotNull

enum class Tab(val title: String, val icon: ImageVector) {
    Drive("Valdymas", Icons.Filled.SportsEsports),
    Maps("Žemėlapiai", Icons.Filled.Map),
    Camera("Kamera", Icons.Filled.PhotoCamera),
    Sensors("Jutikliai", Icons.Filled.Sensors),
    Voice("Balsas", Icons.Filled.Mic),
    System("Sistema", Icons.Filled.PowerSettingsNew),
    Settings("Ryšys", Icons.Filled.Settings),
}

val StopRed = Color(0xFFC8102E)
val Good = Color(0xFF2E9E5B)
val Warn = Color(0xFFD98200)

/** 2 cells: the user stops to recharge at about 7.0 V. */
fun batteryLow(volts: Double?) = volts != null && volts < 7.1

@Composable
fun RobotApp(robot: RobotViewModel) {
    var tab by rememberSaveable { mutableStateOf(if (robot.configured) Tab.Drive else Tab.Settings) }
    val snackbar = remember { SnackbarHostState() }
    LaunchedEffect(Unit) {
        // the newest message replaces the one on the screen
        snapshotFlow { robot.message }.filterNotNull().collectLatest {
            snackbar.showSnackbar(it)
            robot.message = null
        }
    }
    Surface(Modifier.fillMaxSize(), color = MaterialTheme.colorScheme.background) {
        BoxWithConstraints(Modifier.safeDrawingPadding()) {
            val wide = maxWidth > maxHeight
            Row(Modifier.fillMaxSize()) {
                if (wide) NavigationRail(containerColor = MaterialTheme.colorScheme.surfaceContainer) {
                    Tab.entries.forEach {
                        NavigationRailItem(tab == it, { tab = it }, { Icon(it.icon, null) }, label = { Text(it.title) })
                    }
                }
                Column(Modifier.weight(1f)) {
                    StatusBar(robot)
                    Box(Modifier.weight(1f).fillMaxWidth()) {
                        when (tab) {
                            Tab.Drive -> DriveScreen(robot, wide)
                            Tab.Maps -> MapsScreen(robot)
                            Tab.Camera -> CameraScreen(robot, wide)
                            Tab.Sensors -> SensorsScreen(robot)
                            Tab.Voice -> VoiceScreen(robot)
                            Tab.System -> SystemScreen(robot)
                            Tab.Settings -> SettingsScreen(robot)
                        }
                        SnackbarHost(snackbar, Modifier.align(Alignment.BottomCenter))
                    }
                    if (robot.configured) StopButton(robot)
                    if (!wide) NavigationBar(Modifier.height(68.dp), containerColor = MaterialTheme.colorScheme.surfaceContainer) {
                        Tab.entries.forEach {
                            NavigationBarItem(tab == it, { tab = it }, { Icon(it.icon, null) },
                                label = { Text(it.title, fontSize = 11.sp, maxLines = 1) })
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun StopButton(robot: RobotViewModel) {
    Button(
        onClick = robot::stop,
        modifier = Modifier.fillMaxWidth().padding(horizontal = 12.dp, vertical = 8.dp).height(58.dp),
        shape = RoundedCornerShape(14.dp),
        colors = ButtonDefaults.buttonColors(containerColor = StopRed, contentColor = Color.White),
    ) {
        Icon(Icons.Filled.Stop, null, Modifier.size(28.dp))
        Text(if (robot.stopFailed) "STOP – kartojama, nėra ryšio!" else "SUSTOTI",
            Modifier.padding(start = 8.dp), fontSize = 20.sp, fontWeight = FontWeight.Bold)
    }
}

@Composable
private fun StatusBar(robot: RobotViewModel) {
    val state = robot.state
    var checkingBattery by rememberSaveable { mutableStateOf(false) }
    val (color, text) = when {
        !robot.configured -> Color.Gray to "Robotas nenurodytas"
        !robot.connected -> StopRed to robot.problem.ifEmpty { "Jungiamasi…" }
        state.busy.isNotEmpty() -> Warn to state.busy.replaceFirstChar { it.uppercase() }
        !state.on -> Color.Gray to "Prisijungta, roboto sistema išjungta"
        state.status?.startsWith("blocked") == true -> Warn to "Sustabdyta: ${blockedReason(state.status)}"
        else -> Good to when (state.mode) {
            "goal" -> "Važiuoja į tikslą"
            "explore" -> "Tyrinėja"
            "turn" -> "Sukasi"
            "manual" -> "Valdote jūs"
            else -> "Pasiruošęs, stovi"
        }
    }
    Surface(color = MaterialTheme.colorScheme.surfaceContainer) {
        Column {
            Row(Modifier.fillMaxWidth().padding(horizontal = 16.dp, vertical = 10.dp), verticalAlignment = Alignment.CenterVertically) {
                Box(Modifier.size(11.dp).background(color, CircleShape))
                Text(text, Modifier.weight(1f).padding(horizontal = 10.dp), fontWeight = FontWeight.Medium,
                    maxLines = 2, overflow = TextOverflow.Ellipsis)
                val volts = state.sensors.battery
                if (robot.connected && volts != null) Row(Modifier.clickable(onClickLabel = "Patikrinti akumuliatorių") { checkingBattery = true }.padding(8.dp, 4.dp),
                    verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(2.dp)) {
                    val tint = if (batteryLow(volts)) StopRed else MaterialTheme.colorScheme.onSurface
                    Icon(if (batteryLow(volts)) Icons.Filled.BatteryAlert else Icons.Filled.Battery5Bar, "Baterija", Modifier.size(20.dp), tint)
                    Text(volts.format(1) + " V", color = tint)
                }
            }
            if (state.busy.isNotEmpty() || robot.working != null) LinearProgressIndicator(Modifier.fillMaxWidth())
            if (state.error.isNotEmpty() && robot.connected) Text(
                state.error, Modifier.fillMaxWidth().background(MaterialTheme.colorScheme.errorContainer).padding(16.dp, 8.dp),
                color = MaterialTheme.colorScheme.onErrorContainer)
            robot.working?.let { Text(it, Modifier.padding(16.dp, 6.dp)) }
        }
    }
    if (checkingBattery) BatteryDialog(robot) { checkingBattery = false }
}

fun blockedReason(status: String): String {
    val reason = status.substringAfter("blocked: ")
    return when {
        reason.startsWith("no fresh scan") -> "negauna lidaro duomenų"
        reason.startsWith("cliff") -> "grindų jutikliai nemato grindų"
        reason.startsWith("obstacle") -> "kliūtis " + Regex("[\\d.]+").find(reason)?.value.orEmpty().replace('.', ',') +
            " m " + if ("behind" in reason) "už nugaros" else "priekyje"
        reason.startsWith("sonar") -> "kliūtis priekyje, " + reason.removePrefix("sonar ")
        else -> reason
    }
}

fun Double.format(digits: Int) = String.format(java.util.Locale("lt"), "%.${digits}f", this)

@Composable
fun Section(title: String, modifier: Modifier = Modifier, content: @Composable () -> Unit) {
    Surface(modifier.fillMaxWidth(), shape = RoundedCornerShape(16.dp), color = MaterialTheme.colorScheme.surfaceContainer) {
        Column(Modifier.padding(14.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
            Text(title, style = MaterialTheme.typography.titleSmall, color = MaterialTheme.colorScheme.primary)
            content()
        }
    }
}
