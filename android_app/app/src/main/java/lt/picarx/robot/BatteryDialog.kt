package lt.picarx.robot

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp

/** Why the battery cannot be checked now, or null. */
fun batteryCheckProblem(connected: Boolean, state: RobotState): String? = when {
    !connected -> "Nėra ryšio su robotu."
    !state.on -> "Pirma įjunkite roboto sistemą."
    state.busy.isNotEmpty() -> "Palaukite: ${state.busy}."
    state.mode != "idle" -> "Tikrinti galima tik robotui stovint. Pirma jį sustabdykite."
    else -> null
}

/** The robot only reads the voltage while standing; nothing here drives it. */
@Composable
fun BatteryDialog(robot: RobotViewModel, onClose: () -> Unit) {
    val state = robot.state
    val problem = batteryCheckProblem(robot.connected, state)
    val checking = robot.connected && state.busy.startsWith("tikrinamas akumuliatorius")
    AlertDialog(
        onDismissRequest = onClose,
        title = { Text("Akumuliatorius") },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState()), verticalArrangement = Arrangement.spacedBy(10.dp)) {
                if (robot.connected) state.sensors.battery?.let { Text("Dabar rodo ${it.format(2)} V") }
                val result = state.batteryCheck
                if (checking) {
                    Text("Tikrinama apie 10 sekundžių, robotas stovi…")
                    LinearProgressIndicator(Modifier.fillMaxWidth())
                } else {
                    if (result != null && robot.connected) {
                        val color = when (result.level) {
                            "good", "ok" -> Good
                            "low" -> Warn
                            else -> StopRed
                        }
                        Text("${result.volts.format(2)} V, liko apie ${result.percent} %", color = color,
                            fontWeight = FontWeight.Bold, style = MaterialTheme.typography.titleLarge)
                        Text(result.text)
                        result.driving?.let { Text("Neseniai važiuojant įtampa buvo nukritusi iki ${it.format(2)} V.") }
                        Text("Patikrinta ${stamp("HH:mm", result.time)}", style = MaterialTheme.typography.bodySmall)
                    }
                    if (problem != null) Text(problem, color = MaterialTheme.colorScheme.error)
                    else if (state.error.isNotEmpty()) Text(state.error, color = MaterialTheme.colorScheme.error)
                    Text("Tikrinant robotas nejuda: apie 10 sekundžių tik matuojama įtampa. Procentai apytiksliai.",
                        style = MaterialTheme.typography.bodySmall)
                }
            }
        },
        confirmButton = {
            // this window covers the STOP button of the main screen
            if (state.mode != "idle") Button(robot::stop, colors = ButtonDefaults.buttonColors(containerColor = StopRed, contentColor = Color.White)) { Text("SUSTOTI") }
            else TextButton(robot::checkBattery, enabled = problem == null) { Text("Patikrinti") }
        },
        dismissButton = { TextButton(onClose) { Text("Uždaryti") } },
    )
}
