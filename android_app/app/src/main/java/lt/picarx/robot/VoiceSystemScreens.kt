package lt.picarx.robot

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.RestartAlt
import androidx.compose.material3.Button
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp

/** What the robot's microphone hears, and its speaker. Recognition runs on the robot. */
@Composable
fun VoiceScreen(robot: RobotViewModel) {
    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(12.dp)) {
        if (robot.connected && robot.state.voice != null) VoicePanel(robot)
        else Text("Balsas pasiekiamas tik prisijungus prie roboto.")
    }
}

@Composable
private fun VoicePanel(robot: RobotViewModel) {
    val voice = robot.state.voice ?: return
    val ready = robot.connected
    var text by rememberSaveable { mutableStateOf("") }
    Section("Balsas") {
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            Switch(voice.listening, { robot.listen(it) }, enabled = ready)
            Text(when (voice.state) {
                "loading" -> "Ruošiamas atpažinimas (iki kelių minučių)…"
                "listening" -> "Klausau – kalbėkite į roboto mikrofoną"
                "hearing" -> "Girdžiu…"
                "recognising" -> "Atpažįstu…"
                "speaking" -> "Robotas kalba…"
                else -> "Klausymas išjungtas"
            })
        }
        if (voice.partial.isNotEmpty()) Text("${voice.partial}…", color = MaterialTheme.colorScheme.primary)
        voice.lines.takeLast(20).asReversed().forEach { line ->
            Column {
                Text((if (line.said) "Robotas: " else "Jūs: ") + line.text,
                    fontWeight = if (line.said) FontWeight.Normal else FontWeight.Medium)
                line.command?.let {
                    Text("Komanda: $it (dar nevykdoma)", style = MaterialTheme.typography.bodySmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant)
                }
            }
        }
        if (voice.error.isNotEmpty()) Text(voice.error, color = MaterialTheme.colorScheme.error,
            style = MaterialTheme.typography.bodySmall)
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            Switch(voice.repeat, { robot.repeatHeard(it) }, enabled = ready)
            Text("Robotas balsu pakartoja, ką išgirdo", style = MaterialTheme.typography.bodySmall)
        }
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedTextField(text, { text = it.take(300) }, Modifier.weight(1f), singleLine = true,
                placeholder = { Text("Ką robotui pasakyti") })
            Button({ robot.say(text.trim()) }, enabled = ready && text.isNotBlank()) { Text("Pasakyti") }
        }
    }
}

@Composable
fun SystemScreen(robot: RobotViewModel) {
    var turningOff by rememberSaveable { mutableStateOf(false) }
    val state = robot.state
    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp)) {
        if (!robot.connected) Text("Sistemos mygtukai pasiekiami tik prisijungus prie roboto.")
        if (robot.connected) Section("Roboto sistema") {
            Text(if (state.on) "Įjungta: veikia lidaras, varikliai ir žemėlapio kūrimas." else "Išjungta: robotas nejudės.")
            if (state.on) OutlinedButton({ turningOff = true }, enabled = state.busy.isEmpty() && !state.auto) { Text("Išjungti sistemą") }
            else Button({ robot.system(true) }, enabled = state.busy.isEmpty()) { Text("Įjungti sistemą") }
        }
        if (robot.connected) Section("Roboto kompiuteris") {
            RebootButton(robot)
        }
    }
    if (turningOff) Confirm("Išjungti roboto sistemą?", (if (state.active == null) "Neišsaugotas žemėlapis dings. " else "") + "Pats kompiuteris robote liks įjungtas.",
        "Išjungti", { turningOff = false }) { robot.system(false) }
}

/** Restarts the robot's computer, after asking. */
@Composable
private fun RebootButton(robot: RobotViewModel) {
    var asking by rememberSaveable { mutableStateOf(false) }
    if (asking) Confirm(
        "Perkrauti robotą?",
        "Robotas sustos ir apie 2 minutes bus nepasiekiamas. Po to pats įjungs sistemą ir ieškos savo vietos. " +
            "Neišsaugotas naujas žemėlapis dings.",
        "Perkrauti", { asking = false },
    ) { robot.reboot() }
    OutlinedButton({ asking = true }, Modifier.fillMaxWidth().height(48.dp), enabled = robot.connected && robot.state.busy.isEmpty()) {
        Icon(Icons.Filled.RestartAlt, null)
        Text("Perkrauti", Modifier.padding(start = 6.dp))
    }
}
