package lt.picarx.robot

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.FilledTonalButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.repeatOnLifecycle

/** Corrections are kept on the robot; nothing on this screen drives it. */
@Composable
fun CalibrationScreen(robot: RobotViewModel, onClose: () -> Unit) {
    val owner = LocalLifecycleOwner.current
    LaunchedEffect(owner) {
        robot.aim(0f, 0f) // straight ahead, so that the cross means something
        owner.lifecycle.repeatOnLifecycle(Lifecycle.State.STARTED) { robot.watchCamera() }
    }
    val state = robot.state
    val cal = state.sensors.cal
    val ready = robot.connected && state.on && state.busy.isEmpty() && state.mode == "idle" && cal != null
    var resetting by rememberSaveable { mutableStateOf(false) }
    var distance by rememberSaveable { mutableStateOf("") }
    val close = { robot.aim(0f, -5f); onClose() }
    BackHandler(onBack = close)

    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp),
        horizontalAlignment = Alignment.CenterHorizontally) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Text("Kalibravimas", Modifier.weight(1f), style = MaterialTheme.typography.titleMedium)
            TextButton(close) { Text("Uždaryti") }
        }
        Text(when {
            !robot.connected -> "Nėra ryšio su robotu"
            !state.on -> "Pirma įjunkite roboto sistemą."
            state.mode != "idle" -> "Kalibruoti galima tik robotui stovint."
            !cal?.note.isNullOrEmpty() -> cal!!.note
            else -> "Reikšmės įsimenamos robote ir galioja jį išjungus."
        }, Modifier.fillMaxWidth(), color = MaterialTheme.colorScheme.primary)

        Section("Kamera") {
            Box(Modifier.widthIn(max = 520.dp).fillMaxWidth().aspectRatio(820f / 616f)) {
                Picture(robot, Modifier.fillMaxSize())
                Canvas(Modifier.fillMaxSize()) {
                    drawLine(Color.Yellow, Offset(size.width / 2, 0f), Offset(size.width / 2, size.height), 2.dp.toPx())
                    drawLine(Color.Yellow, Offset(0f, size.height / 2), Offset(size.width, size.height / 2), 2.dp.toPx())
                }
            }
            Hint("Priešais robotą, tiksliai per vidurį ir kameros aukštyje, padėkite daiktą. Keiskite reikšmes, kol jis atsidurs ties kryžiumi.")
            Stepper("Į kairę – į dešinę", cal?.pan, ready, "°") { robot.calibrate("pan", it) }
            Stepper("Žemyn – aukštyn", cal?.tilt, ready, "°") { robot.calibrate("tilt", it) }
        }
        Section("Ratai tiesiai") {
            Hint("Jei važiuodamas „Pirmyn“ robotas krypsta, pasukite ratus į priešingą pusę ir pabandykite vėl.")
            Stepper("Į kairę – į dešinę", cal?.steer, ready, "°", 0.5) { robot.calibrate("steer", it) }
        }
        Section("Galiniai ratai") {
            Hint("1. Pakelkite robotą, kad ratai suktųsi ore, ir patikrinkite, ar pasisuka tas ratas, kurį paspaudėte. Žiūrima iš roboto galo į priekį.")
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                Button({ robot.calibrate("wheel", -1.0) }, enabled = ready) { Text("Kairysis") }
                Button({ robot.calibrate("wheel", 1.0) }, enabled = ready) { Text("Dešinysis") }
                TextButton({ robot.calibrate("swap", if (cal!!.swap) 0.0 else 1.0) }, enabled = ready) { Text("Sukosi kitas – sukeisti") }
            }
            Hint("2. Jei vienas ratas sukasi greičiau, sumažinkite jo galią. Teigiama reikšmė silpnina kairįjį, neigiama – dešinįjį.")
            Stepper("Galios skirtumas", cal?.balance, ready, "%") { robot.calibrate("balance", it) }
        }
        Section("Grindų jutikliai") {
            Hint("Pastatykite robotą ant įprastų grindų, toliau nuo krašto. Dabar rodo: ${state.sensors.gray.joinToString(" · ").ifEmpty { "–" }}; robotas stabdomas, kai rodmuo mažesnis nei ${cal?.floor?.let { it * 3 / 4 } ?: "–"}.")
            Button({ robot.calibrate("floor") }, enabled = ready) { Text("Išmatuoti šias grindis") }
        }
        Section("Ultragarsas") {
            Hint("Pastatykite robotą tiesiai prieš lygią sieną ir išmatuokite atstumą nuo ultragarso jutiklio iki jos. Dabar rodo: ${state.sensors.sonar?.format(1) ?: "–"} cm, pataisa ${cal?.sonar?.format(1) ?: "–"} cm.")
            val real = distance.replace(',', '.').toDoubleOrNull()
            Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
                OutlinedTextField(distance, { distance = it }, Modifier.width(150.dp), label = { Text("Tikrasis, cm") }, singleLine = true,
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal))
                Button({ real?.let { robot.calibrate("sonar", it) } }, enabled = ready && real != null && real in 10.0..200.0) { Text("Pritaikyti") }
            }
        }
        Section("IMU (posūkio jutiklis)") {
            Hint("Robotas turi stovėti nejudėdamas apie 3 sekundes. Pataisa: ${cal?.gyro?.format(2) ?: "–"} °/s.")
            Button({ robot.calibrate("gyro") }, enabled = ready) { Text("Išmatuoti stovint") }
        }
        OutlinedButton({ resetting = true }, enabled = ready) { Text("Grąžinti pradines reikšmes") }
    }
    if (resetting) Confirm("Grąžinti pradines reikšmes?", "Visos kalibravimo pataisos bus panaikintos.", "Grąžinti", { resetting = false }) { robot.calibrate("reset") }
}

@Composable
private fun Hint(text: String) = Text(text, style = MaterialTheme.typography.bodySmall)

@Composable
private fun Stepper(title: String, value: Double?, enabled: Boolean, unit: String, step: Double = 1.0, onChange: (Double) -> Unit) {
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Text(title, Modifier.weight(1f))
        FilledTonalButton({ onChange(value!! - step) }, enabled = enabled && value != null, contentPadding = PaddingValues(4.dp)) { Text("−") }
        Text(value?.let { it.format(1) + unit } ?: "–", Modifier.width(56.dp), fontWeight = FontWeight.Bold, textAlign = TextAlign.Center)
        FilledTonalButton({ onChange(value!! + step) }, enabled = enabled && value != null, contentPadding = PaddingValues(4.dp)) { Text("+") }
    }
}
