package lt.picarx.robot

import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.automirrored.filled.RotateLeft
import androidx.compose.material.icons.automirrored.filled.RotateRight
import androidx.compose.material.icons.filled.Add
import androidx.compose.material.icons.filled.ArrowDownward
import androidx.compose.material.icons.filled.ArrowUpward
import androidx.compose.material.icons.filled.CenterFocusStrong
import androidx.compose.material.icons.filled.Close
import androidx.compose.material.icons.filled.Explore
import androidx.compose.material.icons.filled.Flag
import androidx.compose.material.icons.filled.NorthEast
import androidx.compose.material.icons.filled.NorthWest
import androidx.compose.material.icons.filled.PersonPinCircle
import androidx.compose.material.icons.filled.Remove
import androidx.compose.material.icons.filled.SouthEast
import androidx.compose.material.icons.filled.SouthWest
import androidx.compose.material3.Button
import androidx.compose.material3.FilledTonalButton
import androidx.compose.material3.FilterChip
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.SmallFloatingActionButton
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.alpha
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import kotlin.math.roundToInt

@Composable
fun DriveScreen(robot: RobotViewModel, wide: Boolean) {
    if (wide) Row(Modifier.fillMaxSize()) {
        LiveMap(robot, Modifier.weight(1f).fillMaxHeight())
        Controls(robot, Modifier.width(360.dp).fillMaxHeight())
    } else Column(Modifier.fillMaxSize()) {
        LiveMap(robot, Modifier.weight(1f).fillMaxWidth())
        Controls(robot, Modifier.weight(1f).fillMaxWidth())
    }
}

@Composable
private fun LiveMap(robot: RobotViewModel, modifier: Modifier) {
    val state = robot.state
    var fit by remember { mutableIntStateOf(0) }
    var placing by remember { mutableStateOf(false) }
    var placed by remember { mutableStateOf<Pose?>(null) }
    var askPlace by remember { mutableStateOf(false) }
    fun finish() {
        placing = false
        placed = null
    }
    Box(modifier) {
        MapView(
            robot.picture, robot.pictureInfo, robot = state.pose, goal = state.goal, path = state.path,
            scan = state.scan, marked = placed, fitRequest = fit,
            onTap = { if (robot.connected && state.busy.isEmpty()) robot.goTo(it) },
            onPose = if (placing) { { placed = it } } else null,
        )
        if (robot.pictureInfo == null) Column(
            Modifier.align(Alignment.Center).padding(24.dp), horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            Text(when {
                !robot.connected -> robot.problem.ifEmpty { "Nėra ryšio su robotu" }
                state.busy.isNotEmpty() -> "Palaukite…"
                state.on -> "Laukiama žemėlapio…"
                else -> "Įjungus sistemą, robotas stovėdamas ieškos savo vietos paskutiniame ir kituose išsaugotuose žemėlapiuose. Neradęs pradės naują."
            }, color = Color(0xFF263230))
            if (robot.connected && !state.on && state.busy.isEmpty()) Button({ robot.system(true) }) { Text("Įjungti roboto sistemą") }
        } else {
            Column(Modifier.align(Alignment.TopEnd).padding(10.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                SmallFloatingActionButton({ fit++ }) { Icon(Icons.Filled.CenterFocusStrong, "Rodyti visą žemėlapį") }
                if (state.active != null && !state.auto && !placing) SmallFloatingActionButton({ placing = true }) {
                    Icon(Icons.Filled.PersonPinCircle, "Nurodyti, kur stovi robotas")
                }
            }
            Label(when {
                placing -> "Palieskite, kur stovi robotas, ir vilkite ta kryptimi, į kurią jis žiūri"
                state.active != null -> "Žemėlapis: ${state.active}"
                else -> "Naujas, dar neišsaugotas žemėlapis"
            }, Modifier.align(Alignment.TopStart))
            if (placing) Row(Modifier.align(Alignment.BottomCenter).padding(10.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                FilledTonalButton(::finish) { Text("Atšaukti") }
                Button({ askPlace = true }, enabled = placed != null) { Text("Robotas čia") }
            } else if (state.pose != null) {
                Label(if (state.mode == "goal") "Palieskite kitą vietą, kad pakeistumėte tikslą"
                      else "Palieskite žemėlapį – robotas važiuos ten", Modifier.align(Alignment.BottomStart))
            }
        }
    }
    if (askPlace) Confirm(
        "Perkelti robotą žemėlapyje?",
        "Žemėlapis „${state.active}“ bus įkeltas iš naujo su nurodyta roboto vieta. Nuo išsaugojimo nubraižyti pakeitimai dings.",
        "Perkelti", { askPlace = false },
    ) {
        state.active?.let { robot.activate(it, placed) }
        finish()
    }
}

@Composable
private fun Label(text: String, modifier: Modifier) = Surface(
    modifier.padding(10.dp).padding(end = 56.dp), shape = RoundedCornerShape(8.dp), color = Color(0xE6FFFFFF), contentColor = Color(0xFF263230),
) { Text(text, Modifier.padding(horizontal = 10.dp, vertical = 5.dp), style = MaterialTheme.typography.bodySmall) }

@Composable
private fun Controls(robot: RobotViewModel, modifier: Modifier) {
    Column(modifier.verticalScroll(rememberScrollState()).padding(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp)) {
        DrivePad(robot)
        AutoPanel(robot)
        TurnPanel(robot)
        if (robot.state.on) Section("Paskutinis roboto pranešimas") {
            Text(robot.state.log.lastOrNull()?.text ?: "Pranešimų dar nėra", style = MaterialTheme.typography.bodySmall)
        }
    }
}

@Composable
private fun AutoPanel(robot: RobotViewModel) {
    val state = robot.state
    val ready = robot.connected && state.on && state.busy.isEmpty() && state.pose != null && !state.auto
    var steps by rememberSaveable { mutableIntStateOf(30) }
    var creating by rememberSaveable { mutableStateOf(false) }
    if (creating) Confirm("Sukurti naują žemėlapį?",
        (if (state.on && state.map != null && state.active == null) "Dabartinis žemėlapis, jei jo neišsaugojote, dings. " else "") +
            "Iki minutės truks paruošimas, tada robotas pats važiuos ir tyrinės aplinką (iki $steps žingsnių), apeidamas kliūtis. Būkite šalia. Baigus žemėlapį išsaugokite skiltyje „Žemėlapiai“.",
        "Kurti ir važiuoti", { creating = false }) { robot.createMap(steps) }
    Section("Robotas važiuoja pats") {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            Button(robot::driveToGoal, Modifier.weight(1f).height(52.dp), enabled = ready && state.goal != null) {
                Icon(Icons.Filled.Flag, null)
                Text(if (state.mode == "goal") "Važiuoja į tikslą" else if (state.goal == null) "Palieskite tikslą žemėlapyje" else "Tęsti kelią į tikslą", Modifier.padding(start = 6.dp))
            }
            if (state.goal != null && !state.auto) TextButton(robot::clearGoal) {
                Icon(Icons.Filled.Close, "Išvalyti tikslą")
            }
        }
        FilledTonalButton({ robot.explore(steps) }, Modifier.fillMaxWidth().height(52.dp), enabled = ready) {
            Icon(Icons.Filled.Explore, null)
            Text("Tęsti šio žemėlapio tyrinėjimą", Modifier.padding(start = 6.dp))
        }
        FilledTonalButton({ creating = true }, Modifier.fillMaxWidth().height(52.dp), enabled = robot.connected && state.busy.isEmpty() && !state.auto) {
            Icon(Icons.Filled.Add, null)
            Text("Sukurti naują žemėlapį", Modifier.padding(start = 6.dp))
        }
        Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            Text("Tyrinėti žingsnių:")
            listOf(10, 30, 100).forEach { FilterChip(steps == it, { steps = it }, { Text("$it") }) }
        }
        StepLength(robot)
    }
}

/** Works while driving too: the next step already has the new length. */
@Composable
private fun StepLength(robot: RobotViewModel) {
    val step = robot.state.step
    val ready = robot.connected && robot.state.busy.isEmpty()
    Text("Ilgiausias žingsnis", style = MaterialTheme.typography.labelLarge)
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        FilledTonalButton({ robot.changeStep(-1) }, Modifier.weight(1f), enabled = ready && step > STEP_LENGTHS.first(), contentPadding = PaddingValues(8.dp)) {
            Icon(Icons.Filled.Remove, null, Modifier.size(18.dp))
            Text("Trumpiau", maxLines = 1)
        }
        Text("$step cm", fontWeight = FontWeight.Bold)
        FilledTonalButton({ robot.changeStep(1) }, Modifier.weight(1f), enabled = ready && step < STEP_LENGTHS.last(), contentPadding = PaddingValues(8.dp)) {
            Icon(Icons.Filled.Add, null, Modifier.size(18.dp))
            Text("Ilgiau", maxLines = 1)
        }
    }
    Text("Prie kliūčių, posūkiuose ir atbulomis žingsniai lieka trumpi.", style = MaterialTheme.typography.bodySmall,
        color = MaterialTheme.colorScheme.onSurfaceVariant)
}

/** Hold to drive; letting go stops the robot. */
@Composable
fun DrivePad(robot: RobotViewModel) {
    val state = robot.state
    val ready = robot.connected && state.on && state.busy.isEmpty() && !state.auto
    Section("Laikykite nuspaudę – robotas važiuoja") {
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            HoldButton(Icons.Filled.NorthWest, "Pirmyn kairėn", ready, robot, 1, 1, Modifier.weight(1f))
            HoldButton(Icons.Filled.ArrowUpward, "Pirmyn", ready, robot, 1, 0, Modifier.weight(1.4f), "Pirmyn")
            HoldButton(Icons.Filled.NorthEast, "Pirmyn dešinėn", ready, robot, 1, -1, Modifier.weight(1f))
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            HoldButton(Icons.Filled.SouthWest, "Atgal kairėn", ready, robot, -1, 1, Modifier.weight(1f))
            HoldButton(Icons.Filled.ArrowDownward, "Atgal", ready, robot, -1, 0, Modifier.weight(1.4f), "Atgal")
            HoldButton(Icons.Filled.SouthEast, "Atgal dešinėn", ready, robot, -1, -1, Modifier.weight(1f))
        }
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            FilledTonalButton({ robot.changeSpeed(-1) }, Modifier.weight(1f), enabled = robot.speed > MIN_SPEED + 0.001f, contentPadding = PaddingValues(8.dp)) {
                Icon(Icons.Filled.Remove, null, Modifier.size(18.dp))
                Text("Lėčiau", maxLines = 1)
            }
            Text("${(robot.speed * 100).roundToInt()} cm/s", fontWeight = FontWeight.Bold)
            FilledTonalButton({ robot.changeSpeed(1) }, Modifier.weight(1f), enabled = robot.speed < MAX_SPEED - 0.001f, contentPadding = PaddingValues(8.dp)) {
                Icon(Icons.Filled.Add, null, Modifier.size(18.dp))
                Text("Greičiau", maxLines = 1)
            }
        }
        val steer = state.sensors.cal?.maxSteer
        val canChange = ready && state.mode == "idle" && steer != null
        Text("Didžiausias ratų posūkio kampas", style = MaterialTheme.typography.labelLarge)
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            FilledTonalButton({ robot.changeMaxSteer(-1) }, Modifier.weight(1f), enabled = canChange && steer!! > MIN_STEER, contentPadding = PaddingValues(8.dp)) {
                Icon(Icons.Filled.Remove, null, Modifier.size(18.dp))
                Text("Mažiau", maxLines = 1)
            }
            Text(steer?.let { "$it°" } ?: "–", fontWeight = FontWeight.Bold)
            FilledTonalButton({ robot.changeMaxSteer(1) }, Modifier.weight(1f), enabled = canChange && steer!! < MAX_STEER, contentPadding = PaddingValues(8.dp)) {
                Icon(Icons.Filled.Add, null, Modifier.size(18.dp))
                Text("Daugiau", maxLines = 1)
            }
        }
        Text("Didesnis kampas – staigesnis posūkis. Jei priekiniai ratai stringa ar slysta, sumažinkite. Galioja ir robotui važiuojant pačiam.",
            style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
    }
}

@Composable
private fun HoldButton(
    icon: ImageVector, description: String, enabled: Boolean, robot: RobotViewModel,
    direction: Int, steer: Int, modifier: Modifier, label: String? = null,
) {
    var pressed by remember { mutableStateOf(false) }
    val active by rememberUpdatedState(enabled)
    Surface(
        modifier.height(60.dp).alpha(if (enabled) 1f else 0.4f).pointerInput(Unit) {
            awaitEachGesture {
                awaitFirstDown().consume()
                if (!active) return@awaitEachGesture
                pressed = true
                robot.hold(direction, steer)
                try {
                    do {
                        val event = awaitPointerEvent()
                        event.changes.forEach { it.consume() }
                    } while (event.changes.any { it.pressed })
                } finally {  // also when the finger is taken over or the screen goes away
                    pressed = false
                    robot.release(direction, steer)
                }
            }
        },
        shape = RoundedCornerShape(14.dp),
        color = if (pressed) MaterialTheme.colorScheme.primary else MaterialTheme.colorScheme.primaryContainer,
        contentColor = if (pressed) MaterialTheme.colorScheme.onPrimary else MaterialTheme.colorScheme.onPrimaryContainer,
    ) {
        Row(horizontalArrangement = Arrangement.Center, verticalAlignment = Alignment.CenterVertically) {
            Icon(icon, description)
            if (label != null) Text(label, Modifier.padding(start = 6.dp), fontWeight = FontWeight.Medium)
        }
    }
}

@Composable
private fun TurnPanel(robot: RobotViewModel) {
    val state = robot.state
    val ready = robot.connected && state.on && state.busy.isEmpty() && state.pose != null && !state.auto
    var text by rememberSaveable { mutableStateOf("90") }
    val degrees = text.toIntOrNull()?.takeIf { it in 10..180 }
    Section("Pasisukti nurodytu kampu") {
        Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(8.dp), verticalAlignment = Alignment.CenterVertically) {
            OutlinedTextField(
                text, { text = it.filter(Char::isDigit).take(3) }, Modifier.width(88.dp), suffix = { Text("°") }, singleLine = true,
                isError = degrees == null, keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
            )
            listOf(45, 90, 180).forEach { FilterChip(text == "$it", { text = "$it" }, { Text("$it°") }) }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            FilledTonalButton({ degrees?.let { robot.turn(it) } }, Modifier.weight(1f).height(52.dp), enabled = ready && degrees != null) {
                Icon(Icons.AutoMirrored.Filled.RotateLeft, null)
                Text("Kairėn", Modifier.padding(start = 6.dp))
            }
            FilledTonalButton({ degrees?.let { robot.turn(-it) } }, Modifier.weight(1f).height(52.dp), enabled = ready && degrees != null) {
                Text("Dešinėn", Modifier.padding(end = 6.dp))
                Icon(Icons.AutoMirrored.Filled.RotateRight, null)
            }
        }
        Text(if (degrees == null) "Įveskite nuo 10 iki 180 laipsnių"
             else "Robotas vietoje suktis negali: jis pasisuks keliais trumpais judesiais pirmyn ir atgal, maždaug 7° tikslumu.",
            style = MaterialTheme.typography.bodySmall,
            color = if (degrees == null) MaterialTheme.colorScheme.error else MaterialTheme.colorScheme.onSurfaceVariant)
    }
}
