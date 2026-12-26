package lt.picarx.robot

import android.Manifest
import android.content.pm.PackageManager
import android.net.Uri
import android.os.Build
import android.provider.OpenableColumns
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ExperimentalLayoutApi
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.grid.GridCells
import androidx.compose.foundation.lazy.grid.GridItemSpan
import androidx.compose.foundation.lazy.grid.LazyVerticalGrid
import androidx.compose.foundation.lazy.grid.items
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Add
import androidx.compose.material.icons.filled.Delete
import androidx.compose.material.icons.filled.Download
import androidx.compose.material.icons.filled.PhotoCamera
import androidx.compose.material.icons.filled.Refresh
import androidx.compose.material.icons.filled.Save
import androidx.compose.material.icons.filled.Search
import androidx.compose.material.icons.filled.Upload
import androidx.compose.material.icons.filled.Visibility
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.AssistChip
import androidx.compose.material3.Button
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.FilledTonalButton
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.repeatOnLifecycle
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.abs
import kotlin.math.roundToInt

@Composable
fun Confirm(title: String, text: String, action: String, onClose: () -> Unit, onConfirm: () -> Unit) = AlertDialog(
    onDismissRequest = onClose, title = { Text(title) }, text = { Text(text) },
    confirmButton = { TextButton({ onClose(); onConfirm() }) { Text(action) } },
    dismissButton = { TextButton(onClose) { Text("Atšaukti") } },
)

private val mapName = Regex("[A-Za-z0-9_][A-Za-z0-9_-]{0,59}")

/** Turns a file name into a map name the robot accepts. */
fun cleanName(text: String): String {
    val plain = text.map { c -> "ąčęėįšųūžĄČĘĖĮŠŲŪŽ".indexOf(c).let { if (it < 0) c else "aceeisuuzACEEISUUZ"[it] } }.joinToString("")
    return plain.replace(Regex("[^A-Za-z0-9_-]+"), "_").trimStart('-').take(60)
}

@Composable
private fun NameDialog(title: String, action: String, initial: String, taken: List<String>, onClose: () -> Unit, onDone: (String) -> Unit) {
    var name by rememberSaveable { mutableStateOf(initial) }
    val problem = when {
        !mapName.matches(name) -> "Tik lotyniškos raidės be ženklų, skaičiai, _ ir -"
        name in taken -> "Toks žemėlapis robote jau yra"
        else -> null
    }
    AlertDialog(
        onDismissRequest = onClose, title = { Text(title) },
        text = {
            OutlinedTextField(name, { name = it }, label = { Text("Pavadinimas") }, singleLine = true,
                isError = problem != null, supportingText = { problem?.let { Text(it) } })
        },
        confirmButton = { TextButton({ onClose(); onDone(name) }, enabled = problem == null) { Text(action) } },
        dismissButton = { TextButton(onClose) { Text("Atšaukti") } },
    )
}

fun stamp(pattern: String, seconds: Long = System.currentTimeMillis() / 1000) =
    SimpleDateFormat(pattern, Locale("lt")).format(Date(seconds * 1000))

// --- maps ---

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun MapsScreen(robot: RobotViewModel) {
    val state = robot.state
    val context = LocalContext.current
    var saving by rememberSaveable { mutableStateOf(false) }
    var starting by rememberSaveable { mutableStateOf(false) }
    var using by rememberSaveable { mutableStateOf<String?>(null) }
    var deleting by rememberSaveable { mutableStateOf<String?>(null) }
    var viewing by rememberSaveable { mutableStateOf<String?>(null) }
    var downloading by rememberSaveable { mutableStateOf<String?>(null) }
    var sending by rememberSaveable { mutableStateOf<Uri?>(null) }
    val names = robot.maps.map { it.name }

    LaunchedEffect(robot.connected, state.busy.isEmpty()) { if (robot.connected && state.busy.isEmpty()) robot.loadMaps() }

    val saveTo = rememberLauncherForActivityResult(ActivityResultContracts.CreateDocument("application/zip")) { uri ->
        val name = downloading
        if (uri != null && name != null) robot.download(name, uri)
        downloading = null
    }
    val pick = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { sending = it }

    val viewed = robot.maps.firstOrNull { it.name == viewing }
    if (viewed != null) {
        BackHandler { viewing = null }
        Column {
            Row(Modifier.padding(horizontal = 12.dp, vertical = 6.dp), verticalAlignment = Alignment.CenterVertically) {
                Text(viewed.name, Modifier.weight(1f), style = MaterialTheme.typography.titleMedium)
                TextButton({ viewing = null }) { Text("Uždaryti") }
            }
            MapView(robot.thumbs[viewed.name], viewed.info, Modifier.weight(1f))
        }
        return
    }

    val idle = robot.connected && state.busy.isEmpty() && !state.auto && robot.working == null
    LazyColumn(contentPadding = PaddingValues(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp)) {
        item {
            Section(when {
                state.map == null -> "Dabar žemėlapis nenaudojamas"
                state.active == null -> "Naudojamas naujas, dar neišsaugotas žemėlapis"
                else -> "Naudojamas žemėlapis „${state.active}“"
            }) {
                FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Button({ saving = true }, enabled = idle && state.map != null && state.on) {
                        Icon(Icons.Filled.Save, null); Text("Išsaugoti dabartinį", Modifier.padding(start = 6.dp))
                    }
                    FilledTonalButton({ pick.launch(arrayOf("application/zip", "application/x-zip-compressed", "application/octet-stream")) }, enabled = idle) {
                        Icon(Icons.Filled.Upload, null); Text("Nusiųsti į robotą", Modifier.padding(start = 6.dp))
                    }
                    FilledTonalButton({ starting = true }, enabled = idle) {
                        Icon(Icons.Filled.Add, null); Text("Pradėti naują", Modifier.padding(start = 6.dp))
                    }
                    IconButton(robot::loadMaps, enabled = robot.connected) { Icon(Icons.Filled.Refresh, "Atnaujinti sąrašą") }
                }
            }
        }
        if (robot.maps.isEmpty()) item {
            Text(if (robot.connected) "Robote dar nėra išsaugotų žemėlapių." else "Nėra ryšio su robotu.", Modifier.padding(12.dp))
        }
        items(robot.maps, key = { it.name }) { m ->
            Surface(shape = RoundedCornerShape(16.dp), color = if (m.name == state.active) MaterialTheme.colorScheme.primaryContainer else MaterialTheme.colorScheme.surfaceContainer) {
                Row(Modifier.fillMaxWidth().padding(12.dp), horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                    Box(Modifier.size(96.dp).clip(RoundedCornerShape(10.dp)).background(MapUnknown), contentAlignment = Alignment.Center) {
                        robot.thumbs[m.name]?.let { Image(remember(it) { it.asImageBitmap() }, null, Modifier.fillMaxSize(), contentScale = ContentScale.Fit) }
                    }
                    Column(Modifier.weight(1f)) {
                        Text(m.name, fontWeight = FontWeight.Bold)
                        val w = (m.info.width * m.info.resolution).toDouble().format(1)
                        val h = (m.info.height * m.info.resolution).toDouble().format(1)
                        Text("${stamp("yyyy-MM-dd HH:mm", m.saved)} · $w × $h m · ${(m.size / 1e6).format(1)} MB", style = MaterialTheme.typography.bodySmall)
                        if (!m.usable) Text("Tik peržiūrai: nėra „slam_toolbox“ duomenų", style = MaterialTheme.typography.bodySmall)
                        FlowRow(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalArrangement = Arrangement.Center) {
                            if (m.name == state.active) AssistChip({}, { Text("Naudojamas") })
                            else if (m.usable) Button({ using = m.name }, enabled = idle) { Text("Naudoti") }
                            IconButton({ viewing = m.name }) { Icon(Icons.Filled.Visibility, "Peržiūrėti") }
                            IconButton({ downloading = m.name; saveTo.launch("${m.name}.zip") }, enabled = robot.connected && robot.working == null) {
                                Icon(Icons.Filled.Download, "Atsisiųsti")
                            }
                            if (m.name != state.active) IconButton({ deleting = m.name }, enabled = idle) {
                                Icon(Icons.Filled.Delete, "Ištrinti")
                            }
                        }
                    }
                }
            }
        }
    }

    val unsaved = state.map != null && state.on && state.active == null // a saved map in use is updated by the robot itself
    if (saving) NameDialog("Išsaugoti žemėlapį", "Išsaugoti", "map_" + stamp("yyyy-MM-dd_HHmm"), names, { saving = false }, robot::saveMap)
    sending?.let { uri ->
        val name = remember(uri) {
            context.contentResolver.query(uri, arrayOf(OpenableColumns.DISPLAY_NAME), null, null, null)
                ?.use { if (it.moveToFirst()) it.getString(0) else null }.orEmpty().removeSuffix(".zip")
        }
        NameDialog("Nusiųsti į robotą", "Siųsti", cleanName(name), names, { sending = null }) { robot.upload(it, uri) }
    }
    if (starting) Confirm("Pradėti naują žemėlapį?",
        (if (unsaved) "Dabartinis žemėlapis, jei jo neišsaugojote, dings. " else "") + "Roboto sistema bus paleista iš naujo, tai trunka iki minutės.",
        "Pradėti", { starting = false }, robot::newMap)
    deleting?.let { name ->
        Confirm("Ištrinti „$name“?",
            "Žemėlapis bus ištrintas iš roboto visam laikui. Jei jo dar gali prireikti, pirma atsisiųskite.",
            "Ištrinti", { deleting = null }) { robot.deleteMap(name) }
    }
    using?.let { name ->
        Confirm("Naudoti „$name“?",
            (if (unsaved) "Dabartinis neišsaugotas žemėlapis dings. " else "") +
                "Robotas laikys, kad stovi ten, kur stovėjo išsaugant žemėlapį. Jei stovi kitur, valdymo lange nurodykite jo vietą.",
            "Naudoti", { using = null }) { robot.activate(name) }
    }
}

// --- camera ---

@Composable
fun CameraScreen(robot: RobotViewModel, wide: Boolean) {
    val owner = LocalLifecycleOwner.current
    LaunchedEffect(owner) { owner.lifecycle.repeatOnLifecycle(Lifecycle.State.STARTED) { robot.watchCamera() } }
    if (wide) Row(Modifier.fillMaxSize()) {
        Picture(robot, Modifier.weight(1f).fillMaxHeight())
        CameraControls(robot, Modifier.width(360.dp).fillMaxHeight())
    } else Column(Modifier.fillMaxSize()) {
        Picture(robot, Modifier.fillMaxWidth().aspectRatio(820f / 616f))
        CameraControls(robot, Modifier.weight(1f).fillMaxWidth())
    }
}

@Composable
fun Picture(robot: RobotViewModel, modifier: Modifier) = Box(modifier.background(Color.Black), contentAlignment = Alignment.Center) {
    robot.frame?.let { Image(remember(it) { it.asImageBitmap() }, "Kameros vaizdas", Modifier.fillMaxSize(), contentScale = ContentScale.Fit) }
    val note = when {
        !robot.connected -> "Nėra ryšio su robotu"
        robot.cameraProblem.isNotEmpty() -> robot.cameraProblem
        robot.state.auto && robot.state.mode != "turn" -> "Robotas važiuoja pats: vaizdas atsinaujina prieš kiekvieną žingsnį"
        robot.frame == null -> "Įjungiama kamera…"
        else -> null
    }
    if (note != null) Text(note, Modifier.align(Alignment.BottomCenter).padding(10.dp).background(Color(0xB3000000), RoundedCornerShape(8.dp)).padding(10.dp, 5.dp), color = Color.White)
}

@Composable
private fun CameraControls(robot: RobotViewModel, modifier: Modifier) {
    val context = LocalContext.current
    val permission = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) {
        if (it) robot.photo() else robot.message = "Be leidimo nuotraukos išsaugoti negalima"
    }
    var pan by rememberSaveable { mutableFloatStateOf(0f) }
    var tilt by rememberSaveable { mutableFloatStateOf(-5f) }
    // starting to drive turns the camera forward again
    LaunchedEffect(robot.state.auto) { if (robot.state.auto) { pan = 0f; tilt = -5f } }
    val free = robot.connected && robot.state.on && !robot.state.auto
    Column(modifier.verticalScroll(rememberScrollState()).padding(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp)) {
        Button({
            val ask = Build.VERSION.SDK_INT < 29 &&
                context.checkSelfPermission(Manifest.permission.WRITE_EXTERNAL_STORAGE) != PackageManager.PERMISSION_GRANTED
            if (ask) permission.launch(Manifest.permission.WRITE_EXTERNAL_STORAGE) else robot.photo()
        }, Modifier.fillMaxWidth().height(56.dp), enabled = robot.connected && robot.working == null) {
            Icon(Icons.Filled.PhotoCamera, null)
            Text("Fotografuoti", Modifier.padding(start = 8.dp))
        }
        DrivePad(robot)
        Section("Kameros kryptis") {
            Text("Į šonus: ${pan.roundToInt()}°")
            Slider(pan, { pan = it }, enabled = free, valueRange = -35f..35f, onValueChangeFinished = { robot.aim(pan, tilt) })
            Text("Aukštyn ir žemyn: ${tilt.roundToInt()}°")
            Slider(tilt, { tilt = it }, enabled = free, valueRange = -35f..35f, onValueChangeFinished = { robot.aim(pan, tilt) })
            OutlinedButton({ pan = 0f; tilt = -5f; robot.aim(pan, tilt) }, enabled = free) { Text("Žiūrėti tiesiai") }
        }
    }
}

// --- sensors ---

private data class Tile(val title: String, val value: String, val note: String = "", val alert: Boolean = false)

private fun tiles(s: Sensors): List<Tile> {
    fun value(v: Double?, digits: Int, unit: String) = v?.let { "${it.format(digits)} $unit" } ?: "–"
    fun way(v: Double?, limit: Double) = Tile("", if (v == null && s.points > 0) "laisva" else value(v, 2, "m"),
        if (v != null && v < limit) "per arti: ta kryptimi nevažiuos" else "lidaras", v != null && v < limit)
    val limit = s.cal?.floor ?: 200 // a threshold close under them reads up to a quarter less, a drop even less
    val floor = s.gray.isNotEmpty() && s.gray.min() < limit * 0.75
    return listOf(
        Tile("Baterija", value(s.battery, 2, "V"), if (batteryLow(s.battery)) "laikas įkrauti" else "", batteryLow(s.battery)),
        way(s.front, 0.28).copy(title = "Kliūtis priekyje"),
        way(s.back, 0.25).copy(title = "Kliūtis už nugaros"),
        Tile("Ultragarsas", value(s.sonar, 0, "cm"), if (s.sonar == null) "aido nėra" else "priekyje", s.sonar != null && s.sonar < 15),
        Tile("Grindų jutikliai", s.gray.joinToString(" · ").ifEmpty { "–" }, if (floor) "nemato grindų!" else "kairė · vidurys · dešinė", floor),
        Tile("Lidaro taškai", "${s.points}", if (s.points == 0) "duomenų nėra" else "viename apsisukime"),
        Tile("Kryptis", value(s.imu?.yaw, 0, "°"), "IMU"),
        Tile("Sukimosi greitis", value(s.imu?.rate, 0, "°/s"), "IMU, + kairėn"),
        Tile("Pasvirimas", s.imu?.let { "${it.roll.format(0)}° / ${it.pitch.format(0)}°" } ?: "–", "į šoną / pirmyn", s.imu != null && (abs(s.imu.roll) > 20 || abs(s.imu.pitch) > 20)),
        Tile("Pagreitis", value(s.imu?.accel, 1, "m/s²"), "ramybėje apie 9,8"),
        Tile("Procesorius", value(s.cpu, 0, "°C"), "apkrova ${s.load?.format(1) ?: "–"}", (s.cpu ?: 0.0) > 80),
    )
}

@OptIn(ExperimentalLayoutApi::class)
@Composable
fun SensorsScreen(robot: RobotViewModel) {
    val state = robot.state
    if (!robot.connected) {
        Text(robot.problem.ifEmpty { "Nėra ryšio su robotu" }, Modifier.padding(24.dp))
        return
    }
    var calibrating by rememberSaveable { mutableStateOf(false) }
    if (calibrating) {
        CalibrationScreen(robot) { calibrating = false }
        return
    }
    var checkingBattery by rememberSaveable { mutableStateOf(false) }
    if (checkingBattery) BatteryDialog(robot) { checkingBattery = false }
    LazyVerticalGrid(GridCells.Adaptive(160.dp), contentPadding = PaddingValues(12.dp),
        horizontalArrangement = Arrangement.spacedBy(10.dp), verticalArrangement = Arrangement.spacedBy(10.dp)) {
        if (!state.on) item(span = { GridItemSpan(maxLineSpan) }) {
            Text("Roboto sistema išjungta, todėl daugumos duomenų nėra.", Modifier.padding(4.dp))
        }
        item(span = { GridItemSpan(maxLineSpan) }) {
            FlowRow(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                FilledTonalButton({ checkingBattery = true }) { Text("Patikrinti akumuliatorių") }
                FilledTonalButton({ calibrating = true }, enabled = state.on && !state.auto) { Text("Kalibruoti kamerą ir jutiklius") }
            }
        }
        items(tiles(state.sensors)) { t ->
            Surface(shape = RoundedCornerShape(16.dp), color = if (t.alert) MaterialTheme.colorScheme.errorContainer else MaterialTheme.colorScheme.surfaceContainer) {
                Column(Modifier.fillMaxWidth().height(104.dp).padding(12.dp), verticalArrangement = Arrangement.SpaceBetween) {
                    Text(t.title, style = MaterialTheme.typography.labelLarge)
                    Text(t.value, style = MaterialTheme.typography.titleLarge, fontWeight = FontWeight.Bold, maxLines = 1)
                    Text(t.note, style = MaterialTheme.typography.bodySmall)
                }
            }
        }
        item(span = { GridItemSpan(maxLineSpan) }) {
            Section("Roboto pranešimai") {
                Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
                    if (state.log.isEmpty()) Text("Pranešimų dar nėra", style = MaterialTheme.typography.bodySmall)
                    state.log.asReversed().forEach {
                        Text("${stamp("HH:mm:ss", it.time)}  ${it.text}", style = MaterialTheme.typography.bodySmall)
                    }
                }
            }
        }
    }
}

// --- connection ---

@Composable
fun SettingsScreen(robot: RobotViewModel) {
    var address by rememberSaveable { mutableStateOf(robot.address) }
    var key by rememberSaveable { mutableStateOf(robot.key) }
    var turningOff by rememberSaveable { mutableStateOf(false) }
    val state = robot.state
    Column(Modifier.verticalScroll(rememberScrollState()).padding(12.dp), verticalArrangement = Arrangement.spacedBy(12.dp)) {
        Section("Roboto adresas") {
            OutlinedTextField(address, { address = it }, Modifier.fillMaxWidth(), label = { Text("Adresas, pvz., 192.168.88.155") },
                singleLine = true, isError = address.isNotBlank() && baseUrl(address) == null)
            Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                OutlinedButton(robot::search, enabled = !robot.searching) {
                    Icon(Icons.Filled.Search, null); Text("Rasti robotą tinkle", Modifier.padding(start = 6.dp))
                }
                if (robot.searching) CircularProgressIndicator(Modifier.size(24.dp))
            }
            robot.found?.let { found ->
                if (found.isEmpty()) Text("Robotas nerastas. Ar jis įjungtas ir ar esate tame pačiame „Wi-Fi“ tinkle?")
                found.forEach { FilledTonalButton({ address = it }) { Text("Naudoti $it") } }
            }
            OutlinedTextField(key, { key = it }, Modifier.fillMaxWidth(), label = { Text("Prieigos raktas") }, singleLine = true,
                supportingText = { Text("Jį parodo robote paleistas install_app_server.sh") })
            Button({ robot.connect(address, key) }, enabled = baseUrl(address) != null && key.isNotBlank()) { Text("Prisijungti") }
            if (robot.configured) Text(if (robot.connected) "Prisijungta" else robot.problem.ifEmpty { "Jungiamasi…" },
                color = if (robot.connected) Good else MaterialTheme.colorScheme.error)
        }
        if (robot.connected) Section("Roboto sistema") {
            Text(if (state.on) "Įjungta: veikia lidaras, varikliai ir žemėlapio kūrimas." else "Išjungta: robotas nejudės.")
            if (state.on) OutlinedButton({ turningOff = true }, enabled = state.busy.isEmpty() && !state.auto) { Text("Išjungti sistemą") }
            else Button({ robot.system(true) }, enabled = state.busy.isEmpty()) { Text("Įjungti sistemą") }
        }
    }
    if (turningOff) Confirm("Išjungti roboto sistemą?", (if (state.active == null) "Neišsaugotas žemėlapis dings. " else "") + "Pats kompiuteris robote liks įjungtas.",
        "Išjungti", { turningOff = false }) { robot.system(false) }
}
