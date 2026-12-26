package lt.picarx.robot

import android.app.Application
import android.content.ContentValues
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.net.ConnectivityManager
import android.net.Uri
import android.os.Build
import android.os.Environment
import android.provider.MediaStore
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.async
import kotlinx.coroutines.awaitAll
import kotlinx.coroutines.coroutineScope
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.net.Inet4Address
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

const val MIN_SPEED = 0.10f
const val MAX_SPEED = 0.50f
const val MIN_STEER = 10  // degrees, as on the robot
const val MAX_STEER = 25
const val SPEED_STEP = 0.04f
val STEP_LENGTHS = listOf(12, 24, 36, 48, 60)  // cm

class RobotViewModel(app: Application) : AndroidViewModel(app) {
    private val prefs = app.getSharedPreferences("robot", 0)

    var address by mutableStateOf(prefs.getString("address", "").orEmpty()); private set
    var key by mutableStateOf(prefs.getString("key", "").orEmpty()); private set
    private var api: Api? = makeApi()
    val configured get() = api != null

    var state by mutableStateOf(RobotState()); private set
    var connected by mutableStateOf(false); private set
    var problem by mutableStateOf(""); private set      // why there is no connection
    var picture by mutableStateOf<Bitmap?>(null); private set
    var pictureInfo by mutableStateOf<MapInfo?>(null); private set
    var maps by mutableStateOf<List<SavedMap>>(emptyList()); private set
    var thumbs by mutableStateOf<Map<String, Bitmap>>(emptyMap()); private set
    var frame by mutableStateOf<Bitmap?>(null); private set
    var cameraProblem by mutableStateOf(""); private set
    var message by mutableStateOf<String?>(null)        // shown once at the bottom
    var working by mutableStateOf<String?>(null); private set  // a file transfer or photo
    var stopFailed by mutableStateOf(false); private set
    var speed by mutableFloatStateOf(prefs.getFloat("speed", 0.14f)); private set
    var found by mutableStateOf<List<String>?>(null); private set
    var searching by mutableStateOf(false); private set

    private fun makeApi() = baseUrl(address)?.takeIf { key.isNotBlank() }?.let { Api(it, key.trim()) }

    fun connect(newAddress: String, newKey: String) {
        address = newAddress.trim()
        key = newKey.trim()
        prefs.edit().putString("address", address).putString("key", key).apply()
        api = makeApi()
        connected = false
        problem = if (api == null) "Įveskite roboto adresą ir prieigos raktą" else "Jungiamasi…"
        state = RobotState()
        picture = null
        pictureInfo = null
        maps = emptyList()
        thumbs = emptyMap()
        frame = null
    }

    private fun explain(e: Exception): String = when (e) {
        is RobotError -> e.message.orEmpty()
        is IOException -> "Robotas nepasiekiamas. Patikrinkite, ar jis įjungtas ir ar esate tame pačiame tinkle."
        else -> e.message ?: e.toString()
    }

    /** Runs while the app is on the screen. */
    suspend fun poll() {
        while (true) {
            val robot = api
            if (robot == null) {
                delay(500)
                continue
            }
            try {
                val next = withContext(Dispatchers.IO) { robot.state() }
                if (robot !== api) continue
                state = next
                connected = true
                problem = ""
                val info = next.map
                if (info == null) {
                    picture = null
                    pictureInfo = null
                } else if (info.id != pictureInfo?.id) {
                    val bitmap = withContext(Dispatchers.IO) { decode(robot.liveMap()) }
                    // the map may have grown between the two requests: then wait for the next state
                    if (bitmap != null && bitmap.width == info.width && bitmap.height == info.height) {
                        picture = bitmap
                        pictureInfo = info
                    }
                }
                delay(if (next.on) 250 else 1000)
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                if (robot === api) {
                    if (!(e is RobotError && e.status == 404)) {
                        connected = false
                        problem = explain(e)
                    }
                    delay(1000)
                }
            }
        }
    }

    private fun decode(bytes: ByteArray): Bitmap? = BitmapFactory.decodeByteArray(bytes, 0, bytes.size)

    private fun send(path: String, body: JSONObject = JSONObject(), then: () -> Unit = {}) {
        val robot = api ?: return
        viewModelScope.launch {
            try {
                withContext(Dispatchers.IO) { robot.post(path, body) }
                then()
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                message = explain(e)
            }
        }
    }

    private fun json(vararg pairs: Pair<String, Any?>) = JSONObject().apply { pairs.forEach { put(it.first, it.second) } }

    // --- driving ---

    private var held: Pair<Int, Int>? = null
    private var driving: Job? = null

    /** Held button: direction 1 or -1; steer 1 = left, -1 = right. */
    fun hold(direction: Int, steer: Int) {
        held = direction to steer
        if (driving?.isActive == true) return
        val robot = api ?: return
        driving = viewModelScope.launch {
            // one request at a time, so that "released" is always the last one to arrive
            do {
                while (true) {
                    val (dir, side) = held ?: break
                    val body = json("dir" to dir, "steer" to side, "speed" to speed.toDouble())
                    try {
                        withContext(Dispatchers.IO) { robot.post("/api/drive", body, 500, 700) }
                    } catch (e: CancellationException) {
                        throw e
                    } catch (e: Exception) {
                        message = explain(e)
                        held = null
                    }
                    delay(100)
                }
                // if this is lost, the robot stops by itself after 0.4 s
                runCatching { withContext(Dispatchers.IO) { robot.post("/api/drive", json("dir" to 0), 500, 700) } }
            } while (held != null)  // another button was pressed meanwhile
        }
    }

    fun release() {
        held = null
    }

    /** Does nothing when another button is already held. */
    fun release(direction: Int, steer: Int) {
        if (held == direction to steer) held = null
    }

    fun stop() {
        held = null
        val robot = api ?: return
        viewModelScope.launch {
            repeat(8) {
                try {
                    withContext(Dispatchers.IO) { robot.post("/api/stop", connect = 1000, read = 1500) }
                    stopFailed = false
                    return@launch
                } catch (e: CancellationException) {
                    throw e
                } catch (_: Exception) {
                    stopFailed = true
                    delay(150)
                }
            }
            message = "STOP nepasiekė roboto!"
        }
    }

    fun changeSpeed(steps: Int) {
        speed = (speed + steps * SPEED_STEP).coerceIn(MIN_SPEED, MAX_SPEED)
        prefs.edit().putFloat("speed", speed).apply()
    }

    /** Largest turn of the front wheels, kept on the robot; it plans its own paths with it too. */
    fun changeMaxSteer(by: Int) {
        val now = state.sensors.cal?.maxSteer ?: return
        calibrate("max_steer", (now + by).coerceIn(MIN_STEER, MAX_STEER).toDouble())
    }

    fun turn(degrees: Int) = send("/api/turn", json("deg" to degrees))
    /** Drives there at once; while already driving to a goal, changes it. */
    fun goTo(p: Point) = send("/api/goal", json("x" to p.x.toDouble(), "y" to p.y.toDouble(), "go" to true))
    fun changeStep(by: Int) {
        val i = STEP_LENGTHS.indexOfLast { it <= state.step }.coerceAtLeast(0) + by
        STEP_LENGTHS.getOrNull(i)?.let { send("/api/step", json("cm" to it)) }
    }

    fun listen(on: Boolean) = send("/api/voice", json("listen" to on))
    fun repeatHeard(on: Boolean) = send("/api/voice", json("repeat" to on))
    fun say(text: String) = send("/api/voice", json("say" to text))

    fun reboot() = send("/api/reboot") { message = "Robotas perkraunamas, palaukite apie 2 minutes" }

    fun clearGoal() = send("/api/goal")
    fun driveToGoal() = send("/api/start", json("what" to "goal"))
    fun explore(steps: Int) = send("/api/start", json("what" to "explore", "steps" to steps))
    fun system(on: Boolean) = send("/api/system", json("on" to on))
    fun calibrate(what: String, value: Double? = null) = send("/api/calibrate", json("what" to what, "value" to value))
    fun checkBattery() = send("/api/battery/check")
    fun aim(pan: Float, tilt: Float) = send("/api/camera/aim", json("pan" to pan.toDouble(), "tilt" to tilt.toDouble()))

    // --- maps ---

    fun loadMaps() {
        val robot = api ?: return
        viewModelScope.launch {
            try {
                val list = withContext(Dispatchers.IO) { robot.maps() }
                maps = list
                thumbs = thumbs.filterKeys { name -> list.any { it.name == name } }
                for (m in list) if (m.name !in thumbs) {
                    val bitmap = withContext(Dispatchers.IO) { runCatching { decode(robot.mapPicture(m.name)) }.getOrNull() }
                    if (bitmap != null) thumbs = thumbs + (m.name to bitmap)
                }
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                message = explain(e)
            }
        }
    }

    fun saveMap(name: String) = send("/api/maps/save", json("name" to name))
    fun deleteMap(name: String) = send("/api/maps/delete", json("name" to name)) {
        message = "Žemėlapis „$name“ ištrintas"
        loadMaps()
    }
    fun newMap() = send("/api/maps/new")

    /** Starts an empty map, then the robot explores by itself. */
    fun createMap(steps: Int) = send("/api/maps/new", json("explore" to true, "steps" to steps))
    fun activate(name: String, pose: Pose? = null) = send("/api/maps/activate", json("name" to name).apply {
        if (pose != null) put("pose", json("x" to pose.x.toDouble(), "y" to pose.y.toDouble(), "yaw" to pose.yaw.toDouble()))
    })

    private fun transfer(title: String, done: String, job: suspend (Api) -> Unit) {
        val robot = api ?: return
        if (working != null) return
        working = title
        viewModelScope.launch {
            try {
                withContext(Dispatchers.IO) { job(robot) }
                message = done
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                message = explain(e)
            } finally {
                working = null
            }
        }
    }

    fun download(name: String, target: Uri) = transfer("Atsisiunčiamas „$name“…", "Žemėlapis „$name“ atsisiųstas") { robot ->
        val file = File.createTempFile("map", ".zip", getApplication<Application>().cacheDir)
        try {
            file.outputStream().use { robot.download(name, it) }  // first here: no half files in Downloads
            (resolver.openOutputStream(target, "wt") ?: throw IOException()).use { out -> file.inputStream().use { it.copyTo(out) } }
        } finally {
            file.delete()
        }
    }

    fun upload(name: String, source: Uri) = transfer("Siunčiamas „$name“…", "Žemėlapis „$name“ nusiųstas į robotą") { robot ->
        val file = File.createTempFile("map", ".zip", getApplication<Application>().cacheDir)
        try {
            (resolver.openInputStream(source) ?: throw IOException()).use { input -> file.outputStream().use { input.copyTo(it) } }
            robot.upload(name, file)
        } finally {
            file.delete()
        }
        withContext(Dispatchers.Main) { loadMaps() }
    }

    private val resolver get() = getApplication<Application>().contentResolver

    // --- camera ---

    /** Runs while a camera picture is on the screen. */
    suspend fun watchCamera() {
        var last = 0L
        while (true) {
            val robot = api
            if (robot == null || !connected || working == PHOTO) {
                delay(300)
                continue
            }
            try {
                val (number, bitmap) = withContext(Dispatchers.IO) { robot.camera(last).let { it.first to decode(it.second) } }
                last = number
                if (bitmap != null) frame = bitmap
                cameraProblem = ""
            } catch (e: CancellationException) {
                throw e
            } catch (e: Exception) {
                cameraProblem = explain(e)
                delay(1000)
            }
        }
    }

    fun photo() = transfer(PHOTO, "Nuotrauka išsaugota galerijoje, aplanke „PiCarX“") { robot -> savePhoto(robot.photo()) }

    private fun savePhoto(jpeg: ByteArray) {
        val name = "PiCarX_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.ROOT).format(Date()) + ".jpg"
        val values = ContentValues().apply {
            put(MediaStore.Images.Media.DISPLAY_NAME, name)
            put(MediaStore.Images.Media.MIME_TYPE, "image/jpeg")
            if (Build.VERSION.SDK_INT >= 29) {
                put(MediaStore.Images.Media.RELATIVE_PATH, Environment.DIRECTORY_PICTURES + "/PiCarX")
            } else {
                @Suppress("DEPRECATION")
                val folder = File(Environment.getExternalStoragePublicDirectory(Environment.DIRECTORY_PICTURES), "PiCarX")
                folder.mkdirs()
                @Suppress("DEPRECATION")
                put(MediaStore.Images.Media.DATA, File(folder, name).path)
            }
        }
        val uri = resolver.insert(MediaStore.Images.Media.EXTERNAL_CONTENT_URI, values)
            ?: throw IllegalStateException("Nepavyko išsaugoti nuotraukos")
        (resolver.openOutputStream(uri) ?: throw IllegalStateException("Nepavyko išsaugoti nuotraukos")).use { it.write(jpeg) }
    }

    // --- finding the robot: its address on the home network may change ---

    fun search() {
        if (searching) return
        searching = true
        found = null
        viewModelScope.launch {
            try {
                found = withContext(Dispatchers.IO) {
                    val network = getApplication<Application>().getSystemService(ConnectivityManager::class.java)
                    val own = network.getLinkProperties(network.activeNetwork)?.linkAddresses
                        ?.map { it.address }?.filterIsInstance<Inet4Address>()?.firstOrNull { it.isSiteLocalAddress }
                    val prefix = own?.hostAddress?.substringBeforeLast('.') ?: return@withContext emptyList()
                    coroutineScope {
                        (1..254).map { n -> async { "$prefix.$n".takeIf { Api.isRobot(it) } } }.awaitAll().filterNotNull()
                    }
                }
            } finally {
                searching = false
            }
        }
    }

    companion object {
        const val PHOTO = "Fotografuojama…"
    }
}
