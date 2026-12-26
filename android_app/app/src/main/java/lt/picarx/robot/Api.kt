package lt.picarx.robot

import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.io.OutputStream
import java.net.HttpURLConnection
import java.net.URL
import kotlin.math.roundToInt

/** The robot understood the request and refused it, or could not carry it out. */
class RobotError(val status: Int, message: String) : IOException(message)

data class Pose(val x: Float, val y: Float, val yaw: Float)
data class Point(val x: Float, val y: Float)
data class MapInfo(val id: Long, val resolution: Float, val originX: Float, val originY: Float,
                   val width: Int, val height: Int)
data class SavedMap(val name: String, val info: MapInfo, val size: Long, val saved: Long, val usable: Boolean)
data class Imu(val roll: Double, val pitch: Double, val yaw: Double, val rate: Double, val accel: Double)
data class LogLine(val time: Long, val text: String)
data class VoiceLine(val id: Long, val time: Long, val said: Boolean, val text: String, val command: String?)
data class Voice(
    val listening: Boolean = false, val repeat: Boolean = false, val state: String = "off",
    val partial: String = "", val error: String = "", val lines: List<VoiceLine> = emptyList(),
)

data class Calibration(val pan: Double, val tilt: Double, val steer: Double, val sonar: Double, val floor: Int, val gyro: Double, val balance: Double, val swap: Boolean, val maxSteer: Int?, val note: String)

/** Result of the last battery check; [driving] is the lowest voltage of a recent drive. */
data class BatteryCheck(val volts: Double, val percent: Int, val level: String, val text: String, val driving: Double?, val time: Long)

data class Sensors(
    val battery: Double? = null, val sonar: Double? = null, val gray: List<Int> = emptyList(),
    val front: Double? = null, val back: Double? = null, val imu: Imu? = null,
    val points: Int = 0, val cpu: Double? = null, val load: Double? = null,
    val cal: Calibration? = null,
)

data class RobotState(
    val on: Boolean = false, val busy: String = "", val error: String = "", val mode: String = "idle",
    val status: String? = null, val log: List<LogLine> = emptyList(), val pose: Pose? = null,
    val goal: Point? = null, val path: List<Point> = emptyList(), val scan: List<Point> = emptyList(),
    val active: String? = null, val map: MapInfo? = null, val step: Int = 48, val sensors: Sensors = Sensors(),
    val batteryCheck: BatteryCheck? = null,
    val voice: Voice? = null,
) {
    /** The robot is driving by itself. */
    val auto get() = mode == "goal" || mode == "explore" || mode == "turn"
}

private fun JSONObject.double(key: String): Double? = if (isNull(key)) null else optDouble(key).takeIf { !it.isNaN() }
private fun JSONObject.text(key: String): String? = if (isNull(key)) null else optString(key)
private fun JSONArray.float(i: Int) = getDouble(i).toFloat()
private fun JSONArray.point() = Point(float(0), float(1))
private fun <T> JSONArray?.map(f: (JSONArray, Int) -> T): List<T> =
    if (this == null) emptyList() else List(length()) { f(this, it) }

private fun mapInfo(o: JSONObject, id: Long): MapInfo {
    val origin = o.getJSONArray("origin")
    return MapInfo(id, o.getDouble("resolution").toFloat(), origin.float(0), origin.float(1),
        o.getInt("width"), o.getInt("height"))
}

fun parseState(text: String): RobotState {
    val o = JSONObject(text)
    val s = o.optJSONObject("sensors") ?: JSONObject()
    return RobotState(
        on = o.optBoolean("on"), busy = o.optString("busy"), error = o.optString("error"),
        mode = o.optString("mode", "idle"), status = o.text("status"),
        log = o.optJSONArray("log").map { a, i -> a.getJSONArray(i).let { LogLine(it.getLong(0), it.getString(1)) } },
        pose = o.optJSONArray("pose")?.let { Pose(it.float(0), it.float(1), it.float(2)) },
        goal = o.optJSONArray("goal")?.point(),
        path = o.optJSONArray("path").map { a, i -> a.getJSONArray(i).point() },
        scan = o.optJSONArray("scan").map { a, i -> a.getJSONArray(i).point() },
        active = o.text("active"), step = o.optInt("step", 48),
        map = o.optJSONObject("map")?.let { mapInfo(it, it.getLong("id")) },
        batteryCheck = o.optJSONObject("battery_check")?.let {
            BatteryCheck(it.getDouble("volts"), it.getInt("percent"), it.getString("level"), it.getString("text"),
                it.double("driving"), it.getLong("time"))
        },
        voice = o.optJSONObject("voice")?.let { v ->
            Voice(v.optBoolean("listening"), v.optBoolean("repeat"), v.optString("state", "off"),
                v.optString("partial"), v.optString("error"),
                v.optJSONArray("lines").map { a, i -> a.getJSONArray(i).let {
                    VoiceLine(it.getLong(0), it.getLong(1), it.getString(2) == "said", it.getString(3),
                        if (it.isNull(4)) null else it.getString(4))
                } })
        },
        sensors = Sensors(
            battery = s.double("battery"), sonar = s.double("sonar"),
            gray = s.optJSONArray("gray").map { a, i -> a.getInt(i) },
            front = s.double("front"), back = s.double("back"),
            imu = s.optJSONObject("imu")?.let {
                Imu(it.getDouble("roll"), it.getDouble("pitch"), it.getDouble("yaw"),
                    it.getDouble("rate"), it.getDouble("accel"))
            },
            points = s.optInt("points"), cpu = s.double("cpu"), load = s.double("load"),
            cal = s.optJSONObject("cal")?.let {
                Calibration(it.getDouble("pan"), it.getDouble("tilt"), it.getDouble("steer"), it.getDouble("sonar"),
                    it.getInt("floor"), it.getDouble("gyro"),
                    it.optDouble("balance", 0.0), it.optDouble("swap", 0.0) > 0.5, it.double("max_steer")?.roundToInt(), it.optString("note"))
            },
        ),
    )
}

fun parseMaps(text: String): List<SavedMap> = JSONObject(text).getJSONArray("maps").map { a, i ->
    val o = a.getJSONObject(i)
    SavedMap(o.getString("name"), mapInfo(o, 0), o.getLong("size"), o.getLong("saved"), o.getBoolean("usable"))
}

/** "192.168.1.5", "robot:9000" or "http://…" -> "http://host:port", or null. */
fun baseUrl(address: String): String? {
    val host = address.trim().removePrefix("http://").trimEnd('/')
    val match = Regex("([A-Za-z0-9._-]+)(?::(\\d{1,5}))?").matchEntire(host) ?: return null
    return "http://${match.groupValues[1]}:${match.groupValues[2].ifEmpty { "8090" }}"
}

/** Blocking calls to app_server_node on the robot. */
class Api(private val base: String, private val key: String) {

    private fun open(path: String, method: String = "GET", connect: Int = 2000, read: Int = 6000) =
        (URL(base + path).openConnection() as HttpURLConnection).apply {
            requestMethod = method
            connectTimeout = connect
            readTimeout = read
            useCaches = false
            setRequestProperty("Authorization", "Bearer $key")
        }

    private fun <T> HttpURLConnection.result(use: HttpURLConnection.() -> T): T {
        val status = responseCode
        if (status in 200..299) return use()
        val text = errorStream?.use { it.readBytes().decodeToString() }.orEmpty()
        val message = runCatching { JSONObject(text).getString("error") }.getOrNull()
        throw RobotError(status, message ?: "Roboto klaida ($status)")
    }

    private fun get(path: String, read: Int = 6000) = open(path, read = read).result { inputStream.use { it.readBytes() } }

    fun post(path: String, body: JSONObject = JSONObject(), connect: Int = 2000, read: Int = 6000): ByteArray =
        open(path, "POST", connect, read).run {
            doOutput = true
            val bytes = body.toString().toByteArray()
            setFixedLengthStreamingMode(bytes.size)
            outputStream.use { it.write(bytes) }
            result { inputStream.use { it.readBytes() } }
        }

    fun state() = parseState(get("/api/state", 3000).decodeToString())
    fun liveMap() = get("/api/map.png")
    fun maps() = parseMaps(get("/api/maps", 20000).decodeToString())
    fun mapPicture(name: String) = get("/api/maps/$name.png")
    fun photo() = post("/api/photo", read = 30000)

    /** The next camera picture after number [after], with its number. */
    fun camera(after: Long): Pair<Long, ByteArray> = open("/api/camera.jpg?after=$after", read = 8000).result {
        (getHeaderField("X-Frame")?.toLongOrNull() ?: 0) to inputStream.use { it.readBytes() }
    }

    fun download(name: String, out: OutputStream) =
        open("/api/maps/$name.zip", read = 60000).result { inputStream.use { it.copyTo(out) }; Unit }

    fun upload(name: String, file: File) = open("/api/maps/$name.zip", "PUT", read = 60000).run {
        doOutput = true
        setFixedLengthStreamingMode(file.length())
        try {
            outputStream.use { out -> file.inputStream().use { it.copyTo(out) } }
        } catch (e: IOException) {
            result { }  // refused before everything was sent: show why
            throw e
        }
        result { }
    }

    companion object {
        /** Whether a PiCar-X answers there. The key is not sent. */
        fun isRobot(host: String): Boolean = try {
            val c = URL("http://$host:8090/api/hello").openConnection() as HttpURLConnection
            c.connectTimeout = 700
            c.readTimeout = 1500
            JSONObject(c.inputStream.use { it.readBytes().decodeToString() }).optString("robot") == "PiCar-X"
        } catch (_: Exception) {
            false
        }
    }
}
