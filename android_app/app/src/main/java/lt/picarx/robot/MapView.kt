package lt.picarx.robot

import android.graphics.Bitmap
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.calculateCentroid
import androidx.compose.foundation.gestures.calculatePan
import androidx.compose.foundation.gestures.calculateZoom
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberUpdatedState
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.FilterQuality
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.DrawScope
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.input.pointer.positionChanged
import androidx.compose.ui.layout.onSizeChanged
import androidx.compose.ui.unit.IntOffset
import androidx.compose.ui.unit.IntSize
import androidx.compose.ui.unit.dp
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin

/** What part of the world is shown: map point in the middle and pixels per metre. */
data class Camera2D(val x: Float, val y: Float, val scale: Float) {
    fun toScreen(p: Point, size: Size) = Offset(size.width / 2 + (p.x - x) * scale, size.height / 2 - (p.y - y) * scale)
    fun toWorld(o: Offset, size: Size) = Point(x + (o.x - size.width / 2) / scale, y - (o.y - size.height / 2) / scale)

    /** Zoom about [center] and move by [pan]; the point under the fingers stays there. */
    fun moved(center: Offset, pan: Offset, zoom: Float, size: Size): Camera2D {
        val fixed = toWorld(center - pan, size)
        val next = (scale * zoom).coerceIn(5f, 2000f)
        return Camera2D(fixed.x - (center.x - size.width / 2) / next, fixed.y + (center.y - size.height / 2) / next, next)
    }

    companion object {
        fun fit(m: MapInfo, size: Size): Camera2D {
            val w = m.width * m.resolution
            val h = m.height * m.resolution
            return Camera2D(m.originX + w / 2, m.originY + h / 2, min(size.width / max(w, 0.5f), size.height / max(h, 0.5f)) * 0.95f)
        }
    }
}

val MapUnknown = Color(0xFFCDCDCD)
private val RobotColor = Color(0xFFD62839)
private val GoalColor = Color(0xFF0B7A75)
private val PathColor = Color(0xFF1D6FD1)
private val ScanColor = Color(0xFFE07A00)

/**
 * Map with the robot on it. Drag and pinch move the view; a tap calls [onTap].
 * With [onPose] set, dragging instead points out where the robot stands and faces.
 */
@Composable
fun MapView(
    picture: Bitmap?, info: MapInfo?, modifier: Modifier = Modifier,
    robot: Pose? = null, goal: Point? = null, path: List<Point> = emptyList(), scan: List<Point> = emptyList(),
    marked: Pose? = null, fitRequest: Int = 0,
    onTap: ((Point) -> Unit)? = null, onPose: ((Pose) -> Unit)? = null,
) {
    var size by remember { mutableStateOf(Size.Zero) }
    var view by remember { mutableStateOf<Camera2D?>(null) }
    val tap by rememberUpdatedState(onTap)
    val pose by rememberUpdatedState(onPose)
    val image = remember(picture) { picture?.asImageBitmap() }

    LaunchedEffect(info == null) { if (info == null) view = null }
    LaunchedEffect(fitRequest, size, info != null) {
        if (info != null && size.width > 0) view = Camera2D.fit(info, size)
    }

    Canvas(
        modifier
            .fillMaxSize()
            .clipToBounds()
            .onSizeChanged { size = Size(it.width.toFloat(), it.height.toFloat()) }
            .pointerInput(Unit) {
                awaitEachGesture {
                    val down = awaitFirstDown()
                    val start = view?.toWorld(down.position, size) ?: return@awaitEachGesture
                    val marking = pose != null
                    if (marking) pose?.invoke(Pose(start.x, start.y, 0f))
                    var travelled = Offset.Zero
                    var moved = false
                    var fingers = 1
                    while (true) {
                        val event = awaitPointerEvent()
                        val pressed = event.changes.count { it.pressed }
                        if (pressed == 0) break
                        fingers = max(fingers, pressed)
                        val current = view ?: break
                        if (marking) {
                            val end = current.toWorld(event.changes.first().position, size)
                            if ((event.changes.first().position - down.position).getDistance() > viewConfiguration.touchSlop) {
                                pose?.invoke(Pose(start.x, start.y, atan2(end.y - start.y, end.x - start.x)))
                            }
                        } else {
                            val pan = event.calculatePan()
                            travelled += pan
                            if (fingers > 1 || travelled.getDistance() > viewConfiguration.touchSlop) moved = true
                            if (moved) view = current.moved(event.calculateCentroid(), pan, event.calculateZoom(), size)
                        }
                        event.changes.forEach { if (it.positionChanged()) it.consume() }
                    }
                    if (!marking && !moved) tap?.invoke(start)
                }
            },
    ) {
        drawRect(MapUnknown)
        val v = view ?: return@Canvas
        if (image != null && info != null) {
            val corner = v.toScreen(Point(info.originX, info.originY + info.height * info.resolution), this.size)
            drawImage(
                image, dstOffset = IntOffset(corner.x.roundToInt(), corner.y.roundToInt()),
                dstSize = IntSize((info.width * info.resolution * v.scale).roundToInt(), (info.height * info.resolution * v.scale).roundToInt()),
                filterQuality = FilterQuality.None,
            )
        }
        for (p in scan) drawCircle(ScanColor, 1.6.dp.toPx(), v.toScreen(p, this.size))
        if (path.isNotEmpty()) {
            val line = Path()
            val points = listOfNotNull(robot?.let { Point(it.x, it.y) }) + path
            points.forEachIndexed { i, p ->
                val o = v.toScreen(p, this.size)
                if (i == 0) line.moveTo(o.x, o.y) else line.lineTo(o.x, o.y)
            }
            drawPath(line, PathColor, style = Stroke(3.dp.toPx()))
        }
        if (goal != null) {
            val o = v.toScreen(goal, this.size)
            drawCircle(Color.White, 11.dp.toPx(), o)
            drawCircle(GoalColor, 9.dp.toPx(), o, style = Stroke(3.dp.toPx()))
            drawCircle(GoalColor, 3.5.dp.toPx(), o)
        }
        if (robot != null) drawRobot(robot, v, RobotColor)
        if (marked != null) drawRobot(marked, v, GoalColor)
    }
}

/** An arrow head; at least 12 dp so that it can be seen on a large map. */
private fun DrawScope.drawRobot(pose: Pose, view: Camera2D, color: Color) {
    val o = view.toScreen(Point(pose.x, pose.y), size)
    val r = max(12.dp.toPx(), 0.13f * view.scale)
    fun at(angle: Float, k: Float) = Offset(o.x + r * k * cos(pose.yaw + angle), o.y - r * k * sin(pose.yaw + angle))
    val points = listOf(at(0f, 1.3f), at(2.5f, 1f), at(Math.PI.toFloat(), 0.45f), at(-2.5f, 1f))
    val shape = Path().apply {
        points.forEachIndexed { i, p -> if (i == 0) moveTo(p.x, p.y) else lineTo(p.x, p.y) }
        close()
    }
    drawPath(shape, color)
    drawPath(shape, Color.White, style = Stroke(1.5.dp.toPx()))
}
