package lt.picarx.robot

import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Test

class LogicTest {
    private val size = Size(1000f, 600f)

    @Test fun addresses() {
        assertEquals("http://192.168.88.155:8090", baseUrl(" 192.168.88.155 "))
        assertEquals("http://robot.local:9000", baseUrl("http://robot.local:9000/"))
        assertNull(baseUrl("bad host"))
        assertNull(baseUrl(""))
    }

    @Test fun screenAndWorldAreInverse() {
        val v = Camera2D(1f, -2f, 80f)
        val p = v.toWorld(Offset(130f, 470f), size)
        val o = v.toScreen(p, size)
        assertEquals(130f, o.x, 0.01f)
        assertEquals(470f, o.y, 0.01f)
        assertEquals(-2f + 1f, v.toWorld(Offset(500f, 220f), size).y, 0.001f)  // up is +y
    }

    @Test fun zoomKeepsThePointUnderTheFingers() {
        val v = Camera2D(1f, -2f, 80f)
        val center = Offset(300f, 100f)
        val before = v.toWorld(center - Offset(20f, 5f), size)
        val after = v.moved(center, Offset(20f, 5f), 1.7f, size).toWorld(center, size)
        assertEquals(before.x, after.x, 0.001f)
        assertEquals(before.y, after.y, 0.001f)
    }

    @Test fun batteryIsCheckedOnlyWhileStanding() {
        val standing = RobotState(on = true)
        assertNull(batteryCheckProblem(true, standing))
        for (s in listOf(standing.copy(mode = "manual"), standing.copy(mode = "goal"), standing.copy(busy = "x"), RobotState()))
            assertNotNull(batteryCheckProblem(true, s))
        assertNotNull(batteryCheckProblem(false, standing))
    }

    @Test fun names() {
        assertEquals("Mano_zemelapis_2_", cleanName("Mano žemėlapis (2)"))
        assertEquals("kliūtis 0,21 m už nugaros", blockedReason("blocked: obstacle 0.21 m behind"))
    }
}
