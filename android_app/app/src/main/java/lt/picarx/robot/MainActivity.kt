package lt.picarx.robot

import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.viewModels
import androidx.compose.foundation.isSystemInDarkTheme
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.lightColorScheme
import androidx.compose.ui.graphics.Color
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.lifecycleScope
import androidx.lifecycle.repeatOnLifecycle
import kotlinx.coroutines.launch

private val Light = lightColorScheme(
    primary = Color(0xFF0B6B66), onPrimary = Color.White,
    primaryContainer = Color(0xFFCBE9E5), onPrimaryContainer = Color(0xFF05302D),
    secondaryContainer = Color(0xFFD9E7E5), onSecondaryContainer = Color(0xFF17312F),
    tertiaryContainer = Color(0xFFFFE2A8), onTertiaryContainer = Color(0xFF402B00),
    background = Color(0xFFF4F7F6), surface = Color(0xFFF4F7F6), surfaceContainer = Color(0xFFE9EFEE),
    surfaceContainerHigh = Color(0xFFE1E9E7), surfaceContainerHighest = Color(0xFFD9E2E0), surfaceContainerLow = Color(0xFFEFF4F3),
)
private val Dark = darkColorScheme(
    primary = Color(0xFF7FD3CB), onPrimary = Color(0xFF00332F),
    primaryContainer = Color(0xFF134E4A), onPrimaryContainer = Color(0xFFCBE9E5),
    secondaryContainer = Color(0xFF27403E), onSecondaryContainer = Color(0xFFD3E5E3),
    tertiaryContainer = Color(0xFF574000), onTertiaryContainer = Color(0xFFFFE2A8),
    background = Color(0xFF0E1514), surface = Color(0xFF0E1514), surfaceContainer = Color(0xFF182120),
    surfaceContainerHigh = Color(0xFF212B2A), surfaceContainerHighest = Color(0xFF2B3635), surfaceContainerLow = Color(0xFF141C1B),
)

class MainActivity : ComponentActivity() {
    private val robot by viewModels<RobotViewModel>()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        lifecycleScope.launch { repeatOnLifecycle(Lifecycle.State.STARTED) { robot.poll() } }
        setContent {
            MaterialTheme(if (isSystemInDarkTheme()) Dark else Light) { RobotApp(robot) }
        }
    }

    override fun onPause() {
        robot.release()  // never keep driving from the background
        super.onPause()
    }
}
