package com.example.hexapodcontroller

import android.annotation.SuppressLint
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.graphics.Bitmap
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.hardware.usb.UsbManager
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Bundle
import android.os.PowerManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.ui.draw.clip
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.hexapodcontroller.ui.theme.HexapodControllerTheme
import com.google.zxing.BarcodeFormat
import com.google.zxing.EncodeHintType
import com.google.zxing.qrcode.QRCodeWriter
import java.net.Inet4Address
import java.net.NetworkInterface

class MainActivity : ComponentActivity() {

    private companion object {
        const val ACTION_USB_PERMISSION = "com.example.hexapodcontroller.USB_PERMISSION"
        const val POLOLU_VID = 0x1FFB
    }

    private var statusText      by mutableStateOf("Searching for Maestro...")
    private var serverAddress   by mutableStateOf("")
    private var footContactText by mutableStateOf("000000")
    private var piConnected     by mutableStateOf(false)

    private var driver:        MaestroDriver?         = null
    private var engine:        HexapodEngine?         = null
    private var server:        WebServer?             = null
    private var usbReceiver:   BroadcastReceiver?     = null
    private var wakeLock:      PowerManager.WakeLock?      = null
    private var multicastLock: WifiManager.MulticastLock? = null
    private var sensorMgr:     SensorManager?             = null
    @Volatile private var pollerRunning = false

    private val sensorListener = object : SensorEventListener {
        private val rotMatrix   = FloatArray(9)
        private val orientation = FloatArray(3)
        override fun onSensorChanged(event: SensorEvent) {
            SensorManager.getRotationMatrixFromVector(rotMatrix, event.values)
            SensorManager.getOrientation(rotMatrix, orientation)
            // orientation: [0]=yaw, [1]=pitch, [2]=roll
            server?.updateOrientation(orientation[2], orientation[1], orientation[0])
        }
        override fun onAccuracyChanged(sensor: Sensor, accuracy: Int) {}
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContent {
            HexapodControllerTheme {
                HexapodScreen(
                    status        = statusText,
                    serverAddress = serverAddress,
                    footContact   = footContactText,
                    piConnected   = piConnected,
                    onRetry       = ::tryConnect,
                    onDisable     = { engine?.disableAll() }
                )
            }
        }
        tryConnect()
    }

    private fun tryConnect() {
        statusText = "Searching for Maestro..."
        val usbManager = getSystemService(USB_SERVICE) as UsbManager
        val device = usbManager.deviceList.values.firstOrNull { it.vendorId == POLOLU_VID }
        if (device == null) {
            statusText = "Maestro not found — connect USB-C and tap Retry."
            return
        }
        if (usbManager.hasPermission(device)) {
            connectToDevice(usbManager)
        } else {
            statusText = "Requesting USB permission..."
            val permIntent = PendingIntent.getBroadcast(
                this, 0, Intent(ACTION_USB_PERMISSION), PendingIntent.FLAG_IMMUTABLE
            )
            val receiver = object : BroadcastReceiver() {
                override fun onReceive(ctx: Context, intent: Intent) {
                    if (intent.action != ACTION_USB_PERMISSION) return
                    unregisterReceiver(this)
                    usbReceiver = null
                    if (intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                        connectToDevice(usbManager)
                    } else {
                        statusText = "USB permission denied."
                    }
                }
            }
            usbReceiver = receiver
            val filter = IntentFilter(ACTION_USB_PERMISSION)
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                registerReceiver(receiver, filter, RECEIVER_NOT_EXPORTED)
            } else {
                @Suppress("UnspecifiedRegisterReceiverFlag")
                registerReceiver(receiver, filter)
            }
            usbManager.requestPermission(device, permIntent)
        }
    }

    @SuppressLint("WakelockTimeout")
    private fun connectToDevice(usbManager: UsbManager) {
        val device = usbManager.deviceList.values.firstOrNull { it.vendorId == POLOLU_VID }
        if (device == null) { statusText = "Maestro disappeared. Retry."; return }

        val d = MaestroDriver()
        if (!d.open(usbManager, device)) {
            statusText = "Failed to open USB serial port."
            return
        }
        driver = d

        val eng = HexapodEngine(d)
        engine = eng
        loadTrims(eng)
        Thread({
            for (i in 0..5) eng.moveLeg(i, 0.0, 0.0, 0.0)
            eng.sendLegs()
        }, "hexapod-init").also { it.isDaemon = true }.start()

        val srv = WebServer(eng, onTrimsChanged = { saveTrims(eng) })
        server = srv
        srv.start()

        // Allow multicast packets so Android's DNS stack can resolve raspberrypi.local via mDNS
        @Suppress("WifiManagerLeak")
        val wm = applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
        multicastLock?.release()
        multicastLock = wm.createMulticastLock("hexapod-pi").also { it.setReferenceCounted(false); it.acquire() }

        startSensorPoller(eng)

        val sm = getSystemService(SENSOR_SERVICE) as SensorManager
        sensorMgr = sm
        sm.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)?.also { sensor ->
            sm.registerListener(sensorListener, sensor, SensorManager.SENSOR_DELAY_FASTEST)
        }

        val ip = getLocalIpAddress() ?: "check WiFi settings"
        statusText    = "Maestro connected  ✓"
        serverAddress = "http://$ip:8080"

        val pm = getSystemService(POWER_SERVICE) as PowerManager
        wakeLock?.let { if (it.isHeld) it.release() }
        wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "HexapodController::ServerLock")
        wakeLock!!.acquire()
    }

    private fun loadTrims(eng: HexapodEngine) {
        val p = getSharedPreferences("hexapod_trims", Context.MODE_PRIVATE)
        for (i in 0..5) {
            eng.coxaTrims[i]   = p.getFloat("coxa_$i",        eng.coxaTrims[i].toFloat()).toDouble()
            eng.femurTrims[i]  = p.getFloat("femur_$i",       eng.femurTrims[i].toFloat()).toDouble()
            eng.tibiaTrims[i]  = p.getFloat("tibia_$i",       eng.tibiaTrims[i].toFloat()).toDouble()
            eng.coxaScales[i]  = p.getFloat("coxa_sc_$i",     eng.coxaScales[i].toFloat()).toDouble()
            eng.femurScales[i] = p.getFloat("femur_sc_$i",    eng.femurScales[i].toFloat()).toDouble()
            eng.tibiaScales[i] = p.getFloat("tibia_sc_$i",    eng.tibiaScales[i].toFloat()).toDouble()
        }
        eng.walkTurnBias = p.getFloat("walkturn", eng.walkTurnBias.toFloat()).toDouble()
    }

    private fun saveTrims(eng: HexapodEngine) {
        val e = getSharedPreferences("hexapod_trims", Context.MODE_PRIVATE).edit()
        for (i in 0..5) {
            e.putFloat("coxa_$i",     eng.coxaTrims[i].toFloat())
            e.putFloat("femur_$i",    eng.femurTrims[i].toFloat())
            e.putFloat("tibia_$i",    eng.tibiaTrims[i].toFloat())
            e.putFloat("coxa_sc_$i",  eng.coxaScales[i].toFloat())
            e.putFloat("femur_sc_$i", eng.femurScales[i].toFloat())
            e.putFloat("tibia_sc_$i", eng.tibiaScales[i].toFloat())
        }
        e.putFloat("walkturn", eng.walkTurnBias.toFloat())
        e.apply()
    }

    private fun startSensorPoller(eng: HexapodEngine) {
        pollerRunning = true
        Thread({
            var failCount = 0
            var lastPushed = ""
            while (pollerRunning) {
                try {
                    val conn = java.net.URL("http://raspberrypi.local:8081/sensors")
                        .openConnection() as java.net.HttpURLConnection
                    conn.connectTimeout = 500
                    conn.readTimeout = 500
                    val body = conn.inputStream.bufferedReader().readText().trim()
                    conn.disconnect()
                    if (body.length == 6 && body.all { it == '0' || it == '1' }) {
                        eng.updateFootContact(body)
                        footContactText = body
                        val wasConnected = piConnected
                        if (!wasConnected) { piConnected = true; server?.piConnected = true }
                        if (body != lastPushed || !wasConnected) {
                            lastPushed = body
                            server?.pushSensor(body, true)
                        }
                        failCount = 0
                    }
                } catch (_: Exception) {
                    if (++failCount >= 5 && piConnected) {
                        piConnected = false; server?.piConnected = false
                        server?.pushSensor(lastPushed, false)
                    }
                }
                Thread.sleep(20)
            }
        }, "sensor-poller").also { it.isDaemon = true }.start()
    }

    private fun getLocalIpAddress(): String? {
        // Use the active network only if it is Wi-Fi — avoids returning a cellular private IP
        try {
            val cm = getSystemService(CONNECTIVITY_SERVICE) as ConnectivityManager
            val network = cm.activeNetwork
            val caps    = network?.let { cm.getNetworkCapabilities(it) }
            if (caps != null && caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                cm.getLinkProperties(network)
                    ?.linkAddresses
                    ?.map { it.address }
                    ?.filterIsInstance<Inet4Address>()
                    ?.firstOrNull { !it.isLoopbackAddress }
                    ?.hostAddress
                    ?.let { return it }
            }
        } catch (_: Exception) {}

        // Fallback: scan interfaces and prefer wlan*
        return try {
            NetworkInterface.getNetworkInterfaces()
                ?.toList()
                ?.filter { it.isUp && !it.isLoopback }
                ?.flatMap { iface -> iface.inetAddresses.toList().map { iface to it } }
                ?.filter { (_, addr) -> !addr.isLoopbackAddress && addr is Inet4Address }
                ?.sortedByDescending { (iface, _) -> iface.name.startsWith("wlan") }
                ?.firstOrNull()
                ?.second
                ?.hostAddress
        } catch (_: Exception) { null }
    }

    override fun onDestroy() {
        super.onDestroy()
        pollerRunning = false
        multicastLock?.let { if (it.isHeld) it.release() }
        usbReceiver?.let { try { unregisterReceiver(it) } catch (_: Exception) {} }
        server?.stop()
        engine?.stopGait()
        engine?.disableAll()
        driver?.close()
        sensorMgr?.unregisterListener(sensorListener)
        wakeLock?.let { if (it.isHeld) it.release() }
    }
}

@Composable
private fun HexapodScreen(
    status: String,
    serverAddress: String,
    footContact: String = "000000",
    piConnected: Boolean = false,
    onRetry: () -> Unit,
    onDisable: () -> Unit,
) {
    val legNames = listOf("FL", "ML", "BL", "FR", "MR", "BR")
    Box(
        modifier = Modifier
            .fillMaxSize()
            .background(Color(0xFF1a1a2e)),
        contentAlignment = Alignment.Center,
    ) {
        Column(
            modifier = Modifier
                .padding(horizontal = 32.dp, vertical = 24.dp)
                .widthIn(max = 480.dp),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(14.dp),
        ) {
            Text(
                text       = "Hexapod Controller",
                color      = Color.Cyan,
                fontSize   = 26.sp,
                fontWeight = FontWeight.Bold,
            )

            if (serverAddress.isNotEmpty()) {
                Spacer(Modifier.height(4.dp))
                Text("Scan to open on iPhone:", color = Color(0xFF888888), fontSize = 13.sp)
                val qrBitmap = remember(serverAddress) { generateQrBitmap(serverAddress) }
                Image(
                    bitmap             = qrBitmap.asImageBitmap(),
                    contentDescription = "QR code for $serverAddress",
                    modifier           = Modifier.size(200.dp),
                )
                Text(
                    text       = serverAddress,
                    color      = Color.Cyan,
                    fontSize   = 15.sp,
                    fontWeight = FontWeight.Bold,
                )
            }

            Spacer(Modifier.height(4.dp))

            Text(
                text      = status,
                color     = Color(0xFF2ecc71),
                fontSize  = 14.sp,
                textAlign = TextAlign.Center,
            )

            Row(
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalAlignment     = Alignment.CenterVertically,
            ) {
                Box(
                    modifier = Modifier
                        .size(10.dp)
                        .clip(CircleShape)
                        .background(if (piConnected) Color(0xFF2ecc71) else Color(0xFF444455))
                )
                Text(
                    if (piConnected) "Pi: Connected" else "Pi: Offline",
                    color    = if (piConnected) Color(0xFF2ecc71) else Color(0xFF555566),
                    fontSize = 12.sp,
                )
            }

            Row(
                horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalAlignment     = Alignment.CenterVertically,
            ) {
                footContact.forEachIndexed { i, ch ->
                    Column(
                        horizontalAlignment = Alignment.CenterHorizontally,
                        verticalArrangement = Arrangement.spacedBy(2.dp),
                    ) {
                        Box(
                            modifier = Modifier
                                .size(18.dp)
                                .clip(CircleShape)
                                .background(if (ch == '1') Color(0xFF2ecc71) else Color(0xFF1a2535))
                        )
                        Text(
                            legNames.getOrElse(i) { "" },
                            color    = Color(0xFF445566),
                            fontSize = 8.sp,
                        )
                    }
                }
            }

            Button(
                onClick  = onRetry,
                colors   = ButtonDefaults.buttonColors(containerColor = Color(0xFF1a4a7a)),
                modifier = Modifier.fillMaxWidth(),
            ) {
                Text("Retry USB Connection", fontSize = 15.sp)
            }

            Button(
                onClick  = onDisable,
                colors   = ButtonDefaults.buttonColors(containerColor = Color(0xFFe74c3c)),
                modifier = Modifier.fillMaxWidth(),
            ) {
                Text("Disable All Servos", fontSize = 15.sp)
            }
        }
    }
}

private fun generateQrBitmap(content: String, size: Int = 512): Bitmap {
    val hints = mapOf<EncodeHintType, Any>(EncodeHintType.MARGIN to 1)
    val matrix = QRCodeWriter().encode(content, BarcodeFormat.QR_CODE, size, size, hints)
    val bmp = Bitmap.createBitmap(size, size, Bitmap.Config.ARGB_8888)
    for (x in 0 until size) {
        for (y in 0 until size) {
            bmp.setPixel(x, y, if (matrix.get(x, y)) android.graphics.Color.BLACK else android.graphics.Color.WHITE)
        }
    }
    return bmp
}
