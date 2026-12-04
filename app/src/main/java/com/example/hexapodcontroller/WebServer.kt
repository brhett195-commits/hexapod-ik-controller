package com.example.hexapodcontroller

import org.bouncycastle.asn1.x500.X500Name
import org.bouncycastle.cert.jcajce.JcaX509CertificateConverter
import org.bouncycastle.cert.jcajce.JcaX509v3CertificateBuilder
import org.bouncycastle.jce.provider.BouncyCastleProvider
import org.bouncycastle.operator.jcajce.JcaContentSignerBuilder
import java.io.BufferedReader
import java.io.InputStreamReader
import java.io.OutputStream
import java.math.BigInteger
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.ServerSocket
import java.net.Socket
import java.security.KeyPairGenerator
import java.security.KeyStore
import java.util.Date
import javax.net.ssl.KeyManagerFactory
import javax.net.ssl.SSLContext
import javax.net.ssl.SSLServerSocket

class WebServer(
    private val engine: HexapodEngine,
    private val port: Int = 8080,
    private val httpsPort: Int = 8443,
    private val onTrimsChanged: (() -> Unit)? = null,
) {
    private var serverSocket: ServerSocket?    = null
    private var sslServerSocket: ServerSocket? = null
    @Volatile private var running = false
    @Volatile private var certDerBytes: ByteArray? = null
    @Volatile var orientRoll   = 0f
    @Volatile var orientPitch  = 0f
    @Volatile var orientYaw    = 0f
    @Volatile var piConnected  = false

    private inner class SseClient(private val socket: Socket, private val out: OutputStream) {
        private val queue = java.util.concurrent.LinkedBlockingQueue<ByteArray>(8)
        @Volatile var alive = true; private set
        init {
            Thread({
                while (alive) {
                    val bytes = queue.poll(20, java.util.concurrent.TimeUnit.SECONDS)
                    try { out.write(bytes ?: ": ping\n\n".toByteArray()); out.flush() }
                    catch (_: Exception) { alive = false; try { socket.close() } catch (_: Exception) {} }
                }
            }, "sse-w").also { it.isDaemon = true }.start()
        }
        fun offer(bytes: ByteArray) { if (alive) queue.offer(bytes) }
    }

    private val sseClients = java.util.Collections.synchronizedList(mutableListOf<SseClient>())

    fun pushSensor(state: String, pi: Boolean) {
        val bytes = "data:{\"s\":\"$state\",\"pi\":$pi}\n\n".toByteArray()
        val iter = sseClients.iterator()
        while (iter.hasNext()) {
            val c = iter.next()
            if (c.alive) c.offer(bytes) else iter.remove()
        }
    }

    fun updateOrientation(roll: Float, pitch: Float, yaw: Float) {
        orientRoll = roll; orientPitch = pitch; orientYaw = yaw
        engine.stabRoll  = roll
        engine.stabPitch = pitch
    }

    fun start() {
        running = true
        Thread({
            serverSocket = ServerSocket(port, 50, InetAddress.getByName("0.0.0.0"))

            try {
                val (ctx, certBytes) = buildSslContext()
                certDerBytes = certBytes
                val ssl = ctx.serverSocketFactory.createServerSocket() as SSLServerSocket
                ssl.bind(InetSocketAddress(InetAddress.getByName("0.0.0.0"), httpsPort))
                sslServerSocket = ssl
                Thread({
                    while (running) {
                        try {
                            val client = ssl.accept()
                            Thread({ handleClient(client) }, "https-worker").also { it.isDaemon = true }.start()
                        } catch (_: Exception) {}
                    }
                }, "https-server").also { it.isDaemon = true }.start()
            } catch (_: Exception) { /* HTTPS unavailable — HTTP still works */ }

            while (running) {
                try {
                    val client = serverSocket!!.accept()
                    Thread({ handleClient(client) }, "http-worker").also { it.isDaemon = true }.start()
                } catch (_: Exception) {}
            }
        }, "http-server").also { it.isDaemon = true }.start()
    }

    fun stop() {
        running = false
        try { serverSocket?.close() } catch (_: Exception) {}
        try { sslServerSocket?.close() } catch (_: Exception) {}
    }

    private fun handleClient(socket: Socket) {
        socket.soTimeout = 3000
        try {
            socket.use {
                val reader = BufferedReader(InputStreamReader(it.getInputStream()))
                val requestLine = reader.readLine() ?: return
                // Consume headers so connection drains cleanly
                var line = reader.readLine()
                while (line != null && line.isNotEmpty()) line = reader.readLine()

                val parts = requestLine.split(" ")
                if (parts.size < 2) return
                val fullPath = parts[1]
                val path     = fullPath.substringBefore("?")
                val queryStr = if ("?" in fullPath) fullPath.substringAfter("?") else ""
                val params   = parseQuery(queryStr)

                val out = it.getOutputStream()
                when (path) {
                    "/stabilize" -> {
                        engine.setStabilization(params["on"] == "1")
                        writeOk(out)
                    }
                    "/leg-angles" -> {
                        val a = engine.getLegAngles()
                        val json = "[" + a.joinToString(",") { (c, f, t) ->
                            """{"c":${"%.2f".format(c)},"f":${"%.2f".format(f)},"t":${"%.2f".format(t)}}"""
                        } + "]"
                        val bytes = json.toByteArray()
                        val hdr = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(hdr.toByteArray()); out.write(bytes); out.flush()
                    }
                    "/orientation" -> {
                        val json  = """{"roll":$orientRoll,"pitch":$orientPitch,"yaw":$orientYaw}"""
                        val bytes = json.toByteArray()
                        val hdr   = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(hdr.toByteArray()); out.write(bytes); out.flush()
                    }
                    "/cert" -> {
                        val bytes = certDerBytes
                        if (bytes == null) { writeOk(out); return }
                        val header = "HTTP/1.1 200 OK\r\nContent-Type: application/x-x509-ca-cert\r\n" +
                            "Content-Disposition: attachment; filename=\"hexapod.crt\"\r\n" +
                            "Content-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(header.toByteArray())
                        out.write(bytes)
                        out.flush()
                    }
                    "/leg" -> {
                        val leg = params["leg"]?.toIntOrNull() ?: 0
                        val x   = params["x"]?.toDoubleOrNull() ?: 0.0
                        val y   = params["y"]?.toDoubleOrNull() ?: 0.0
                        val z   = params["z"]?.toDoubleOrNull() ?: 0.0
                        if (!engine.gaitRunning && leg in 0..5) {
                            engine.moveLeg(leg, x, y, z)
                            engine.sendLegOnly(leg)
                        }
                        writeOk(out)
                    }
                    "/gait" -> {
                        val body   = params["body"]?.toDoubleOrNull()   ?: 0.0
                        val stance = params["stance"]?.toDoubleOrNull() ?: 0.0
                        val step   = params["step"]?.toDoubleOrNull()   ?: 60.0
                        val height = params["height"]?.toDoubleOrNull() ?: 40.0
                        val speed  = params["speed"]?.toDoubleOrNull()  ?: 1.0
                        val bob    = params["bob"]?.toDoubleOrNull()    ?: 0.0
                        val arc    = params["arc"]?.toDoubleOrNull()    ?: 1.5
                        engine.gaitBodyH  = -body
                        engine.gaitStance = stance
                        engine.gaitStepLen = step
                        engine.gaitStepH  = height
                        engine.gaitSpeed  = speed
                        engine.gaitBob    = bob
                        engine.gaitLift   = arc.coerceIn(0.3, 3.0)
                        if (!engine.gaitRunning) engine.homePosition()
                        writeOk(out)
                    }
                    "/walk" -> {
                        if (params["on"] == "1") engine.startGait() else engine.stopGait()
                        writeOk(out)
                    }
                    "/body-pose" -> {
                        engine.bodyShiftX = params["x"]?.toDoubleOrNull()?.coerceIn(-60.0, 60.0) ?: 0.0
                        engine.bodyShiftZ = params["z"]?.toDoubleOrNull()?.coerceIn(-60.0, 60.0) ?: 0.0
                        engine.bodyPitch  = params["pitch"]?.toDoubleOrNull()?.coerceIn(-0.4, 0.4) ?: 0.0
                        engine.bodyRoll   = params["roll"]?.toDoubleOrNull()?.coerceIn(-0.4, 0.4) ?: 0.0
                        for (i in 0..5) engine.moveLeg(i, 0.0, engine.gaitBodyH, engine.gaitStance)
                        engine.sendLegs()
                        writeOk(out)
                    }
                    "/gait-type" -> {
                        engine.gaitType = (params["t"]?.toIntOrNull() ?: 0).coerceIn(0, 4)
                        writeOk(out)
                    }
                    "/dir" -> {
                        val dx   = params["dx"]?.toDoubleOrNull()   ?: 0.0
                        val dz   = params["dz"]?.toDoubleOrNull()   ?: 0.0
                        val turn = params["turn"]?.toDoubleOrNull() ?: 0.0
                        val on   = when (params["on"]) { "1" -> true; "0" -> false; else -> null }
                        engine.setDirection(dx, dz, turn, on)
                        writeOk(out)
                    }
                    "/trims" -> {
                        val sb = StringBuilder("[")
                        for (i in 0..5) {
                            if (i > 0) sb.append(",")
                            sb.append("""{"c":${"%.1f".format(engine.coxaTrims[i])},"f":${"%.1f".format(engine.femurTrims[i])},"t":${"%.1f".format(engine.tibiaTrims[i])},"cs":${"%.2f".format(engine.coxaScales[i])},"fs":${"%.2f".format(engine.femurScales[i])},"ts":${"%.2f".format(engine.tibiaScales[i])}}""")
                        }
                        sb.append("]")
                        val bytes = sb.toString().toByteArray()
                        val hdr = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(hdr.toByteArray()); out.write(bytes); out.flush()
                    }
                    "/scale" -> {
                        val leg = params["leg"]?.toIntOrNull() ?: 0
                        val j   = params["j"] ?: ""
                        val v   = params["v"]?.toDoubleOrNull()
                        if (leg in 0..5 && v != null) {
                            val s = v.coerceIn(0.5, 2.0)
                            when (j) {
                                "c" -> engine.coxaScales[leg]  = s
                                "f" -> engine.femurScales[leg] = s
                                "t" -> engine.tibiaScales[leg] = s
                            }
                            onTrimsChanged?.invoke()
                        }
                        writeOk(out)
                    }
                    "/trim" -> {
                        val leg   = params["leg"]?.toIntOrNull()      ?: 0
                        val coxa  = params["coxa"]?.toDoubleOrNull()
                        val femur = params["femur"]?.toDoubleOrNull()
                        val tibia = params["tibia"]?.toDoubleOrNull()
                        if (leg in 0..5) {
                            coxa?.let  { engine.coxaTrims[leg]  = it }
                            femur?.let { engine.femurTrims[leg] = it }
                            tibia?.let { engine.tibiaTrims[leg] = it }
                            if (engine.calModeActive) {
                                engine.applyCalPoseLeg(leg)
                            } else if (!engine.gaitRunning) {
                                engine.moveLeg(leg, 0.0, engine.gaitBodyH, engine.gaitStance)
                                engine.sendLegOnly(leg)
                            }
                            onTrimsChanged?.invoke()
                        }
                        writeOk(out)
                    }
                    "/walktrim" -> {
                        val v = params["v"]?.toDoubleOrNull() ?: 0.0
                        engine.walkTurnBias = v.coerceIn(-0.5, 0.5)
                        onTrimsChanged?.invoke()
                        writeOk(out)
                    }
                    "/cal-pose" -> {
                        engine.moveToCal()
                        writeOk(out)
                    }
                    "/cal-mode" -> {
                        engine.calModeActive = params["on"] != "0"
                        writeOk(out)
                    }
                    "/cmd" -> {
                        if (params["c"] == "DA") {
                            engine.stopGait()
                            Thread.sleep(100)
                            engine.disableAll()
                        }
                        writeOk(out)
                    }
                    "/pi-debug" -> {
                        val sb = StringBuilder()
                        try {
                            val addr = java.net.InetAddress.getByName("raspberrypi.local")
                            sb.appendLine("Resolved: ${addr.hostAddress}")
                            for (port in listOf(8081, 8082)) {
                                try {
                                    java.net.Socket().use { s ->
                                        s.connect(java.net.InetSocketAddress(addr, port), 2000)
                                    }
                                    sb.appendLine("Port $port: OPEN")
                                } catch (e: Exception) {
                                    sb.appendLine("Port $port: CLOSED (${e.message})")
                                }
                            }
                        } catch (e: Exception) {
                            sb.appendLine("DNS FAILED: ${e.message}")
                        }
                        val bytes = sb.toString().toByteArray()
                        val hdr = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(hdr.toByteArray()); out.write(bytes); out.flush()
                    }
                    "/sensors" -> {
                        val json  = """{"s":"${engine.footContact}","pi":$piConnected}"""
                        val bytes = json.toByteArray()
                        val hdr = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nAccess-Control-Allow-Origin: *\r\nContent-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(hdr.toByteArray()); out.write(bytes); out.flush()
                    }
                    "/sensor-events" -> {
                        it.soTimeout = 0
                        out.write("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-cache\r\nAccess-Control-Allow-Origin: *\r\nConnection: keep-alive\r\n\r\n".toByteArray())
                        val init = "data:{\"s\":\"${engine.footContact}\",\"pi\":$piConnected}\n\n".toByteArray()
                        out.write(init); out.flush()
                        val client = SseClient(it, out)
                        sseClients.add(client)
                        while (client.alive) Thread.sleep(200)
                        sseClients.remove(client)
                    }
                    "/camera" -> {
                        it.soTimeout = 0
                        try {
                            val piAddr = java.net.InetAddress.getByName("raspberrypi.local")
                            val piSock = java.net.Socket()
                            piSock.connect(java.net.InetSocketAddress(piAddr, 8082), 3000)
                            piSock.soTimeout = 0
                            piSock.use { ps ->
                                val piOut = ps.getOutputStream()
                                val piIn  = ps.getInputStream()
                                piOut.write("GET /stream HTTP/1.0\r\nHost: raspberrypi.local:8082\r\nConnection: close\r\n\r\n".toByteArray())
                                piOut.flush()
                                // Read Pi's response headers byte-by-byte until blank line
                                var ct = "multipart/x-mixed-replace; boundary=frame"
                                val hdrBuf = StringBuilder()
                                var b: Int
                                while (piIn.read().also { rd -> b = rd } != -1) {
                                    hdrBuf.append(b.toChar())
                                    if (hdrBuf.endsWith("\r\n\r\n")) break
                                }
                                hdrBuf.toString().lines()
                                    .firstOrNull { line -> line.contains("Content-Type:", ignoreCase = true) }
                                    ?.substringAfter(":")?.trim()?.let { found -> ct = found }
                                out.write("HTTP/1.1 200 OK\r\nContent-Type: $ct\r\nAccess-Control-Allow-Origin: *\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n".toByteArray())
                                val buf = ByteArray(4096)
                                var n: Int
                                while (piIn.read(buf).also { rd -> n = rd } != -1) {
                                    out.write(buf, 0, n); out.flush()
                                }
                            }
                        } catch (_: Exception) {}
                    }
                    else -> {
                        val bytes  = HTML.toByteArray(Charsets.UTF_8)
                        val header = "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: ${bytes.size}\r\nConnection: close\r\n\r\n"
                        out.write(header.toByteArray()); out.write(bytes); out.flush()
                    }
                }
            }
        } catch (_: Exception) {}
    }

    private fun writeOk(out: OutputStream) {
        val body   = "OK"
        val header = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 2\r\nConnection: close\r\n\r\n"
        out.write(header.toByteArray())
        out.write(body.toByteArray())
        out.flush()
    }

    private fun parseQuery(query: String): Map<String, String> {
        if (query.isEmpty()) return emptyMap()
        return query.split("&").associate {
            val kv = it.split("=", limit = 2)
            (kv.getOrElse(0) { "" }) to (kv.getOrElse(1) { "" })
        }
    }
}

// ── Self-signed TLS certificate ─────────────────────────────────────────────
private fun buildSslContext(): Pair<SSLContext, ByteArray> {
    val bc  = BouncyCastleProvider()
    val kpg = KeyPairGenerator.getInstance("RSA")
    kpg.initialize(2048)
    val kp = kpg.generateKeyPair()

    val now     = Date()
    val expires = Date(now.time + 3650L * 86400 * 1000)
    val name    = X500Name("CN=hexapod.local")
    val cert    = JcaX509CertificateConverter().setProvider(bc).getCertificate(
        JcaX509v3CertificateBuilder(name, BigInteger.ONE, now, expires, name, kp.public)
            .build(JcaContentSignerBuilder("SHA256withRSA").setProvider(bc).build(kp.private))
    )

    val ks = KeyStore.getInstance("PKCS12")
    ks.load(null, null)
    ks.setKeyEntry("k", kp.private, CharArray(0), arrayOf(cert))

    val kmf = KeyManagerFactory.getInstance(KeyManagerFactory.getDefaultAlgorithm())
    kmf.init(ks, CharArray(0))

    val ctx = SSLContext.getInstance("TLS")
    ctx.init(kmf.keyManagers, null, null)
    return ctx to cert.encoded
}

// ── Embedded web UI ──────────────────────────────────────────────────────────
private val HTML = """<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>Hexapod Controller</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;}
html,body{
  width:100vw;height:100vh;overflow:hidden;
  background:#c8c8cc;
  display:flex;align-items:center;justify-content:center;
  font-family:-apple-system,BlinkMacSystemFont,'Helvetica Neue',Arial,sans-serif;
  padding-bottom:env(safe-area-inset-bottom,0px);
}
#phone-shell{
  flex-shrink:0;
  background:linear-gradient(160deg,#d8d8dc 0%,#c4c4c8 50%,#b8b8bc 100%);
  border-radius:46px;padding:10px;
  box-shadow:
    0 0 0 1px rgba(255,255,255,0.7),
    0 0 0 2px rgba(0,0,0,0.08),
    0 30px 80px rgba(0,0,0,0.32),
    0 10px 28px rgba(0,0,0,0.18),
    inset 0 1px 0 rgba(255,255,255,0.85),
    inset 0 -1px 0 rgba(0,0,0,0.22);
  display:flex;align-items:center;justify-content:center;
}
#screen-wrap{overflow:hidden;border-radius:36px;flex-shrink:0;}
#phone-screen{
  width:844px;height:366px;border-radius:36px;overflow:hidden;
  position:relative;background:#e8e8ea;transform-origin:0 0;flex-shrink:0;
}
/* ── App ── */
#app{
  display:flex;width:844px;height:366px;position:relative;z-index:1;
  background:#e8e8ea;
}
/* ── Joystick zones ── */
.jzone{
  width:210px;flex-shrink:0;
  display:flex;flex-direction:column;align-items:center;justify-content:center;
  gap:10px;padding:14px 12px;
  touch-action:none;-webkit-user-select:none;user-select:none;
}
#lz{justify-content:space-between;}
.jpad{
  border-radius:50%;
  background:#1c1c1e;
  overflow:hidden;
  box-shadow:
    0 8px 24px rgba(0,0,0,0.28),
    0 3px 8px rgba(0,0,0,0.18),
    0 0 0 1px rgba(0,0,0,0.12);
}
.jpad-inner{background:transparent;border:none;box-shadow:none;padding:8px;}
.jlbl{
  color:rgba(0,0,0,0.32);
  font-size:7px;font-weight:600;letter-spacing:2px;text-transform:uppercase;text-align:center;
}
/* ── Center column ── */
#cz{flex:1;display:flex;flex-direction:column;min-width:0;overflow:hidden;}
/* LED bar */
#led-bar{
  flex-shrink:0;padding:8px 10px 5px;
  display:flex;align-items:center;justify-content:space-between;gap:6px;
}
.led-l{display:flex;align-items:center;gap:6px;}
.led-dot{width:6px;height:6px;border-radius:50%;flex-shrink:0;background:#1c1c1e;}
.led-title{font-size:9px;font-weight:700;letter-spacing:2px;color:#1c1c1e;}
#led-status{font-size:8px;font-weight:500;letter-spacing:1px;color:rgba(0,0,0,0.38);flex:1;text-align:center;}
.led-r{
  background:#1c1c1e;color:#fff;
  font-size:7px;font-weight:600;letter-spacing:1px;
  padding:2px 9px;border-radius:100px;
}
/* 3D viewport */
#view-wrap{
  position:relative;flex:1;min-height:0;overflow:hidden;
  margin:0 6px;border-radius:10px;background:#1c1c1e;
}
#oc{position:absolute;top:0;left:0;width:100%;height:100%;}
#view-toggle{
  position:absolute;top:6px;right:6px;z-index:5;
  background:rgba(255,255,255,0.11);border:none;
  color:rgba(255,255,255,0.55);font-size:7px;font-weight:600;
  padding:3px 8px;border-radius:100px;cursor:pointer;
  -webkit-user-select:none;letter-spacing:1px;
}
/* Controls */
#ctrl{
  padding:4px 10px 6px;flex-shrink:0;
  border-top:1px solid rgba(0,0,0,0.08);
}
#xarrow{
  display:block;width:100%;background:none;border:none;cursor:pointer;
  color:rgba(0,0,0,0.22);font-size:11px;padding:0 0 2px;
  transition:transform .22s;-webkit-user-select:none;
}
#xarrow.open{transform:rotate(180deg);}
#xpanel{
  position:absolute;bottom:0;left:0;right:0;z-index:6;
  background:rgba(22,22,24,0.94);backdrop-filter:blur(12px);-webkit-backdrop-filter:blur(12px);
  padding:12px 14px 10px;border-radius:10px 10px 0 0;
  transform:translateY(100%);transition:transform .22s cubic-bezier(.4,0,.2,1);
}
#xpanel.open{transform:translateY(0);}
#xpanel .sr label{color:rgba(255,255,255,0.45);}
#xpanel .sr input[type=range]::-webkit-slider-runnable-track{background:rgba(255,255,255,0.15);}
#xpanel .sr input[type=range]::-webkit-slider-thumb{background:#e5e5ea;}
#xpanel .sv{color:rgba(255,255,255,0.50);}
.sr{display:flex;align-items:center;gap:6px;margin:3px 0;}
.sr label{
  color:rgba(0,0,0,0.40);font-size:7px;font-weight:600;
  width:50px;flex-shrink:0;letter-spacing:1px;text-transform:uppercase;
}
.sr input[type=range]{flex:1;height:24px;cursor:pointer;-webkit-appearance:none;background:transparent;touch-action:none;}
.sr input[type=range]::-webkit-slider-runnable-track{height:6px;border-radius:3px;background:rgba(0,0,0,0.13);}
.sr input[type=range]::-webkit-slider-thumb{
  -webkit-appearance:none;width:22px;height:22px;border-radius:50%;
  margin-top:-8px;background:#1c1c1e;
  box-shadow:0 2px 6px rgba(0,0,0,0.30);
}
.sv{color:rgba(0,0,0,0.50);font-size:9px;font-weight:600;width:26px;text-align:right;flex-shrink:0;font-variant-numeric:tabular-nums;}
.br{display:flex;gap:4px;margin-top:5px;}
/* Buttons */
.btn{
  flex:1;padding:6px 4px;cursor:pointer;-webkit-user-select:none;
  font-family:-apple-system,BlinkMacSystemFont,'Helvetica Neue',Arial,sans-serif;
  font-size:8px;font-weight:600;letter-spacing:0.5px;
  color:#fff;background:#1c1c1e;
  border:none;border-radius:100px;
  box-shadow:0 2px 6px rgba(0,0,0,0.18),0 1px 2px rgba(0,0,0,0.10);
  transition:background .12s,transform .08s;
}
.btn:active{background:#3a3a3c;transform:scale(0.96);}
#sb.on{background:#0a84ff;}
#mb.on{background:#30d158;}
#trim-btn{max-width:32px;font-size:13px;border-radius:50%;padding:5px;}
#pi-st{font-size:5px;color:rgba(0,0,0,0.22);display:block;text-align:center;margin-top:2px;letter-spacing:2px;}
/* Foot dots */
.fov-dot{
  position:absolute;width:5px;height:5px;border-radius:50%;
  background:rgba(255,255,255,0.14);border:1px solid rgba(255,255,255,0.20);
  z-index:10;transform:translate(-50%,-50%);transition:background .1s,box-shadow .1s;
}
.fov-dot.on{background:#0a84ff;border-color:#0060cc;box-shadow:0 0 6px rgba(10,132,255,0.9);}
.fov-lbl{position:absolute;top:50%;left:calc(100% + 3px);transform:translateY(-50%);font-size:5px;color:rgba(255,255,255,0.32);white-space:nowrap;pointer-events:none;}
.fov-dot.lbl-left .fov-lbl{left:auto;right:calc(100% + 3px);}
.fov-dot.lbl-below .fov-lbl{top:calc(100% + 3px);left:50%;right:auto;transform:translateX(-50%);}
/* Cal panel */
#calp{
  position:absolute;top:0;left:0;width:844px;height:366px;
  background:#f2f2f7;z-index:100;display:flex;flex-direction:column;
  transform:translateY(100%);transition:transform .28s cubic-bezier(.4,0,.2,1);
}
#calp.open{transform:translateY(0);}
#cal-hdr{
  display:flex;align-items:center;justify-content:space-between;
  padding:8px 12px;flex-shrink:0;background:#f2f2f7;
  border-bottom:1px solid rgba(0,0,0,0.10);
}
#cal-title{color:#1c1c1e;font-size:9px;font-weight:700;letter-spacing:2px;}
.ccb{
  background:#1c1c1e;border:none;color:#fff;
  padding:4px 10px;border-radius:100px;font-size:7px;font-weight:600;
  cursor:pointer;letter-spacing:0.5px;box-shadow:0 1px 4px rgba(0,0,0,0.18);
}
.ccb.green{background:#30d158;}
.ccb:active{opacity:0.8;}
#wt-row{padding:5px 8px 3px;flex-shrink:0;}
#wt-card{
  background:#fff;border-radius:10px;padding:6px 10px;
  display:flex;align-items:center;gap:10px;flex-wrap:wrap;
  box-shadow:0 1px 4px rgba(0,0,0,0.07);border:1px solid rgba(0,0,0,0.06);
}
#wt-label{color:#ff6b00;font-size:8px;font-weight:700;flex-shrink:0;letter-spacing:1px;}
#wt-hint{color:rgba(0,0,0,0.42);font-size:6px;flex:1;}
#wt-hint2{color:rgba(0,0,0,0.28);font-size:5px;width:100%;margin-top:2px;}
#cal-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:5px;padding:4px 8px 8px;overflow-y:auto;flex:1;}
.cc{background:#fff;border-radius:10px;padding:6px 7px;box-shadow:0 1px 3px rgba(0,0,0,0.07);border:1px solid rgba(0,0,0,0.06);}
.cc-name{color:#1c1c1e;font-size:8px;font-weight:700;text-align:center;margin-bottom:4px;letter-spacing:2px;}
.cr{display:flex;align-items:center;gap:3px;margin:2px 0;}
.cr-lbl{color:rgba(0,0,0,0.42);font-size:6px;width:30px;text-transform:uppercase;flex-shrink:0;letter-spacing:0.5px;}
.ca{
  background:#1c1c1e;border:none;color:#fff;
  width:22px;height:22px;border-radius:6px;font-size:13px;
  cursor:pointer;flex-shrink:0;line-height:20px;text-align:center;
  -webkit-user-select:none;box-shadow:0 1px 3px rgba(0,0,0,0.20);
}
.ca:active{opacity:0.75;}
.cv{color:#1c1c1e;font-size:9px;font-weight:600;flex:1;text-align:center;min-width:32px;font-variant-numeric:tabular-nums;}
</style>
</head>
<body>
<div id="phone-shell">
  <div id="screen-wrap">
  <div id="phone-screen">
<div id="app">
  <div class="jzone" id="lz">
    <div id="led-bar">
      <div class="led-l"><div class="led-dot"></div><span class="led-title">HEXAPOD</span></div>
      <span id="led-status">READY</span>
      <span class="led-r" id="led-gait">TRIPOD</span>
    </div>
    <div class="jpad"><div class="jpad-inner"><canvas id="lj"></canvas></div></div>
    <div class="jlbl">Move</div>
  </div>
  <div id="cz">
    <div id="view-wrap">
      <canvas id="oc"></canvas>
      <div id="cam-view" style="position:absolute;top:0;left:0;width:100%;height:100%;background:#0a0a0a;display:none;align-items:center;justify-content:center;flex-direction:column;gap:6px;">
        <img src="/camera" style="max-width:100%;max-height:100%;object-fit:contain;" onerror="this.style.display='none';document.getElementById('cam-msg').style.display='block'">
        <span id="cam-msg" style="display:none;color:rgba(255,255,255,0.20);font-size:7px;letter-spacing:3px;">NO CAMERA</span>
      </div>
      <button id="view-toggle" onpointerdown="toggleView()">3D</button>
      <div class="fov-dot lbl-below" id="fov0"><span class="fov-lbl">FL</span></div>
      <div class="fov-dot lbl-below" id="fov1"><span class="fov-lbl">ML</span></div>
      <div class="fov-dot lbl-below" id="fov2"><span class="fov-lbl">BL</span></div>
      <div class="fov-dot lbl-below" id="fov3"><span class="fov-lbl">FR</span></div>
      <div class="fov-dot lbl-below" id="fov4"><span class="fov-lbl">MR</span></div>
      <div class="fov-dot lbl-below" id="fov5"><span class="fov-lbl">BR</span></div>
      <div id="xpanel">
        <div class="sr"><label>Body</label><input type="range" min="-150" max="85" value="0" oninput="sv('vb',this.value)"><span class="sv" id="vb">0</span></div>
        <div class="sr"><label>Reach</label><input type="range" min="-80" max="80" value="0" oninput="sv('vst',this.value)"><span class="sv" id="vst">0</span></div>
        <div class="sr"><label>Bob</label><input type="range" min="0" max="40" value="0" oninput="sv('vbob',this.value)"><span class="sv" id="vbob">0</span></div>
        <div class="sr"><label>Arc</label><input type="range" min="3" max="30" step="1" value="15" oninput="svArc(this.value)"><span class="sv" id="varc">1.5</span></div>
      </div>
    </div>
    <div id="ctrl">
      <button id="xarrow" onpointerdown="toggleXpanel()">&#9650;</button>
      <div class="sr"><label>Speed</label><input type="range" min="2" max="40" value="10" oninput="svSpd(this.value)"><span class="sv" id="vspd">1.0</span></div>
      <div class="sr"><label>Step Len</label><input type="range" min="10" max="150" value="60" oninput="sv('vs',this.value)"><span class="sv" id="vs">60</span></div>
      <div class="sr"><label>Step H</label><input type="range" min="5" max="250" value="40" oninput="sv('vh',this.value)"><span class="sv" id="vh">40</span></div>
      <div class="br">
        <button class="btn" id="sb" onpointerdown="tgStab()">STABILIZE: OFF</button>
        <button class="btn" id="db" onpointerdown="fetch('/walk?on=0').catch(function(){});fetch('/cmd?c=DA').catch(function(){})">DISABLE</button>
        <button class="btn" id="trim-btn" onpointerdown="openCal()">&#9881;</button>
      </div>
      <div class="br">
        <button class="btn" id="gb" onpointerdown="cycleGait()">TRIPOD</button>
        <button class="btn" id="mb" onpointerdown="tgPose()">POSE</button>
      </div>
      <span id="pi-st">Pi: Offline</span>
    </div>
  </div>
  <div class="jzone" id="rz">
    <div class="jpad"><div class="jpad-inner"><canvas id="rj"></canvas></div></div>
    <div class="jlbl">Turn</div>
  </div>
</div>
<div id="calp">
  <div id="cal-hdr">
    <span id="cal-title">SERVO TRIM</span>
    <button class="ccb green" onpointerdown="fetch('/cal-pose').catch(function(){})">CAL POSE</button>
    <button class="ccb" onpointerdown="closeCal()">BACK</button>
  </div>
  <div id="wt-row">
    <div id="wt-card">
      <span id="wt-label">WALK TRIM</span>
      <span id="wt-hint">Cancel straight-line drift</span>
      <div class="cr"><span class="cr-lbl">Bias</span><button class="ca" onpointerdown="startHold(function(){adjWT(-0.01)})" onpointerup="stopHold()" onpointercancel="stopHold()" onpointerleave="stopHold()">&#8722;</button><span class="cv" id="tv-wt">+0.00</span><button class="ca" onpointerdown="startHold(function(){adjWT(0.01)})" onpointerup="stopHold()" onpointercancel="stopHold()" onpointerleave="stopHold()">+</button></div>
      <div id="wt-hint2">Drifts left? tap + &nbsp;|&nbsp; Drifts right? tap &#8722;</div>
    </div>
  </div>
  <div id="cal-grid"></div>
</div>

<script>
// ── Joystick ─────────────────────────────────────────────────────────────
function Joy(id){
  var cv=document.getElementById(id);
  this.cv=cv;this.ctx=cv.getContext('2d');
  this.vx=0;this.vy=0;this.dn=false;this.tid=-1;
  var me=this;
  cv.addEventListener('pointerdown',function(e){
    if(me.dn)return;
    me.tid=e.pointerId;me.dn=true;
    cv.setPointerCapture(e.pointerId);
    me.mv(e.clientX,e.clientY);me.draw();
  });
  cv.addEventListener('pointermove',function(e){if(!me.dn||e.pointerId!==me.tid)return;me.mv(e.clientX,e.clientY);});
  cv.addEventListener('pointerup',function(e){if(e.pointerId===me.tid)me.rst();});
  cv.addEventListener('pointercancel',function(e){if(e.pointerId===me.tid)me.rst();});
}
Joy.prototype.mv=function(cx,cy){
  var r=this.cv.getBoundingClientRect(),w=this.cv.width,h=this.cv.height;
  // Convert CSS-pixel offset to canvas-pixel offset (canvas may be CSS-scaled)
  var scx=r.width/w,scy=r.height/h;
  var R=Math.min(w,h)/2-10;
  var dx=(cx-r.left-r.width/2)/scx,dy=(cy-r.top-r.height/2)/scy;
  var d=Math.sqrt(dx*dx+dy*dy);if(d>R){dx=dx/d*R;dy=dy/d*R;}
  this.vx=dx/R;this.vy=dy/R;this.draw();
};
Joy.prototype.rst=function(){this.vx=0;this.vy=0;this.dn=false;this.tid=null;this.draw();};
Joy.prototype.draw=function(){
  var cv=this.cv,ctx=this.ctx,w=cv.width,h=cv.height,cx=w/2,cy=h/2;
  var R=Math.min(w,h)/2-10,kr=Math.min(R*.38,30);
  var kx=cx+this.vx*(R-kr),ky=cy+this.vy*(R-kr);
  ctx.clearRect(0,0,w,h);
  // Subtle guide cross
  var mr=R*.72,ml=R*.22;
  ctx.strokeStyle='rgba(255,255,255,0.09)';ctx.lineWidth=1;ctx.lineCap='round';
  ctx.beginPath();
  ctx.moveTo(cx,cy-mr);ctx.lineTo(cx,cy-ml);ctx.moveTo(cx,cy+ml);ctx.lineTo(cx,cy+mr);
  ctx.moveTo(cx-mr,cy);ctx.lineTo(cx-ml,cy);ctx.moveTo(cx+ml,cy);ctx.lineTo(cx+mr,cy);
  ctx.stroke();ctx.lineCap='butt';
  // Knob drop shadow
  ctx.beginPath();ctx.arc(kx+1,ky+3,kr,0,Math.PI*2);
  ctx.fillStyle='rgba(0,0,0,0.28)';ctx.fill();
  // Flat knob
  ctx.beginPath();ctx.arc(kx,ky,kr,0,Math.PI*2);
  ctx.fillStyle=this.dn?'#0a84ff':'rgba(255,255,255,0.88)';ctx.fill();
};
// Patch all range sliders to use pointer events so they work during multi-touch
function patchSliders(){
  var sls=document.querySelectorAll('input[type=range]');
  for(var s=0;s<sls.length;s++){(function(sl){
    var act=false,ptid=-1;
    function fromPt(e){
      var r=sl.getBoundingClientRect();
      var ratio=Math.max(0,Math.min(1,(e.clientX-r.left)/r.width));
      var mn=+sl.min,mx=+sl.max,st=+(sl.step)||1;
      sl.value=Math.round((mn+ratio*(mx-mn))/st)*st;
      sl.dispatchEvent(new Event('input',{bubbles:true}));
    }
    sl.addEventListener('pointerdown',function(e){act=true;ptid=e.pointerId;sl.setPointerCapture(e.pointerId);fromPt(e);});
    sl.addEventListener('pointermove',function(e){if(!act||e.pointerId!==ptid)return;fromPt(e);});
    sl.addEventListener('pointerup',function(e){if(e.pointerId===ptid)act=false;});
    sl.addEventListener('pointercancel',function(e){if(e.pointerId===ptid)act=false;});
  })(sls[s]);}
}
var LJ,RJ;
function sizeJoys(){
  var lz=document.getElementById('lz');
  var sz=Math.min(lz.clientWidth-40,Math.floor(366*.52));
  sz=Math.max(sz,80);
  ['lj','rj'].forEach(function(id){var c=document.getElementById(id);c.width=sz;c.height=sz;});
  if(LJ){LJ.draw();RJ.draw();}
}

// ── Controls ─────────────────────────────────────────────────────────────
var GP={body:0,stance:0,step:60,height:40,speed:1.0,bob:0,arc:1.5};
function sv(id,v){
  document.getElementById(id).innerText=v;
  var n=parseInt(v);
  if(id==='vb')GP.body=n;else if(id==='vst')GP.stance=n;
  else if(id==='vs')GP.step=n;else if(id==='vh')GP.height=n;
  else if(id==='vbob')GP.bob=n;
  sendGait();
}
function svSpd(v){GP.speed=parseFloat(v)/10;document.getElementById('vspd').innerText=GP.speed.toFixed(1);sendGait();}
function svArc(v){GP.arc=parseFloat(v)/10;document.getElementById('varc').innerText=GP.arc.toFixed(1);sendGait();}
function sendGait(){fetch('/gait?body='+GP.body+'&stance='+GP.stance+'&step='+GP.step+'&height='+GP.height+'&speed='+GP.speed+'&bob='+GP.bob+'&arc='+GP.arc).catch(function(){});}
var stabOn=false,walking=false,gaitIdx=0,poseMode=false;
var GAITS=['TRIPOD','RIPPLE','WAVE','TRIPLE','SPIDER'];
function tgStab(){stabOn=!stabOn;var b=document.getElementById('sb');b.textContent='STABILIZE: '+(stabOn?'ON':'OFF');b.className='btn'+(stabOn?' on':'');fetch('/stabilize?on='+(stabOn?'1':'0')).catch(function(){});}
function cycleGait(){gaitIdx=(gaitIdx+1)%5;var g=GAITS[gaitIdx];document.getElementById('gb').textContent=g;document.getElementById('led-gait').textContent=g;fetch('/gait-type?t='+gaitIdx).catch(function(){});}
function tgPose(){
  poseMode=!poseMode;
  var b=document.getElementById('mb');
  b.className='btn'+(poseMode?' on':'');
  b.textContent=poseMode?'POSE: ON':'POSE';
  if(poseMode){
    fetch('/walk?on=0').catch(function(){});
  } else {
    fetch('/body-pose?x=0&z=0&pitch=0&roll=0').catch(function(){});
  }
}
function toggleXpanel(){var p=document.getElementById('xpanel'),a=document.getElementById('xarrow');p.classList.toggle('open');a.classList.toggle('open');}
function setWalkState(on){walking=on;document.getElementById('led-status').innerText=on?'WALKING':'READY';}
var camView=false;
function toggleView(){
  camView=!camView;
  document.getElementById('oc').style.display=camView?'none':'block';
  var cv2=document.getElementById('cam-view');
  if(cv2) cv2.style.display=camView?'flex':'none';
  document.getElementById('view-toggle').textContent=camView?'3D':'CAM';
  if(!camView)setTimeout(function(){var e=new Event('resize');window.dispatchEvent(e);},50);
}

// ── Three.js ─────────────────────────────────────────────────────────────
var COXA_MM=50.8,FEMUR_MM=109.2,TIBIA_MM=190.5;  // 2.0" / 4.3" / 7.5"
var TIBIA_S=1.14;                                  // Three.js units for tibia (visual scale anchor)
var SCALE_MM=TIBIA_MM/TIBIA_S;                     // 167.1 mm per Three.js unit
var COXA_S=COXA_MM/SCALE_MM;                       // 0.3040 (exact from mm)
var FEMUR_S=FEMUR_MM/SCALE_MM;                     // 0.6535 (exact from mm)
var C35=Math.cos(35*Math.PI/180),S35=Math.sin(35*Math.PI/180);
var C145=Math.cos(145*Math.PI/180),S145=Math.sin(145*Math.PI/180);
var MANGS=[35,90,145,35,90,145],MZ=[.75,0,-.75,.75,0,-.75],SIDE=[-1,-1,-1,1,1,1];
var LC=[0xffffff,0xffffff,0xffffff,0xffffff,0xffffff,0xffffff];
// Mirror of HexapodEngine.kt solveIK — inputs in mm, outputs degrees
function solveIK_mm(fx,fy,fz){
  var c=Math.atan2(fx,fz)*180/Math.PI;
  var h=Math.sqrt(fx*fx+fz*fz),dx=h-COXA_MM,L=Math.sqrt(dx*dx+fy*fy);
  var mx=FEMUR_MM+TIBIA_MM-1;
  if(L>mx){var sc=mx/L;dx*=sc;fy*=sc;L=mx;}
  if(L<1)return{c:0,f:0,t:0};
  var a1=Math.atan2(fy,dx);
  var ca2=(FEMUR_MM*FEMUR_MM+L*L-TIBIA_MM*TIBIA_MM)/(2*FEMUR_MM*L);
  var f=(a1+Math.acos(Math.max(-1,Math.min(1,ca2))))*180/Math.PI;
  var ck=(FEMUR_MM*FEMUR_MM+TIBIA_MM*TIBIA_MM-L*L)/(2*FEMUR_MM*TIBIA_MM);
  var t=90-Math.acos(Math.max(-1,Math.min(1,ck)))*180/Math.PI;
  return{c:c,f:f,t:t};
}
function legFK(i,c,f,t){
  var s=SIDE[i],mz=MZ[i];
  var br=MANGS[i]*Math.PI/180,hr=br+s*c*Math.PI/180;
  var hx=s*Math.sin(hr),hz=Math.cos(hr);
  var p0=new THREE.Vector3(s*.425,0,mz);
  var p1=new THREE.Vector3(p0.x+hx*COXA_S,0,p0.z+hz*COXA_S);
  var fr=f*Math.PI/180;
  var p2=new THREE.Vector3(p1.x+hx*Math.cos(fr)*FEMUR_S,p1.y+Math.sin(fr)*FEMUR_S,p1.z+hz*Math.cos(fr)*FEMUR_S);
  var tr=(f-90-t)*Math.PI/180;
  var p3=new THREE.Vector3(p2.x+hx*Math.cos(tr)*TIBIA_S,p2.y+Math.sin(tr)*TIBIA_S,p2.z+hz*Math.cos(tr)*TIBIA_S);
  return [p0,p1,p2,p3];
}
function initThree(){
  var cv=document.getElementById('oc');
  var rnd=new THREE.WebGLRenderer({canvas:cv,antialias:true});
  rnd.setPixelRatio(Math.min(window.devicePixelRatio||1,2));
  rnd.setClearColor(0x1c1c1e,1);
  var sc=new THREE.Scene();
  var cam3=new THREE.PerspectiveCamera(52,2,.1,100);
  cam3.position.set(0,4.2,5.5);cam3.lookAt(0,.5,0);
  sc.add(new THREE.AmbientLight(0xffffff,0.55));
  var dl=new THREE.DirectionalLight(0xffffff,1.8);dl.position.set(4,8,5);sc.add(dl);
  var dl2=new THREE.DirectionalLight(0x88aaff,0.45);dl2.position.set(-5,3,-3);sc.add(dl2);
  var dl3=new THREE.DirectionalLight(0xff8844,0.22);dl3.position.set(2,-2,4);sc.add(dl3);
  var gridMat=new THREE.ShaderMaterial({
    uniforms:{uOff:{value:new THREE.Vector2(0,0)},uRot:{value:0}},
    vertexShader:`varying vec3 vW;void main(){vec4 wp=modelMatrix*vec4(position,1.0);vW=wp.xyz;gl_Position=projectionMatrix*viewMatrix*wp;}`,
    fragmentShader:`precision highp float;
varying vec3 vW;uniform vec2 uOff;uniform float uRot;
void main(){
  float cell=0.5;
  float c=cos(-uRot),s=sin(-uRot);
  vec2 gp=vec2(c*vW.x-s*vW.z,s*vW.x+c*vW.z)-uOff;
  vec2 g=abs(fract(gp/cell-0.5)-0.5);
  vec2 fw=fwidth(gp/cell);
  float lw=0.04;
  float ln=max(1.0-smoothstep(0.0,lw+fw.x,g.x),1.0-smoothstep(0.0,lw+fw.y,g.y));
  float dist=length(vW.xz);
  float fade=1.0-smoothstep(1.2,4.5,dist);
  float alpha=ln*fade;
  if(alpha<0.005)discard;
  vec3 col=mix(vec3(0.14,0.14,0.15),vec3(0.25,0.25,0.27),fade);
  gl_FragColor=vec4(col,alpha);
}`,
    transparent:true,depthWrite:false
  });
  var grd=new THREE.Mesh(new THREE.PlaneGeometry(20,20),gridMat);
  grd.rotation.x=-Math.PI/2;
  sc.add(grd);
  var root=new THREE.Group();
  var _YAX=new THREE.Vector3(0,1,0);
  var _ZAX=new THREE.Vector3(0,0,1);
  function updateCyl(mesh,a,b){
    var d=new THREE.Vector3().subVectors(b,a);var len=d.length();
    mesh.position.addVectors(a,b).multiplyScalar(0.5);
    mesh.scale.y=len;
    if(len>1e-6)mesh.quaternion.setFromUnitVectors(_YAX,d.divideScalar(len));
  }
  function updateSpoke(mesh,a,b){
    var d=new THREE.Vector3().subVectors(b,a);var len=d.length();
    mesh.position.addVectors(a,b).multiplyScalar(0.5);
    mesh.scale.z=len;
    if(len>1e-6)mesh.quaternion.setFromUnitVectors(_ZAX,d.divideScalar(len));
  }
  function tibiaPoints(p2,p3){
    var mid=new THREE.Vector3().addVectors(p2,p3).multiplyScalar(0.5);
    var out=new THREE.Vector3(p3.x,0,p3.z);
    if(out.length()>1e-6)out.normalize();else out.set(0,0,1);
    var ctrl=mid.clone().addScaledVector(out,0.20);
    var r=[],ts=[0,1/3,2/3,1];
    for(var k=0;k<4;k++){var t=ts[k],mt=1-t;r.push(new THREE.Vector3(mt*mt*p2.x+2*mt*t*ctrl.x+t*t*p3.x,mt*mt*p2.y+2*mt*t*ctrl.y+t*t*p3.y,mt*mt*p2.z+2*mt*t*ctrl.z+t*t*p3.z));}
    return r;
  }
  var cylMatW=new THREE.MeshPhongMaterial({color:0xffffff,shininess:90,specular:0xaaaaaa});
  var cylMatB=new THREE.MeshPhongMaterial({color:0x111111,shininess:60,specular:0x333333});
  var jMatB=new THREE.MeshPhongMaterial({color:0x111111,shininess:60,specular:0x333333});
  // Skeletal body: central hub ring + 6 spokes + outer ring
  var cen=new THREE.Vector3(0,0,0);
  var hubGeo=new THREE.TorusGeometry(0.52,0.028,8,32);hubGeo.rotateX(Math.PI/2);
  var hub=new THREE.Mesh(hubGeo,cylMatW);hub.scale.y=3.0;root.add(hub);
  var cnode=new THREE.Mesh(new THREE.SphereGeometry(0.040,10,10),jMatB);root.add(cnode);
  var mpts=[
    new THREE.Vector3(-0.425,0,0.75),new THREE.Vector3(-0.425,0,0),new THREE.Vector3(-0.425,0,-0.75),
    new THREE.Vector3(0.425,0,0.75),new THREE.Vector3(0.425,0,0),new THREE.Vector3(0.425,0,-0.75)
  ];
  for(var bi=0;bi<6;bi++){
    var sp=new THREE.Mesh(new THREE.BoxGeometry(0.040,0.16,1),cylMatW);
    root.add(sp);updateSpoke(sp,cen,mpts[bi]);
    var mn=new THREE.Mesh(new THREE.SphereGeometry(0.040,10,10),jMatB);mn.position.copy(mpts[bi]);root.add(mn);
  }

  var legs3d=[];
  for(var i=0;i<6;i++){
    var pts=legFK(i,0,0,0);
    var cx=new THREE.Mesh(new THREE.CylinderGeometry(.040,.040,1,10),cylMatW);root.add(cx);updateCyl(cx,pts[0],pts[1]);
    var fm=new THREE.Mesh(new THREE.CylinderGeometry(.036,.036,1,10),cylMatW);root.add(fm);updateCyl(fm,pts[1],pts[2]);
    var tbSegs=[];
    for(var s=0;s<3;s++){var ts=new THREE.Mesh(new THREE.CylinderGeometry(.030,.022,1,10),cylMatW);root.add(ts);tbSegs.push(ts);}
    var bp=tibiaPoints(pts[2],pts[3]);
    for(var s=0;s<3;s++)updateCyl(tbSegs[s],bp[s],bp[s+1]);
    var cnMat=new THREE.MeshPhongMaterial({color:0x0a84ff,shininess:160,specular:0xaaddff,emissive:0x0a84ff,emissiveIntensity:0.0});
    var cn=new THREE.Mesh(new THREE.ConeGeometry(.028,.11,8),cnMat);root.add(cn);
    var cd0=new THREE.Vector3().subVectors(bp[3],bp[2]).normalize();
    cn.quaternion.setFromUnitVectors(_YAX,cd0);cn.position.copy(bp[3]).addScaledVector(cd0,.055);
    var j1=new THREE.Mesh(new THREE.SphereGeometry(.044,12,12),jMatB);j1.position.copy(pts[1]);root.add(j1);
    var j2=new THREE.Mesh(new THREE.SphereGeometry(.044,12,12),jMatB);j2.position.copy(pts[2]);root.add(j2);
    legs3d.push({cx:cx,fm:fm,tbSegs:tbSegs,cn:cn,cnMat:cnMat,j1:j1,j2:j2});
  }
  root.rotation.y=Math.PI;
  sc.add(root);
  function resize(){var w=cv.clientWidth,h=cv.clientHeight;if(!w||!h)return;rnd.setSize(w,h,false);cam3.aspect=w/h;cam3.updateProjectionMatrix();}
  resize();setTimeout(resize,100);window.addEventListener('resize',resize);
  var walkPhase=0,gridOX=0,gridOZ=0,gridRY=0,walkAmp=0,tripleBack=false,prevFeetZ=[null,null,null,null,null,null],prevFeetX=[null,null,null,null,null,null],spVH=[1,1,1,1,1,1],spVOn=[false,false,false,false,false,false];
  var simOffsets=[0,.5,0,.5,0,.5],simSwingFrac=0.5;
  // Load trims from robot if connected; update cal panel if open
  fetch('/trims').then(function(r){return r.json();}).then(function(arr){
    for(var i=0;i<6;i++) TR[i]={c:arr[i].c,f:arr[i].f,t:arr[i].t,cs:arr[i].cs||1,fs:arr[i].fs||1,ts:arr[i].ts||1};
    if(document.getElementById('calp').classList.contains('open'))renderCal();
  }).catch(function(){});
  function animLegs(){
    var jdx=-((LJ&&LJ.vx)||0),jdz=(LJ&&-LJ.vy)||0,turn=-((RJ&&RJ.vx)||0);
    var mag=Math.sqrt(jdx*jdx+jdz*jdz),total=mag+Math.abs(turn)*.5;
    var moving=total>.06;
    var slen=(GP.step||60),sh=(GP.height||40),spd=Math.max(0.2,GP.speed||1.0);
    var dph=.025*Math.min(total*1.5,1)*spd;
    if(moving){
      walkPhase=(walkPhase+dph)%1;
      walkAmp=Math.min(1,walkAmp+0.08);
    }else{
      walkAmp=Math.max(0,walkAmp-0.03);
      if(walkAmp>0.005) walkPhase=(walkPhase+0.012)%1;
    }
    var animating=walkAmp>0.005;
    // Body world-height: gaitBodyH>0 crouches, <0 rises (matches HexapodEngine convention)
    var bh=GP.body||0;
    root.position.y=(TIBIA_MM+bh)/SCALE_MM;
    var simBX=poseMode&&RJ?RJ.vx*50:0,simBZ=poseMode&&RJ?-RJ.vy*50:0;
    var simRoll=poseMode&&LJ?-LJ.vx*0.4:0,simPitch=poseMode&&LJ?-LJ.vy*0.4:0;
    root.position.x=simBX/SCALE_MM;
    root.position.z=-simBZ/SCALE_MM;
    root.rotation.z=-simRoll;
    root.rotation.x=simPitch;
    var stanceZ=COXA_MM+FEMUR_MM+(GP.stance||0);
    // offsets: [FL,ML,BL,FR,MR,BR]
    // triple fwd: group A (FL→MR→BL) then group B (FR→ML→BR), staggered 1/12, SWING=1/3
    // triple bwd: group A (BL→MR→FL) then group B (BR→ML→FR) — front/back swap, middles same
    var TRIPLE_FWD=[0,5/12,5/6,1/2,11/12,1/3];
    var TRIPLE_BWD=[5/6,5/12,0,1/3,11/12,1/2];
    // spider: alternating diagonal sequence FL→BR→ML→FR→BL→MR, one leg at a time
    var SPIDER_GAIT=[0,2/3,1/3,1/2,1/6,5/6];
    var GAIT_OFFSETS=[[0,.5,0,.5,0,.5],[2/3,1/3,0,1/3,0,2/3],[0,5/6,2/3,.5,1/3,1/6],TRIPLE_FWD,SPIDER_GAIT];
    var GAIT_SWING=[.5,1/3,1/6,1/3,5/12];
    var tgtSwing=GAIT_SWING[gaitIdx]||.5;
    var baseGoffs=GAIT_OFFSETS[gaitIdx]||GAIT_OFFSETS[0];
    if(jdz>0.15)tripleBack=false;else if(jdz<-0.15)tripleBack=true;
    var tgtGoffs=(gaitIdx===3&&tripleBack)?TRIPLE_BWD:baseGoffs;
    // Smoothly interpolate toward target gait
    for(var k=0;k<6;k++){var td=(tgtGoffs[k]-simOffsets[k])%1;if(td>0.5)td-=1;else if(td<-0.5)td+=1;simOffsets[k]=(simOffsets[k]+td*0.06+1)%1;}
    simSwingFrac+=(tgtSwing-simSwingFrac)*0.06;
    var goffs=simOffsets,SWING=simSwingFrac;
    // Body bob: lift body slightly whenever legs are in swing
    if(animating&&GP.bob>0){
      var bobSig=0;
      for(var b=0;b<6;b++){var bph=(walkPhase+goffs[b])%1;if(bph<SWING)bobSig+=Math.sin(Math.PI*bph/SWING);}
      root.position.y+=walkAmp*GP.bob*bobSig/(SWING*6*SCALE_MM);
    }
// Per-leg stride factors — exact match to HexapodEngine gaitLoop xF/zF
    var xF=[
      jdx*C35+jdz*S35+turn,  // FL
      jdz+turn,               // ML
      -jdx*C35+jdz*S35+turn, // BL
      jdz*S35-jdx*C35-turn,  // FR
      jdz-turn,               // MR
      jdz*S35+jdx*C35-turn   // BR
    ];
    var zF=[
      -jdx*S35+jdz*C35,   // FL
      -jdx,               // ML
      -jdx*S35+jdz*C145,  // BL
      jdx*S35+jdz*C35,    // FR
      jdx,                // MR
      jdx*S35+jdz*C145    // BR
    ];
    var dZ=0,dX=0,dN=0;
    for(var i=0;i<6;i++){
      var ph=(walkPhase+goffs[i])%1;
      // Spider gait: roll a new random step height each time this leg lifts off
      if(gaitIdx===4){
        if(ph<SWING){if(!spVOn[i]){spVH[i]=0.25+Math.random()*1.55;spVOn[i]=true;}}
        else{spVOn[i]=false;}
      }
      var stepH=(gaitIdx===4)?sh*spVH[i]:sh;
      var foot_x=0,foot_y=-TIBIA_MM-bh,foot_z=stanceZ;
      if(animating){
        var stride=0;
        if(ph<SWING){
          var ts=ph/SWING,ev=0.5-0.5*Math.cos(Math.PI*ts);
          if(moving) stride=(ev*2-1)*slen*0.5;
          foot_y=-TIBIA_MM-bh+stepH*walkAmp*Math.pow(Math.sin(Math.PI*ts),GP.arc||1.5);
        } else {
          var ts2=(ph-SWING)/(1-SWING);
          if(moving) stride=(0.5-ts2)*slen;
          foot_y=-TIBIA_MM-bh;
        }
        foot_x=stride*xF[i];
        foot_z=stanceZ+stride*zF[i];
      }
      // Right legs (3-5) mirror x, matching HexapodEngine: mx = if right -x else x
      // Apply body pose offsets so feet stay planted while body moves/tilts
      var bsXn=SIDE[i]*Math.sin(MANGS[i]*Math.PI/180),bsZn=Math.cos(MANGS[i]*Math.PI/180);
      var DZ=COXA_MM+FEMUR_MM;
      var bsXOff=-simBX*bsZn+simBZ*bsXn;
      var bsZOff=-simBX*bsXn - simBZ*bsZn;
      var poseYOff=DZ*(bsZn*Math.sin(simPitch)-bsXn*Math.sin(simRoll));
      var ik_fx=(i>=3?-foot_x:foot_x)+bsXOff;
      var ang=solveIK_mm(ik_fx,foot_y+poseYOff,foot_z+bsZOff);
      var pts=legFK(i,ang.c,ang.f,ang.t);
      updateCyl(legs3d[i].cx,pts[0],pts[1]);
      updateCyl(legs3d[i].fm,pts[1],pts[2]);
      var bp=tibiaPoints(pts[2],pts[3]);
      for(var s=0;s<3;s++)updateCyl(legs3d[i].tbSegs[s],bp[s],bp[s+1]);
      var cd=new THREE.Vector3().subVectors(bp[3],bp[2]).normalize();
      legs3d[i].cn.quaternion.setFromUnitVectors(_YAX,cd);
      legs3d[i].cn.position.copy(bp[3]).addScaledVector(cd,.055);
      legs3d[i].j1.position.copy(pts[1]);
      legs3d[i].j2.position.copy(pts[2]);
      var onGround=!animating||(ph>=SWING);
      var targetGlow=onGround?1.5:0.0;
      legs3d[i].cnMat.emissiveIntensity+=(targetGlow-legs3d[i].cnMat.emissiveIntensity)*0.22;
      if(moving&&ph>=SWING){
        if(prevFeetZ[i]!==null){dZ+=pts[3].z-prevFeetZ[i];dX+=pts[3].x-prevFeetX[i];dN++;}
        prevFeetZ[i]=pts[3].z;prevFeetX[i]=pts[3].x;
      }else{prevFeetZ[i]=null;prevFeetX[i]=null;}
      var fd=document.getElementById('fov'+i);
      if(fd){
        if(camView){
          // Use view-wrap dims (cv is display:none in camera mode, clientWidth=0)
          var CP=[[14,22],[14,50],[14,78],[86,22],[86,50],[86,78]];
          var vwr=cv.parentElement,vw=vwr.clientWidth,vh=vwr.clientHeight;
          fd.style.left=(CP[i][0]/100*vw)+'px';
          fd.style.top=(CP[i][1]/100*vh)+'px';
        } else {
          var fv=new THREE.Vector3();legs3d[i].cn.getWorldPosition(fv);fv.project(cam3);
          var cw2=cv.clientWidth,ch2=cv.clientHeight;
          if(cw2&&ch2){
            fd.style.left=Math.max(6,Math.min(cw2-6,(fv.x*.5+.5)*cw2))+'px';
            fd.style.top=Math.max(6,Math.min(ch2-6,(-fv.y*.5+.5)*ch2))+'px';
          }
        }
        fd.classList.toggle('on',onGround);
      }
    }
    setWalkState(moving);
    // Translate grid in current heading frame so forward always means forward after turning
    if(moving){
      if(dN>0){
        var dXl=dX/dN,dZl=dZ/dN,hc=Math.cos(gridRY),hs=Math.sin(gridRY);
        gridOX+=-hc*dXl-hs*dZl;
        gridOZ+=hs*dXl-hc*dZl;
      }
      gridRY+=turn*slen*dph/(SCALE_MM*0.8);
    }else{for(var k=0;k<6;k++){prevFeetZ[k]=null;prevFeetX[k]=null;}}
    // Body always faces away from camera; heading is shown by grid rotation only
    root.rotation.y=Math.PI;
    gridMat.uniforms.uOff.value.set(gridOX,gridOZ);
    gridMat.uniforms.uRot.value=gridRY;
  }
  (function loop(){requestAnimationFrame(loop);animLegs();rnd.render(sc,cam3);})();
}
var scr=document.createElement('script');
scr.src='https://cdn.jsdelivr.net/npm/three@0.157.0/build/three.min.js';
scr.onload=function(){
  sizeJoys();LJ=new Joy('lj');RJ=new Joy('rj');initThree();patchSliders();
  setInterval(function(){
    if(!LJ||!RJ)return;
    if(poseMode){
      var roll=(-LJ.vx*0.4).toFixed(3);
      var pitch=(-LJ.vy*0.4).toFixed(3);
      var bx=(RJ.vx*50).toFixed(1),bz=(-RJ.vy*50).toFixed(1);
      fetch('/body-pose?x='+bx+'&z='+bz+'&pitch='+pitch+'&roll='+roll).catch(function(){});
    } else {
      var dx=LJ.vx,dz=-LJ.vy,turn=RJ.vx;
      var mov=Math.abs(dx)>.06||Math.abs(dz)>.06||Math.abs(turn)>.06;
      if(mov)fetch('/dir?dx='+dx.toFixed(3)+'&dz='+dz.toFixed(3)+'&turn='+turn.toFixed(3)+'&on=1').catch(function(){});
      else fetch('/dir?dx=0&dz=0&turn=0&on=0').catch(function(){});
    }
  },80);
};
document.head.appendChild(scr);

// ── Cal panel ─────────────────────────────────────────────────────────────
var walkTrim=0.0;
function adjWT(d){walkTrim=Math.max(-0.5,Math.min(0.5,Math.round((walkTrim+d)*100)/100));document.getElementById('tv-wt').innerText=(walkTrim>=0?'+':'')+walkTrim.toFixed(2);fetch('/walktrim?v='+walkTrim).catch(function(){});}
var TR=[],LNAMES=['FL','ML','BL','FR','MR','BR'];
for(var _i=0;_i<6;_i++) TR.push({c:0,f:0,t:0,cs:1.0,fs:1.0,ts:1.0});
function openCal(){renderCal();document.getElementById('calp').classList.add('open');}
function closeCal(){document.getElementById('calp').classList.remove('open');}
function renderCal(){
  var g=document.getElementById('cal-grid');g.innerHTML='';
  for(var i=0;i<6;i++){var d=document.createElement('div');d.className='cc';d.innerHTML='<div class="cc-name">'+LNAMES[i]+'</div>'+mkCr(i,'c','Coxa')+mkSc(i,'c')+mkCr(i,'f','Femur')+mkSc(i,'f')+mkCr(i,'t','Tibia')+mkSc(i,'t');g.appendChild(d);}
}
function mkCr(l,j,n){var v=TR[l][j];return '<div class="cr"><span class="cr-lbl">'+n+'</span><button class="ca" onpointerdown="startHold(function(){adj('+l+',\''+j+'\',-1)})" onpointerup="stopHold()" onpointercancel="stopHold()" onpointerleave="stopHold()">&#8722;</button><span class="cv" id="tv-'+l+'-'+j+'">'+(v>=0?'+':'')+v.toFixed(1)+'&#176;</span><button class="ca" onpointerdown="startHold(function(){adj('+l+',\''+j+'\',1)})" onpointerup="stopHold()" onpointercancel="stopHold()" onpointerleave="stopHold()">+</button></div>';}
function mkSc(l,j){var k=j+'s',v=TR[l][k];return '<div class="cr"><span class="cr-lbl" style="color:#ff6b00;font-size:5px">&#215;scale</span><button class="ca" style="background:#c05000" onpointerdown="startHold(function(){adjSc('+l+',\''+j+'\',-0.05)})" onpointerup="stopHold()" onpointercancel="stopHold()" onpointerleave="stopHold()">&#8722;</button><span class="cv" id="tv-'+l+'-'+k+'" style="color:#ff6b00">&#215;'+v.toFixed(2)+'</span><button class="ca" style="background:#c05000" onpointerdown="startHold(function(){adjSc('+l+',\''+j+'\',0.05)})" onpointerup="stopHold()" onpointercancel="stopHold()" onpointerleave="stopHold()">+</button></div>';}
function adj(l,j,d){TR[l][j]=Math.round((TR[l][j]+d)*10)/10;var v=TR[l][j];document.getElementById('tv-'+l+'-'+j).innerText=(v>=0?'+':'')+v.toFixed(1)+'°';fetch('/trim?leg='+l+'&coxa='+TR[l].c+'&femur='+TR[l].f+'&tibia='+TR[l].t).catch(function(){});}
function adjSc(l,j,d){var k=j+'s';TR[l][k]=Math.max(0.5,Math.min(2.0,Math.round((TR[l][k]+d)*100)/100));document.getElementById('tv-'+l+'-'+k).innerText='×'+TR[l][k].toFixed(2);fetch('/scale?leg='+l+'&j='+j+'&v='+TR[l][k]).catch(function(){});}
var _ht=null,_hi=null;
function startHold(fn){fn();_ht=setTimeout(function(){_hi=setInterval(fn,80);},400);}
function stopHold(){clearTimeout(_ht);clearInterval(_hi);_ht=_hi=null;}

// ── Scale phone shell to fill browser window ──────────────────────────────
(function(){
  var W=844,H=366,PAD=32;
  function resize(){
    var safeB=parseInt(getComputedStyle(document.body).paddingBottom)||0;
    var scale=Math.min((window.innerWidth-PAD)/W,(window.innerHeight-PAD-safeB)/H);
    var screen=document.getElementById('phone-screen');
    var wrap=document.getElementById('screen-wrap');
    var shell=document.getElementById('phone-shell');
    screen.style.transform='scale('+scale+')';
    wrap.style.width=(W*scale)+'px';
    wrap.style.height=(H*scale)+'px';
    wrap.style.borderRadius=Math.round(36*scale)+'px';
    screen.style.borderRadius=Math.round(36*scale)+'px';
    shell.style.borderRadius=Math.round(46*scale)+'px';
  }
  window.addEventListener('resize',resize);
  resize();
})();
</script>
  </div><!-- /phone-screen -->
  </div><!-- /screen-wrap -->
</div><!-- /phone-shell -->
</body>
</html>
"""