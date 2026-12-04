package com.example.hexapodcontroller

import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbManager
import com.hoho.android.usbserial.driver.CdcAcmSerialDriver
import com.hoho.android.usbserial.driver.UsbSerialPort

class MaestroDriver {

    private var port: UsbSerialPort? = null

    val isConnected: Boolean get() = port != null

    fun open(manager: UsbManager, device: UsbDevice): Boolean {
        return try {
            val driver = CdcAcmSerialDriver(device)
            val connection = manager.openDevice(device) ?: return false
            val p = driver.ports[0]
            p.open(connection)
            p.setParameters(9600, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
            port = p
            true
        } catch (e: Exception) {
            port = null
            false
        }
    }

    fun setTarget(channel: Int, pulseUs: Int) {
        val q  = pulseUs * 4
        val lo = (q and 0x7F).toByte()
        val hi = ((q shr 7) and 0x7F).toByte()
        write(byteArrayOf(0x84.toByte(), (channel and 0x1F).toByte(), lo, hi))
    }

    fun disableChannel(channel: Int) {
        write(byteArrayOf(0x84.toByte(), (channel and 0x1F).toByte(), 0, 0))
    }

    fun getPositionUs(channel: Int): Int? {
        return try {
            port?.purgeHwBuffers(false, true)
            write(byteArrayOf(0x90.toByte(), (channel and 0x1F).toByte()))
            val buf = ByteArray(2)
            val n = port?.read(buf, 150) ?: 0
            if (n == 2) ((buf[0].toInt() and 0xFF) or ((buf[1].toInt() and 0xFF) shl 8)) / 4
            else null
        } catch (e: Exception) { null }
    }

    fun close() {
        try { port?.close() } catch (_: Exception) {}
        port = null
    }

    private fun write(data: ByteArray) {
        try { port?.write(data, 100) } catch (_: Exception) {}
    }
}
