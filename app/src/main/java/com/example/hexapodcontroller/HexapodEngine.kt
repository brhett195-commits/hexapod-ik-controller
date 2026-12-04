package com.example.hexapodcontroller

import kotlin.math.*

class HexapodEngine(private val driver: MaestroDriver) {

    // ── Robot geometry (mm) ──────────────────────────────────────────────────
    companion object {
        const val COXA  = 50.8
        const val FEMUR = 109.2
        const val TIBIA = 190.5

        val DEFAULT_X = 0.0
        val DEFAULT_Y = -TIBIA
        val DEFAULT_Z = COXA + FEMUR

        // Leg mount angles: legs 0/2/4 are at ±35°/90°/145°
        val S35  = sin(Math.toRadians(35.0))
        val C35  = cos(Math.toRadians(35.0))
        val C145 = cos(Math.toRadians(145.0))

        val RIGHT_LEGS    = setOf(3, 4, 5)
        val ACTIVE_LEGS   = (0..5).toList()
        val ACTIVE_CHANNELS: Set<Int> = buildSet { for (leg in ACTIVE_LEGS) for (j in 0..2) add(leg * 3 + j) }

        const val MAX_PULSE_STEP = 480
        const val SMOOTH_ALPHA   = 0.92
        const val RAMP_SECONDS   = 0.6

        // Gait definitions — index 0=Tripod, 1=Ripple, 2=Wave, 3=Triple, 4=Spider, 5=Triple-bwd (internal)
        // Phase offset per leg [FL,ML,BL,FR,MR,BR]: (elapsed + offset) % 1.0 = local phase
        val GAIT_PHASE_OFFSETS = arrayOf(
            doubleArrayOf(0.0,   0.5,      0.0,      0.5,      0.0,      0.5    ), // 0 Tripod
            doubleArrayOf(2.0/3, 1.0/3,    0.0,      1.0/3,    0.0,      2.0/3  ), // 1 Ripple
            doubleArrayOf(0.0,   5.0/6,    2.0/3,    0.5,      1.0/3,    1.0/6  ), // 2 Wave
            doubleArrayOf(0.0,   5.0/12,   5.0/6,    0.5,      11.0/12,  1.0/3  ), // 3 Triple fwd
            doubleArrayOf(0.0,   2.0/3,    1.0/3,    0.5,      1.0/6,    5.0/6  ), // 4 Spider
            doubleArrayOf(5.0/6, 5.0/12,   0.0,      1.0/3,    11.0/12,  0.5    )  // 5 Triple bwd (internal)
        )
        // Fraction of cycle each leg spends in swing (air)
        val GAIT_SWING_FRAC = doubleArrayOf(0.5, 1.0/3, 1.0/6, 1.0/3, 5.0/12, 1.0/3)

        // Stabilisation: normalised body-frame (X, Z) for each leg, used to compute
        // the per-leg height offset that levels the body against roll/pitch.
        // X < 0 = left side, X > 0 = right side, Z > 0 = front, Z < 0 = back.
        val LEG_BODY_POS = arrayOf(
            Pair(-S35,  C35),   // 0 FL
            Pair(-1.0,  0.0),   // 1 ML
            Pair(-S35,  C145),  // 2 BL
            Pair( S35,  C35),   // 3 FR
            Pair( 1.0,  0.0),   // 4 MR
            Pair( S35,  C145),  // 5 BR
        )
        const val STAB_GAIN = 80.0   // mm per radian — tune here if over/under corrects
        const val KI_STAB    = 0.13   // integration rate per 10 ms tick
        const val KP_STAB    = 0.40   // proportional kick — immediate response on top of integral
        const val SENSOR_LP  = 0.22   // low-pass alpha for orientation (lower = smoother, less noise)
        const val DEADBAND   = 0.025  // ~1.4° — stop integrating when this close to level
        const val MAX_ACCUM  = 1.5    // clamp prevents windup when legs hit limits
    }

    // ── Servo state ──────────────────────────────────────────────────────────
    val currentPulses   = IntArray(18) { 1500 }
    private val lastSentPulses = IntArray(18) { 1500 }
    private val smoothPulses   = DoubleArray(18) { 1500.0 }

    //               FL     ML    BL    FR     MR     BR
    val coxaTrims  = doubleArrayOf(-12.0,  2.0, -8.0,  4.0,  12.0, -12.0)
    val femurTrims = doubleArrayOf( -5.0, -5.0, -8.0, -7.0, -20.0,  -8.0)
    val tibiaTrims = doubleArrayOf(-10.0,  7.0,  9.0,-13.0,  -4.0,  -4.0)
    // Per-servo scale: set > 1.0 for servos that travel fewer degrees per µs than the others
    val coxaScales  = doubleArrayOf(  1.0,  1.0,  1.0,  1.0,   1.0,   1.0)
    val femurScales = doubleArrayOf(  1.0,  1.0,  1.0,  1.0,   1.0,   1.0)
    val tibiaScales = doubleArrayOf(  1.0,  1.0,  1.0,  1.0,   1.0,   1.0)

    // ── Stabilisation state ──────────────────────────────────────────────────
    @Volatile var stabilizationEnabled = false
    @Volatile var stabRoll  = 0f
    @Volatile var stabPitch = 0f
    @Volatile private var accumRoll        = 0.0
    @Volatile private var accumPitch       = 0.0
    @Volatile private var filtRoll         = 0.0
    @Volatile private var filtPitch        = 0.0
    @Volatile private var stabLoopRunning  = false

    fun setStabilization(enabled: Boolean) {
        stabilizationEnabled = enabled
        if (enabled && !stabLoopRunning) launchStabLoop()
    }

    private fun launchStabLoop() {
        if (stabLoopRunning) return
        filtRoll   = stabRoll.toDouble()
        filtPitch  = stabPitch.toDouble()
        accumRoll  = filtRoll
        accumPitch = filtPitch
        stabLoopRunning = true
        Thread({
            while (stabilizationEnabled) {
                filtRoll  = filtRoll  * (1.0 - SENSOR_LP) + stabRoll  * SENSOR_LP
                filtPitch = filtPitch * (1.0 - SENSOR_LP) + stabPitch * SENSOR_LP
                if (kotlin.math.abs(filtRoll)  > DEADBAND)
                    accumRoll  = (accumRoll  + filtRoll  * KI_STAB).coerceIn(-MAX_ACCUM, MAX_ACCUM)
                if (kotlin.math.abs(filtPitch) > DEADBAND)
                    accumPitch = (accumPitch + filtPitch * KI_STAB).coerceIn(-MAX_ACCUM, MAX_ACCUM)
                if (!gaitRunning) {
                    for (i in 0..5) moveLeg(i, 0.0, gaitBodyH, gaitStance)
                    sendLegs()
                }
                Thread.sleep(10)
            }
            stabLoopRunning = false
        }, "stab-loop").also { it.isDaemon = true }.start()
    }

    private fun stabYOffset(leg: Int): Double {
        val (xNorm, zNorm) = LEG_BODY_POS[leg]
        val roll  = accumRoll  + filtRoll  * KP_STAB
        val pitch = accumPitch + filtPitch * KP_STAB
        return (-roll * xNorm - pitch * zNorm) * STAB_GAIN
    }

    // ── Foot contact (updated by sensor poller thread) ───────────────────────
    @Volatile var footContact = "000000"

    fun updateFootContact(states: String) {
        if (states.length == 6 && states.all { it == '0' || it == '1' }) footContact = states
    }

    // ── Gait state (read by gait thread; written by HTTP handler) ────────────
    @Volatile var gaitRunning = false
    @Volatile var gaitType    = 0      // 0=Tripod, 1=Ripple, 2=Wave
    @Volatile var gaitStance  = 0.0
    @Volatile var gaitStepLen = 60.0
    @Volatile var gaitStepH   = 40.0
    @Volatile var gaitBodyH   = 0.0
    @Volatile var gaitBob     = 0.0
    @Volatile var gaitLift    = 1.5
    @Volatile var bodyShiftX  = 0.0  // mm, right = positive
    @Volatile var bodyShiftZ  = 0.0  // mm, forward = positive
    @Volatile var bodyPitch   = 0.0  // radians, nose-down = positive
    @Volatile var bodyRoll    = 0.0  // radians, right-lean = positive
    @Volatile var gaitSpeed   = 1.0
    @Volatile var gaitDirX    = 0.0
    @Volatile var gaitDirZ    = 1.0
    @Volatile var gaitTurn    = 0.0
    @Volatile var walkTurnBias = 0.0  // constant offset to cancel mechanical drift

    // Gait transition state — interpolated each tick toward the active gait
    private val transOffsets   = doubleArrayOf(0.0, 0.5, 0.0, 0.5, 0.0, 0.5)
    private var transSwingFrac = 0.5

    private var gaitThread: Thread? = null
    private val threadGuard = Any()   // guards gaitThread start/stop only

    // ── Pulse helpers ────────────────────────────────────────────────────────
    private fun angleToPulse(a: Double) = (1500 + (a / 135.0) * 1000).toInt()

    fun sendLegs() {
        for (i in ACTIVE_CHANNELS) {
            smoothPulses[i] += SMOOTH_ALPHA * (currentPulses[i] - smoothPulses[i])
            var target = smoothPulses[i].toInt()
            val delta  = target - lastSentPulses[i]
            if (abs(delta) > MAX_PULSE_STEP)
                target = lastSentPulses[i] + if (delta > 0) MAX_PULSE_STEP else -MAX_PULSE_STEP
            lastSentPulses[i] = target
            driver.setTarget(i, target)
        }
    }

    fun sendLegOnly(leg: Int) {
        if (leg !in ACTIVE_LEGS) return
        val b = leg * 3
        for (i in 0..2) {
            val ch = b + i
            var target = currentPulses[ch]
            val delta  = target - lastSentPulses[ch]
            if (abs(delta) > MAX_PULSE_STEP)
                target = lastSentPulses[ch] + if (delta > 0) MAX_PULSE_STEP else -MAX_PULSE_STEP
            lastSentPulses[ch] = target
            driver.setTarget(ch, target)
        }
    }

    private fun setLegPulses(leg: Int, coxa: Double, femur: Double, tibia: Double) {
        val b = leg * 3
        currentPulses[b]   = angleToPulse(coxa  * coxaScales[leg]  + coxaTrims[leg])
        currentPulses[b+1] = angleToPulse(femur * femurScales[leg] + femurTrims[leg])
        currentPulses[b+2] = angleToPulse(tibia * tibiaScales[leg] + tibiaTrims[leg])
    }

    fun disableAll() {
        for (ch in ACTIVE_CHANNELS) driver.disableChannel(ch)
    }

    // ── Inverse kinematics ───────────────────────────────────────────────────
    private fun solveIK(fx: Double, fy: Double, fz: Double): Triple<Double, Double, Double>? {
        val coxaDeg = Math.toDegrees(atan2(fx, fz))
        val horiz   = sqrt(fx * fx + fz * fz)
        val dx      = horiz - COXA
        val L       = sqrt(dx * dx + fy * fy)
        if (L > FEMUR + TIBIA || L < abs(FEMUR - TIBIA)) return null
        val a1  = atan2(fy, dx)
        val ca2 = (FEMUR * FEMUR + L * L - TIBIA * TIBIA) / (2 * FEMUR * L)
        val a2  = acos(ca2.coerceIn(-1.0, 1.0))
        val femurDeg = Math.toDegrees(a1 + a2)
        val ck = (FEMUR * FEMUR + TIBIA * TIBIA - L * L) / (2 * FEMUR * TIBIA)
        val tibiaDeg = 90.0 - Math.toDegrees(acos(ck.coerceIn(-1.0, 1.0)))
        if (maxOf(abs(coxaDeg), abs(femurDeg), abs(tibiaDeg)) > 135) return null
        return Triple(coxaDeg, femurDeg, tibiaDeg)
    }

    fun moveLeg(leg: Int, x: Double, y: Double, z: Double) {
        val mx    = if (leg in RIGHT_LEGS) -x else x
        val stabY = if (stabilizationEnabled) stabYOffset(leg) else 0.0
        val (xn, zn) = LEG_BODY_POS[leg]
        val bx = bodyShiftX; val bz = bodyShiftZ
        val xOff = -bx * zn + bz * xn
        val zOff = -bx * xn - bz * zn
        val yOff = DEFAULT_Z * (zn * sin(bodyPitch) - xn * sin(bodyRoll))
        val r = solveIK(DEFAULT_X + mx + xOff, DEFAULT_Y + y + stabY + yOff, DEFAULT_Z + z + zOff) ?: return
        setLegPulses(leg, r.first, r.second, r.third)
    }

    // ── Gait trajectory ──────────────────────────────────────────────────────
    private fun ease(t: Double) = 0.5 - 0.5 * cos(t * PI)

    private fun trajectory(phase: Double, stepLen: Double, stepH: Double, bodyH: Double, swingFrac: Double = 0.5): Pair<Double, Double> {
        val absMax    = TIBIA - 10.0
        val safeStepH = minOf(stepH, (bodyH + 160.0).coerceIn(5.0, 250.0))
        return if (phase < swingFrac) {
            val t      = phase / swingFrac
            val x      = -stepLen / 2 + stepLen * ease(t)
            val swingY = bodyH + safeStepH * sin(PI * t).pow(gaitLift)
            Pair(x, minOf(swingY, absMax))
        } else {
            val t = (phase - swingFrac) / (1.0 - swingFrac)
            val x = stepLen / 2 - stepLen * t
            Pair(x, minOf(bodyH, absMax))
        }
    }

    // ── Gait control ─────────────────────────────────────────────────────────
    fun startGait() {
        gaitRunning = true
        synchronized(threadGuard) {
            if (gaitThread?.isAlive != true) {
                gaitThread = Thread(::gaitLoop, "gait-loop")
                    .also { it.isDaemon = true; it.start() }
            }
        }
    }

    fun stopGait() {
        gaitRunning = false
    }

    fun setDirection(dx: Double, dz: Double, turn: Double, on: Boolean?) {
        gaitDirX  = dx
        gaitDirZ  = dz
        gaitTurn  = turn
        when (on) {
            true  -> startGait()
            false -> stopGait()
            null  -> {}
        }
    }

    fun homePosition() {
        for (i in 0..5) moveLeg(i, 0.0, gaitBodyH, gaitStance)
        sendLegs()
    }

    @Volatile var calModeActive = false

    // Moves one leg to the cal pose position with current trims applied — called when
    // the user taps +/- on a trim while in cal mode so they can see the effect live.
    fun applyCalPoseLeg(leg: Int) {
        val b = leg * 3
        currentPulses[b]   = angleToPulse(  0.0 * coxaScales[leg]  + coxaTrims[leg])
        currentPulses[b+1] = angleToPulse( 90.0 * femurScales[leg] + femurTrims[leg])
        currentPulses[b+2] = angleToPulse(-90.0 * tibiaScales[leg] + tibiaTrims[leg])
        sendLegOnly(leg)
    }

    fun moveToCal() {
        if (gaitRunning) return
        calModeActive = true
        Thread({
            val target = IntArray(18)
            for (leg in 0..5) {
                val b = leg * 3
                target[b]   = angleToPulse(  0.0 * coxaScales[leg]  + coxaTrims[leg])
                target[b+1] = angleToPulse( 90.0 * femurScales[leg] + femurTrims[leg])
                target[b+2] = angleToPulse(-90.0 * tibiaScales[leg] + tibiaTrims[leg])
            }
            val start = currentPulses.copyOf()
            for (step in 1..130) {           // 130 × 20 ms — extra 30 steps for smoothing to catch up
                val t = minOf(step / 100.0, 1.0)
                for (ch in ACTIVE_CHANNELS) {
                    currentPulses[ch] = (start[ch] + (target[ch] - start[ch]) * t).toInt()
                }
                sendLegs()
                Thread.sleep(20)
            }
        }, "cal-pose").also { it.isDaemon = true }.start()
    }

    fun getLegAngles(): Array<Triple<Double, Double, Double>> {
        return Array(6) { leg ->
            val b = leg * 3
            Triple(
                (currentPulses[b]   - 1500) / 1000.0 * 135 - coxaTrims[leg],
                (currentPulses[b+1] - 1500) / 1000.0 * 135,
                (currentPulses[b+2] - 1500) / 1000.0 * 135
            )
        }
    }

    // ── Gait loop (runs in daemon thread) ────────────────────────────────────
    private fun gaitLoop() {
        var elapsed      = 0.0
        var realElapsed  = 0.0
        var prevMs       = System.currentTimeMillis()
        var stopDecay    = 1.0   // fades to 0 when stopping; resets to 1 on resume

        for (i in ACTIVE_CHANNELS) smoothPulses[i] = lastSentPulses[i].toDouble()

        while (true) {
            val running = gaitRunning
            val speed   = gaitSpeed
            val slen    = gaitStepLen
            val sh      = gaitStepH
            val bh      = gaitBodyH
            val stance  = gaitStance
            val dx      = gaitDirX
            val dz      = gaitDirZ
            val turn    = gaitTurn + walkTurnBias
            val type    = gaitType.coerceIn(0, 4)

            val nowMs = System.currentTimeMillis()
            val dt    = minOf((nowMs - prevMs) / 1000.0, 0.05)
            prevMs    = nowMs
            elapsed     += dt * speed
            realElapsed += dt

            if (!running) {
                stopDecay *= 0.55   // ~8 ticks (160 ms) to reach < 1%
                if (stopDecay < 0.01) break
            } else {
                stopDecay = 1.0
            }

            val ramp          = minOf(realElapsed / RAMP_SECONDS, 1.0)
            val effectiveSlen = slen * ramp * stopDecay
            val effectiveType = if (type == 3 && dz < -0.1 && abs(dx) < abs(dz)) 5 else type
            val targetSwingFrac = GAIT_SWING_FRAC[effectiveType]
            val targetOffsets   = GAIT_PHASE_OFFSETS[effectiveType]

            // Smoothly interpolate phase offsets and swing fraction toward target gait
            for (i in 0..5) {
                var d = (targetOffsets[i] - transOffsets[i]) % 1.0
                if (d > 0.5) d -= 1.0 else if (d < -0.5) d += 1.0
                transOffsets[i] = (transOffsets[i] + d * 0.06 + 1.0) % 1.0
            }
            transSwingFrac += (targetSwingFrac - transSwingFrac) * 0.06

            // Per-leg x/z factors derived from mounting angles and current direction.
            // xF[leg] * d = lateral swing displacement; zF[leg] * d = forward stance contribution.
            val xF = doubleArrayOf(
                 dx * C35 + dz * S35 + turn,   // 0 FL
                 dz + turn,                      // 1 ML
                -dx * C35 + dz * S35 + turn,   // 2 BL
                 dz * S35 - dx * C35 - turn,   // 3 FR
                 dz - turn,                      // 4 MR
                 dz * S35 + dx * C35 - turn    // 5 BR
            )
            val zF = doubleArrayOf(
                -dx * S35 + dz * C35,   // 0 FL
                -dx,                      // 1 ML
                -dx * S35 + dz * C145,  // 2 BL
                 dx * S35 + dz * C35,   // 3 FR
                 dx,                      // 4 MR
                 dx * S35 + dz * C145   // 5 BR
            )

            var bobOffset = 0.0
            if (gaitBob > 0.0) {
                var sig = 0.0
                for (leg in 0..5) {
                    val ph = (elapsed + transOffsets[leg]) % 1.0
                    if (ph < transSwingFrac) sig += sin(PI * ph / transSwingFrac)
                }
                bobOffset = -gaitBob * sig / (transSwingFrac * 6.0)
            }

            for (leg in 0..5) {
                val phase  = (elapsed + transOffsets[leg]) % 1.0
                val (d, y) = trajectory(phase, effectiveSlen, sh, bh + bobOffset, transSwingFrac)
                moveLeg(leg, d * xF[leg], y, stance + d * zF[leg])
            }

            sendLegs()
            Thread.sleep(20)
        }

        // Return to neutral — run several frames so servo smoothing fully settles
        val bh     = gaitBodyH
        val stance = gaitStance
        for (i in 0..5) moveLeg(i, 0.0, bh, stance)
        repeat(12) { sendLegs(); Thread.sleep(20) }

        if (stabilizationEnabled) launchStabLoop()
    }
}
