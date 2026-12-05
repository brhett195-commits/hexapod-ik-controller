# Hexapod IK controller

<p>
  <img src="media/hexapod-patio.gif" width="49%" alt="The hexapod walking across a patio">
  <img src="media/hexapod-grass.gif" width="49%" alt="The hexapod walking on grass">
</p>

The first Android app I wrote for my hexapod (June-July 2026). An Android phone rides on the robot, talks to a
Pololu Maestro servo controller over USB, and does all the walking math itself: inverse kinematics for each leg,
three gaits, and IMU body levelling from the phone's gyro. The phone also hosts a web page, so I can drive it from
my iPhone or laptop on the same Wi-Fi.

I later replaced this with a reinforcement-learning controller ([hexapod-rl-controller](https://github.com/brhett195-commits/hexapod-rl-controller)),
but this one still works and is the fallback.

Build and video: [rhettbrewer.dev](https://rhettbrewer.dev)

## More clips

<p>
  <img src="media/hexapod-balance.gif" width="49%" alt="The hexapod keeping its body level on a tilting cushion">
  <img src="media/hexapod-first-steps.gif" width="49%" alt="The hexapod's first steps, still on a tether cable">
</p>

Left: self-balancing. I tilt the cushion under it and the phone's gyro keeps the body level. Right: its first steps,
still on a tether cable, before the gaits were tuned.

## The control page

<img src="media/controller-app.jpg" width="600" alt="The browser control page: two joysticks, a 3D view of the robot, gait and stabilize buttons">

## Building it

Open the folder in Android Studio (File → Open), connect the Maestro to the phone over USB, and run.
The app shows its address on screen; open it in a browser on the same network.

`Inverse_kinimatics_test.py` is a quick Python check of the leg IK math.

## Hardware
- **Servo controller**: Pololu Maestro (USB, VID 0x1FFB), 18 channels (6 legs × 3 joints)
- **Main servos (25kg)**: DS3225 — 270° travel across 500–2500µs pulse range
- **Replacement servos (35kg)**: DS3235MG (2 units purchased) — ~180° travel across 500–2500µs
  - These have a DIFFERENT angle-per-µs ratio than the DS3225 servos
  - The `femurScales`/`tibiaScales`/`coxaScales` arrays in HexapodEngine compensate for this
  - If a DS3235MG is on a joint, increase that joint's scale (> 1.0) in the calibration panel
- **Raspberry Pi**: runs a sensor server on port 8081 (foot contact) and camera stream on port 8082; accessed as `raspberrypi.local`

## Leg numbering (0-5)
```
  FL(0)   FR(3)
  ML(1)   MR(4)
  BL(2)   BR(5)
```
Mount angles: FL/FR = 35°, ML/MR = 90°, BL/BR = 145°. Right legs (3,4,5) mirror the x-axis in IK.

## Channel mapping
`channel = leg * 3 + joint` where joint: 0=coxa, 1=femur, 2=tibia

## Key files
| File | Purpose |
|------|---------|
| `HexapodEngine.kt` | IK solver, gait loop, stabilisation, servo pulse math |
| `MaestroDriver.kt` | USB serial driver for Pololu Maestro |
| `WebServer.kt` | HTTP/HTTPS server + embedded HTML/JS web UI |
| `MainActivity.kt` | USB connection, trim persistence (SharedPreferences), sensor poller |

## Robot geometry (mm)
- `COXA = 50.8`, `FEMUR = 109.2`, `TIBIA = 190.5`
- Default foot position: `X=0, Y=-TIBIA, Z=COXA+FEMUR`

## Pulse math
```kotlin
angleToPulse(a) = 1500 + (a / 135.0) * 1000   // µs
// 135° IK angle = 1000µs deviation from center
```
Scale is applied before trim: `pulse = angleToPulse(angle * scale + trim)`

## Trim & scale system
All stored in `SharedPreferences("hexapod_trims")`:
- `coxaTrims[6]`, `femurTrims[6]`, `tibiaTrims[6]` — degree offsets (default hardcoded in HexapodEngine)
- `coxaScales[6]`, `femurScales[6]`, `tibiaScales[6]` — range multipliers, default 1.0
- `walkTurnBias` — constant turn offset to cancel mechanical straight-line drift
- Saved via `onTrimsChanged` callback on every trim/scale change; loaded at connect time

Current hardcoded trim defaults:
```
coxaTrims:  FL=-12, ML=2,  BL=-8,  FR=4,  MR=12,  BR=-12
femurTrims: FL=-5,  ML=-5, BL=-8,  FR=-7, MR=-20, BR=-8
tibiaTrims: FL=-10, ML=7,  BL=9,   FR=-13,MR=-4,  BR=-4
```

## Web API endpoints (port 8080 HTTP / 8443 HTTPS)
| Endpoint | Purpose |
|----------|---------|
| `/gait` | Set body height, stance, step length/height, speed |
| `/walk?on=1\|0` | Start/stop gait |
| `/dir?dx=&dz=&turn=&on=` | Set walk direction |
| `/gait-type?t=0\|1\|2` | Tripod / Ripple / Wave |
| `/trim?leg=&coxa=&femur=&tibia=` | Set trim for one leg |
| `/scale?leg=&j=c\|f\|t&v=` | Set scale for one joint (c/f/t) |
| `/trims` | GET all trims + scales as JSON |
| `/stabilize?on=1\|0` | IMU-based body levelling |
| `/cal-pose` | Move all legs to calibration pose (femur up, tibia down) |
| `/cal-mode?on=1\|0` | Enable/disable cal mode (live preview while trimming) |
| `/leg?leg=&x=&y=&z=` | Move single leg to position |
| `/leg-angles` | GET current IK angles for 3D model |
| `/sensors` | GET foot contact state + Pi online status |
| `/sensor-events` | SSE stream for foot contact |
| `/orientation` | GET roll/pitch/yaw from phone IMU |
| `/camera` | Proxy Pi camera MJPEG stream |

## Calibration workflow
1. Open ⚙ in web UI → tap **Cal Pose** (femur vertical up, tibia vertical down)
2. For DS3235MG servos: adjust `×scale` (orange row) for that joint until it matches the other legs visually
3. Adjust trim (degree offset) to fine-tune center position
4. Close panel — values save automatically

## Known issues / history
- DS3235MG (35kg) servos have less angular travel per µs than DS3225 (25kg) — use scale > 1.0 for those joints
- Front/back legs show more foot-path arcing than middle legs when femur/tibia trim is off, because they sweep a larger horizontal distance per stride (135–185mm vs ~163mm for middle legs)
- `walkTurnBias` corrects straight-line drift during gait

## Gait types
- 0 = Tripod (fastest, 3 legs always down)
- 1 = Ripple
- 2 = Wave (slowest, most stable)
