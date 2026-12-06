# BaseLink USB Serial Protocol

Reference: `BaseLink.ino::handleLine()`, `params.cpp`, and `autotune.h`.

## Transport

- USB `Serial`, **460800 baud**, 8N1.
- Newline-terminated text. The parser accepts LF or CR as a terminator.
- Receive buffer: 96 bytes, including the final null terminator. Keep commands within 95 characters.
- Use the uppercase command forms below. Parameter keys and auto-tune routine names are case-insensitive.
- There is no `$` prefix, Bluetooth serial command service, or ESP-NOW receive path.

The current [Radxa console](../../software/radxa/console/README.md) uses 460800 baud. The legacy desktop GUI and older Radxa brain still open at 115200; those host settings must be changed before they can communicate with this firmware.

## Unsolicited streams

| Record | Default rate | Meaning |
| :--- | :--- | :--- |
| `O` | 50 Hz | Encoder odometry and IMU orientation; emitted in both states |
| `D` | Nominal 50 Hz | Controller and terrain debug; enabled at boot, toggled by `L` |
| `HM` | 10 Hz | Hub currents, raw RPM, idle temperatures, faults and link/mode state |
| `SR` | Up to 20 Hz | Self-uprighting phase, abort reason and attempt diagnostics |
| `[TAG] ...` | On events | Boot, state, gamepad, driver, and tuning logs |
| `A,...` | During auto-tune | Progress, completion, abort, or status |

### Odometry

```text
O,ms,encL,encR,pitchDeg,yawDeg,gxDps,gyDps,gzDps
```

`encL` and `encR` are signed 64-bit counts from the unwrapped M0601 absolute
position, converted to 4096 counts/revolution and per-wheel forward signs.
`ENCSGN` is fixed at +1. Pitch is filtered `imu.getPitch()`, before balance
trim/sign correction. Yaw is tilt-compensated compass heading in degrees; it is
not suitable for mapping next to the BLDC hubs.

`gxDps`, `gyDps`, `gzDps` (added for lidar SLAM) are the ISM6HG256X sensor-frame
angular rates in degrees/s after the boot zero-rate bias calibration. They are
not remapped to robot axes; the host bridge detects which axis is vertical.
They are appended, so parsers must accept six or more fields.

### Hub feedback (v4)

```text
HM,ms,iCmdL,iCmdR,iMeasL,iMeasR,rpmL,rpmR,tempL,tempR,faultL,faultR,saturated,linkOk,modeOk
```

Commands are robot-forward amps; measured currents and RPM retain motor-wire
signs. `RPMSGN=-1` maps raw RPM to position direction; `LDIR`/`RDIR` then map
to robot forward. Temperatures are last idle-query values (-1 until known);
there are no temperature queries during armed DRIVE polling. Faults are bit
masks. Link/mode and saturation fields are booleans. The host stores these in
`telemetry.hub`, separate from the append-compatible `D` record.

### Self-uprighting experiment (4.3.0)

```text
SR,ms,phase,reason,attempt,elapsedS,pitchDeg,rateDps,recoveryAmps,vL,vR,travelL,travelR,minPitch,robotState
```

`PR,SELFRIGHT,1` announces support. Phases: 0 idle, 1 settle, 2 lift,
3 capture, 4 handoff to balance, 5 aborted. Reasons and limits are documented in
[self-uprighting](../../docs/SELF_UPRIGHTING.md). Results remain visible after the
attempt; current/elapsed/travel are recovery values, HM remains actual motor data.
`robotState` is live: 0 idle, 1 balancing, 2 self-uprighting. It updates host motion
interlocks even when D debug has been disabled; the retained phase is not a live
motor-active flag.

On this branch the legacy D `bal` flag is **motor-active** (balance OR recovery),
so existing host firmware/deployment/calibration interlocks also block recovery.
The host additionally exposes `telemetry.self_righting`, `control_mode` and
`self_righting_status`; the app labels the mode SELF-UPRIGHTING. This flag does
not grant autonomy: native navigation remains available only in STATE_BALANCING.

Only a fresh **local gamepad START** can initiate recovery. Serial E retains normal
balance arming, and remote start is not exposed. During recovery, only stop,
read-only diagnostics, host heartbeat/drive input and camera/payload commands are
accepted; changing drive inputs aborts. SELECT/X aborts immediately.

### Debug

```text
D,ms,pitchF,rateF,uOut,velF,ex,vCmdSteps,steerSteps,satV,satA,loopMaxUs,speedHi,balancing,cmdFwd,cmdSteer,accelMag,rough,soften,terrainState,drops,fpRisk,fpPred,fpFlags,driveReq,driveRef,driveEff,balScale,wheelL,wheelR,acEnabled,acState,acPolicy,acBlend,acError,acBias,acFollow,acFlags,clZ,clEx,clRef,fpHazard,clRecover,acStable
```

| Field | Units / meaning |
| :--- | :--- |
| `ms` | Milliseconds since boot |
| `pitchF`, `rateF` | Forward-positive degrees and degrees/s |
| `uOut`, `velF` | Acceleration in m/s², filtered velocity in m/s |
| `ex` | Normal reference error, or climb reference error once blend ≥0.5, metres; use `clEx` for unambiguous climb state |
| `vCmdSteps`, `steerSteps` | Common and allocated differential rates, encoder counts/s in v4 |
| `satV`, `satA` | Virtual velocity tracking/user-limit intervention and acceleration clamp flags |
| `loopMaxUs` | Largest measured loop interval since the previous debug record |
| `speedHi`, `balancing` | HIGH-speed flag and balance-state flag, 0 or 1 |
| `cmdFwd`, `cmdSteer` | Inputs after authority selection and gesture playback |
| `accelMag` | Acceleration magnitude in g |
| `rough`, `soften` | Roughness estimate and pitch-gain multiplier |
| `terrainState` | 0 flat, 1 rough, 2 airborne, 3 landing |
| `drops` | Confirmed airborne events since boot |
| `fpRisk` | Recovery risk, 0–1; attenuates operator tracking and yaw |
| `fpPred` | Maximum of current and 120 ms projected absolute tilt, degrees |
| `fpFlags` | Bit mask: shaping 1, reversal 2, recovery 4, speed margin 8, airborne 16, yaw limited 32 |
| `driveReq`, `driveRef`, `driveEff` | Requested, shaped operator, and effective recovery velocity references, m/s |
| `balScale` | Actually selected attitude-feedback multiplier, 1 during manoeuvre/recovery |
| `wheelL`, `wheelR` | Allocated wheel step-rate targets before integer conversion; zeroed on disable |
| `acEnabled` | Runtime automatic detection enabled, 0/1; manual policy can override it |
| `acState` | 0 NORMAL, 1 SUSPECT, 2 CLIMB, 3 LIMITED, 4 MANUAL, 5 DISABLED |
| `acPolicy` | 0 automatic, 1 forced normal, 2 forced climb, 3 forced stiff |
| `acBlend` | Actual climb-controller blend, 0–1; 0.75 s handover |
| `acError`, `acBias`, `acFollow` | Filtered reference/velocity error (m/s), pitch-baseline bias (deg), maximum per-wheel following mismatch (m/s) |
| `acFlags` | Intent 1, tracking error 2, pitch bias 4, dynamic inhibit 8, actuator mismatch 16, no progress 32, manual override 64, transition 128 |
| `clZ`, `clEx`, `clRef` | Actual climb integral (m·s), position error (m), shaped climb reference (m/s) |
| `fpHazard` | Immediate fall/speed-margin severity, excluding the mild recovery latch |
| `clRecover` | Climb reference/integral bleed factor, zero for mild latched recovery |
| `acStable` | Steady-request confirmation time, seconds |

The nine fall-prevention fields are appended in local revision 3.9.0; hosts accept
shorter records from older firmware. These targets are not measurements of actual
measured motor rates. When idle, controller/reference fields retain the last
balancing evaluation, except the explicit wheel targets are zeroed on disable.
`soften` remains the terrain proposal; `balScale` reports the selected multiplier.
See [fall prevention](../../docs/diagnostics/fall-prevention.md).
Revision 3.10.0 appends 14 automatic-climb fields. During partial controller
handover, `acBlend` is required to interpret the mixed control law. `clZ` is
recorded controller state; do not reconstruct it from a pure-climb equation
while blend is below 1. `balScale` reports normal-branch feedback blending;
the climb branch uses its full C3/C4 gains. See [auto climb](../../docs/diagnostics/auto-climb.md).

The post-3.10 schema included in 3.20.0 appends ten more fields after `acStable` (53 total):
`acKind,acExit,acExitBlock,acCooldown,dsLimit,dsExcess,dsScale,dsActive,dsGoal,acOverspeed`.
`acKind` is 0 none, 1 uphill/deficit, 2 downhill/braking. State codes additionally
include 6 DOWNCLIMB, 7 EXITING and 8 COOLDOWN. `acExit` is evidence/probe time
in seconds. Exit-block bits are load 1, following 2, dynamics 4, dwell/blend 8,
no clear cue 16. `dsLimit`, `dsExcess`, `dsGoal`, `acOverspeed` are m/s;
`dsScale` is reference scale 0–1 and `dsActive` is a boolean. Extra `acFlags`
bits: descent cue 256, exit evidence 512, re-entry hold 1024, overspeed 2048.
`PR,AUTODESCENT,1` announces this capability. Speed limits govern references;
actual wheel motion remains available for balance recovery.

Parse comma-separated fields. Do not use the legacy tab-separated PID telemetry layout.

## Parameter commands

| Command | Reply | Action |
| :--- | :--- | :--- |
| `P?` | `P#,n`, parameter rows, derived rows, `P.` | Dump all settings |
| `P,key,value` | `P!,key,value` or `PE,reason` | Set one parameter within its bounds |
| `PS` | `PS!,saved` | Save the current parameter store to NVS |
| `PL` | `PL!,loaded from NVS` or `PL!,no NVS, using defaults` | Load NVS when present |
| `PD` | `PD!,defaults restored (not saved)` | Restore compiled defaults in RAM |

Other hardware/log records can appear before a parameter-command reply.

```text
P#,n
P,key,value,min,max,group,description
PR,STEPSM,value
PR,COUNTSM,value
PR,VMAX,value
PR,AMAX,value
PR,VNOLOAD,value
PR,HUBMOTOR,1
PR,HUBSCHEMA,4
PR,TOFGUARD,1
PR,BOOTGATE,1
PR,STARTUPACK,1
PR,FALLPREVENT,1
PR,AUTOCLIMB,1
PR,FLASHLOCK,1
P.
```

Split a parameter row at its first six commas; descriptions may contain commas. Derived fields are read-only. Changes to `WHEELR`, `MAXSPD`, or `MAXACC` recompute the conversion and limit chain.

| Group | Parameters |
| :--- | :--- |
| BALANCE | 15 |
| MOTOR | 22 |
| DRIVE | 17 |
| YAW | 10 |
| SAFETY | 6 |
| IMU | 14 |
| CLIMB | 8 |
| LED | 3 |
| PAYLOAD | 17 |
| TERRAIN | 8 |
| SELFRIGHT (4.3.0 branch) | 9 |
| **Total (4.3.0 branch)** | **129** |

`params.h` is the complete key/bounds reference. The current Radxa console builds parameter rows from this metadata. It has tabs for nine parameter groups; TERRAIN parameters are exposed by the API but do not yet have a tab. The legacy desktop GUI does not implement this protocol.

The [Android app](../../software/android/README.md) receives parameters through the console API and derives its group list dynamically, including TERRAIN.

Parameter writes reject unknown keys, malformed numeric text and out-of-range
values. `ISGN`/`RPMSGN` are fixed at -1; `ENCSGN` is fixed at +1. Direction
signs must be exactly ±1 and drive/source selectors exactly 0 or 1. NVS
save/load/default operations and mode/direction/radius/source changes require
stopped motors. `P?` is nonblocking, one row per cycle; records can interleave
with telemetry and repeated requests do not restart an unfinished dump.
`TORCH_MAX_PCT` remains a compile-time cap. See [v4 defaults](../../docs/BLDC_V4.md).

In 4.0.1, `MAXSPD=0` and `PR,VMAX,0` explicitly mean uncapped. `VNOLOAD` is
informational, based on `FREERPM` or the supply/Kv estimate. A positive MAXSPD
sets a user-selected ceiling; it is not silently reduced to the estimate.
`AT,stall` records FREERPM without installing a MAXSPD limit.

## Startup hold and Radxa acknowledgement

With `BOOTWAIT=1`, firmware leaves motors disabled and postpones IMU, driver,
gamepad, payload and LED startup until `BR,1`. `P?` works during the hold so the
host can discover `BOOTGATE`/`STARTUPACK` and send that acknowledgement without
depending on sensor telemetry. `BR!,1` acknowledges host readiness, not arming.

Startup status lines are `BS,WAIT_HOST`, `BS,INITIALIZING`, `BS,CALIBRATING`,
`BS,READY` and `BS,ERROR`. Only BR, read-only P? and stop X are handled before
startup completes; other commands are not queued for later execution.
After READY, local START or serial E is still required to arm. `BR,0` revokes
host readiness and stops an active controller. Saved `BOOTWAIT=0` is an explicit
standalone startup bypass; initialization must still complete before arming.

See [boot coordination](../../scripts/radxa/BOOT_COORDINATION.md).

### Firmware maintenance lock (included in 3.20.0)

`FU,1` requests an arming/raw-diagnostic lock and replies `FU!,1`. An active or
pending arm replies `FU?,BUSY` without stopping balance. `FU,0` replies `FU!,0`
and releases the lock without requesting arm. It also works during startup and
with BOOTWAIT disabled. These are internal bridge/worker commands, not remote
tuner commands. See [app reflashing](../../docs/FIRMWARE_REFLASH.md).

## Drive, state, and expression commands

| Command | Action |
| :--- | :--- |
| `V,fwd,steer,en` | Update host drive input and timestamp; fwd/steer clamped to -1 through 1 |
| `E` | Request arming when upright |
| `X` | Stop balancing |
| `C` | Stop balancing and run blocking gyro-bias calibration |
| `R` | Reset controller dynamics and gestures; retains runtime auto/manual policy; does not disarm |
| `S` | Print gains, state, speed/hold mode, and payload status |
| `L` | Toggle periodic debug records |
| `?` | Print command help |
| `G,yes` / `G,no` / `G,spin` / `G,dance` | Start a gesture while balancing and outside climb mode |
| `G,stop` | Stop gesture playback |
| `H,0` / `H,1` / `H,2` | Force normal / stiff hold / climb; manual policy persists across disarm/rearm |
| `H,3` / `AC,1` | Enable automatic climb and release manual override |
| `AC,0` | Disable automatic climb and select normal; gain transition is blended |
| `A,value` | Heading look offset, clamped to -1 through 1 |
| `F` | Toggle torch |
| `N` | Center camera servos |
| `B=value` | Set torch brightness preset, clamped to runtime minimum and compile-time cap |
| `P=value` | Set requested pan angle |
| `Z=value` | Set requested zoom angle |

Fresh `V` messages override gamepad drive regardless of `en` before a navigation
session. Once a navigation token has been issued, its cancellation latches gamepad
priority until a new explicit navigation grant or controller reset. The enable
field only triggers a balancing stop on a 1-to-0 transition. It never arms. A first
`V,0,0,0` is therefore not an unconditional stop.

### Supervised navigation lease (3.20.0)

`PR,NAVIGATION,1` advertises support. These internal host commands cannot arm:

- `AN,<nonzero-token>,1`: grant only while balancing, with the drive sticks neutral
  and attitude stable. Replies `AN!,<token>` or `AN?,<token>`. A cancelled token
  cannot be reused. Since 5.2.0 the gamepad does not have to be connected.
- `AU,<token>,<sequence>,<forward-m/s>,<yaw-rad/s>`: finite values, monotonically
  increasing sequence (32-bit wrap supported). Speed is clamped to ±`DRIVEV`
  (reverse allowed) and yaw to the `MAXSTR` wheel-speed limit. Lidar missions plan at
  most ±0.85 rad/s. Commands expire after 500 ms.
- `AN,<token>,0`: release that lease without disarming. Local drive-stick input,
  disarm, unsafe attitude and timeout also revoke it; stale commands cannot restore
  authority. SELECT remains an immediate motor stop. Since 5.2.0 a gamepad that
  drops out no longer revokes the lease (before, it ended a mission mid-drive).

Separate 10 Hz feedback leaves the 53-field debug schema unchanged:
`NR,<ms>,<token>,<state>,<sequence>,<command-age-ms>,<pad-connected>,<asleep>,<manual-idle-ms>,<boost-percent>`.
`<boost-percent>` (5.5.0) was the gamepad's RT pull for the autopilot speed boost.
5.6.0 retired the boost (RT became the manual throttle); the field stays for
protocol stability and always reads 0.
The last field is new in 5.3.0: milliseconds since the operator last drove (a drive
stick past the takeover threshold, a gesture or a mode button), capped at 3600000,
which is also what it reads before any manual input. After a takeover (state 3) the
host waits for this to pass 1500 before it asks for the lease again.
The last field was always 0 before 4.7.7; it is now 1 while the controller is powered down (`SL,1`).
States: 0 off, 1 granted, 2 driving, 3 takeover, 4 timeout, 5 stopped, 6 disabled.
Camera/torch/payload position and controls do not gate or revoke navigation.
ToF is advisory for routes: the optional manual-drive guard does not cap a granted
navigation reference. Native turns use physical yaw units without the gamepad deadband. See
[route autopilot](../../docs/ROUTE_AUTOPILOT.md) for host supervision policy.

### Lidar safety bubble (4.6.0)

`PR,BUBBLE,1` advertises support. `BG,<en 0|1>,<forward-cap m/s>,<reverse-cap m/s>`
(caps 0–3) limits the drive reference of every source: gamepad, gestures, host `V`
and a granted navigation lease, in both directions, including auto-climb. The Radxa
computes the caps from each lidar scan and the measured body footprint, and sends them
at 10 Hz. An enabled bubble fails closed: without a fresh `BG` for 500 ms both caps
are 0 and the robot holds position while balancing. Steering and balance recovery are
never limited. `BG,0,0,0` releases it. Accepted during self-uprighting. See
[autonomy](../../docs/AUTONOMY.md).

5.6.0 (`PR,BUBBLE,3`): `BG` accepts an optional 6th field, the corridor-centering
bias (-1..1, + = more room to the robot's LEFT), computed by the host from the
bubble's 24-heading clearances. While the operator drives forward by hand with
the stick centred, the controller walks the heading-hold target toward the
corridor centre at up to `ASSTDEG` deg/s (default 8; 0 disables). Any stick
input, a granted navigation lease, a disabled bubble or a stale `BG` stops the
walk immediately. A 5-field `BG` (older host) is still accepted, bias 0.

### Gamepad re-pair (4.7.6, reworked in 4.7.7)

`BT,RESTART` (5.4.0, `PR,PADRESTART,1`, stopped motors only) restarts the controller to
bring a stuck Bluetooth stack back. Pairings, parameters and calibration are kept. The
host's doctor sends it when the stack refuses connections (`Failed to set device
information client`) or the firmware reports `[PAD] DEAD LINK`, and the robot is idle.

`PK,<GO|PAUSE|END|ROAM>` (5.4.0, `PR,PADKEYS,1`, controller to host) reports the gamepad's
A / B / X / Y. The host's autopilot acts on them; the keys move nothing by themselves and
are not a takeover. 5.6.0: the LT-shift gesture chords are gone (LT is the brake); the
face buttons are always autopilot keys. `G,<name>` on serial still plays gestures.

### Driving controls (5.6.0, `PR,INPUTPROFILE,3`)

Car-style: RT analog accelerates, LT analog decelerates/reverses (net = RT - LT,
each deadzoned by `PADDZ` and shaped by `EXPODRV`); the LEFT stick X steers
(deadzone `STICKDZ`, expo `EXPOSTR`, default 0.55). Left stick Y is unused. Full
trigger and full stick deflection keep full authority: nothing in the shaping
caps top speed or top yaw rate. `STRVEL` (default 0.5) tapers MANUAL steering
authority with measured speed: at full drive speed only (1 - STRVEL) of the
differential remains; navigation-lease yaw is a physical rate and is not scaled.
Pulling a trigger during a mission is a takeover, same as the stick.

`TL,<0|1>,<percent>` (5.4.0, `PR,TORCHSET,1`) sets the flashlight explicitly, for the
host's automatic light. Same clamp and the same 90 % hard cap as every other path; forced
off while powered down.

`BT,FORGET` (stopped motors only) clears every gamepad pairing. With `PR,PADREPAIR,2`
(4.7.8) the controller erases the NVS namespaces `BTstack` (link keys, BLE bonds, BLE
root keys) and `bp32` (Bluepad32 settings), logs
`[PAD] Gamepad pairings cleared (BTstack erased, bp32 erased)` and restarts about 0.3 s
later so BTstack and Bluepad32 reload from the empty storage. Both namespaces already
exist, so no new namespace is created (4.7.7 tried to create a marker namespace and the
request was refused, so re-pair failed). This is the Bluetooth
part of a full flash erase; parameters, PHY calibration and Wi-Fi data are kept. Then
hold HOME + A on the EVOFOX One S (Android mode; it reports as `Android`). With
`PR,PADREPAIR,1` (4.7.6) keys were deleted at runtime, which left Bluepad32 4.1's BLE
state inconsistent with this pad and pairing failed.

### Power-down (4.7.7)

`PR,SLEEP,1` advertises support. `SL,1` (stopped motors only) powers the controller
down: arming is refused (START, `E`, self-uprighting), the LED ring shows only one
faint breathing front LED, the blue LED breathes slowly and dimly, the camera servos
release, the torch is off, and the gamepad is disconnected with new Bluetooth
connections refused (any input from a reconnecting bonded pad is ignored). `SL,0`
wakes it. Both reply `SL!,<0|1>`. The state is not stored: the controller always boots
awake, and the console re-sends `SL,1` while its power-down mode is active.

## Legacy tuning forms

`K1=value` through `K5=value` and `T=value` write the gain/trim fields directly. They bypass parameter bounds but share the same storage saved by `PS`. Prefer `P,K1,value` and `P,TRIM,value`.

`M=value` writes driver current directly without updating `P.motorMa`, bounds checking, or persistence. Use `P,CURRENT,value` for a parameter-store update.

`P=value` controls camera pan. It does not set a balance proportional gain. `I=value`, `D=value`, `$KP=...`, and keyboard `#` drive commands are not current balance commands.

## Auto-tune commands

| Command | Behavior |
| :--- | :--- |
| `AT,wobble` | Measure pitch RMS and reduce K3/K4 in bounded iterations; requires balancing |
| `AT,trim` | Average corrected pitch and adjust TRIM; requires balancing |
| `AT,radius` | Begin a wheel-radius measurement |
| `AT,done` | Intended radius completion; currently blocked by the busy guard during a radius run |
| `AT,stall` | Ramp raw wheel speed from idle and compare measured velocity |
| `AT,stop` | Abort the active routine and restore its saved gain/trim/speed values |
| `AT,?` | Report routine and step |

Routines time out after 45 seconds and do not save to NVS. Use `PS` to save a reviewed result. Wobble and trim abort when balancing stops or drive input exceeds 0.05. Radius and stall have different stop conditions.

Stall tuning drives motors while the balance state is idle. `X` and SELECT do not cancel it in the current code; `AT,stop` is its implemented abort command. See the [tuning guide](../../docs/BaseLink/Config_and_Tuning_Guide.md) for the remaining implementation limits.
