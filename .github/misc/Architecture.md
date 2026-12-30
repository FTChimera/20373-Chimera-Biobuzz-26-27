# Robot Architecture — 20373 RMS Chimera, BIOBUZZ

Current V2 robot, as of `main` 1ad38c6 (2026-12-29). This describes the robot
that exists now, not the early design plan in `Robot.md` (that file predates
the build: it plans a hooded launcher and nectar handling, neither of which
the V2 robot has).

Sources: TeamCode (`planners/Common.kt` constants tree, `mechanisms/`,
`pedro/Constants.java`), and the Onshape document
"20373 RMS CHIMERA: BIOBUZZ 26-27" (element/assembly names only — see
[CAD](#cad-onshape) for what could and could not be verified). Anything not
measured in code or CAD is marked **unknown** rather than guessed.

## The robot in one paragraph

A 17 × 17 in (modeled body 17.008 × 17.008 in) mecanum robot that collects
**pollen only**. Counter rollers at the front pull pollen in over a deployable
ramp, a transfer feeds it up a ramp into a two-motor flywheel shooter, and the
shot exits along the robot's heading. There is **no hood and no turret**:
aiming is rotating the whole chassis. Pose comes from a goBILDA Pinpoint
odometry computer only. Two cameras split vision: an ArduCam reads AprilTags
(hive state / lineup), a Limelight 3A runs a neural detector (balls). A
goBILDA Prism drives the LED strips.

## Layout

Schematic, not to scale. Front = intake side = shot direction = heading 0
in robot frame. Exact component coordinates inside the frame are **unknown**
(not in code; CAD assembly was not dimension-checked for this doc).

```text
                         FRONT (intake / shot exit)
        ┌──────────────────────────────────────────────────┐
        │  FL wheel                              FR wheel  │
        │     ┌────────────────────────────────────┐       │
        │     │  counter rollers (intake)          │       │
        │     │  deployable ramp (servo, flower)   │       │
        │     │        │ pollen                    │       │
        │     │        ▼                           │       │
        │     │  transfer ──► ramp ──► flywheel    │       │
        │     │               main + counter       │       │
        │     │  ArduCam        Limelight 3A       │       │
        │     │  Pinpoint pods (x/y)               │       │
        │     │  hubs / battery / Prism LEDs       │       │
        │     └────────────────────────────────────┘       │
        │  BL wheel                              BR wheel  │
        └──────────────────────────────────────────────────┘
                         BACK
```

Side view, material path:

```text
 pollen ──► counter rollers ──► transfer ──► ramp ──► main flywheel ─┐
   ▲            (front)          (kick/feed)            counter roller┤
   │                                                                 ▼
 deployable ramp (down at flower only)                    shot, 64° model
                                                          launch angle*
```

\* 64° is the launch angle in the shot model (`Constants.Shooter.ShotCalc.
LAUNCH_ANGLE_DEG`), not a measured part angle. Launch height in the model is
12 in, goal height 59.55 in, wheel radius 2.83 in, counter-roller ratio 0.9.

## Drivetrain

- Four mecanum wheels, one motor each: `frontLeft`, `backLeft`, `frontRight`,
  `backRight` (HardwareMap names, `Constants.Hardware` in `Common.kt`).
- Real-robot directions: **front-left REVERSE, other three FORWARD**
  (`pedro/Constants.java`). Front-left FORWARD + heading kP 1 are sim-only
  settings and must never ship as real values.
- Path following is Pedro Pathing 3.0.2 (vendored follower) with the
  Foresight controller. Tuned limits in code: max forward velocity
  ≈ 81.5 in/s, max strafe ≈ 65.4 in/s, heading feedback kP ≈ 2.27.
  Manual drive power is scaled 0.7 (`Constants.Robot.Drive.SCALE`).
- CAD models 104 mm mecanum wheels and goBILDA channel/standoff structure;
  wheelbase/track dimensions are **unknown** here (sim config values are
  placeholders).

### Localization

- goBILDA Pinpoint (`pinpoint`), 4-bar pods, inches. Pod offsets in code:
  x pod −1.005 in, y pod −7.002 in, both FORWARD. Reset mode
  reset-and-recalibrate-IMU.
- Hub IMU (`imu`) is configured logo RIGHT / USB UP.
- **Pinpoint is the only pose source.** All vision localization was deleted
  2026-12-06; cameras never move the pose estimate.

## Intake and deployer

- One intake motor (`intake`, REVERSE) driving the counter rollers.
  Modes: full power 1.0, low power, reverse/eject −0.7, custom. Intake runs
  full power by default in match play.
- Deployer servo (`deployer`) moves the deployable ramp: deployed base
  position 0.22, stowed 0.6667 (plus a −0.158 translation factor applied at
  the servo). The ramp is lowered **only for flower intake** — down before
  the turn into the flower, stationary while in contact, raised back at the
  shoot pose. It stays stowed for partner-preload sweeping (down pushes
  balls away) and ball following.
- Flower collection motion: turn most of the way in place, drive in at full
  speed finishing the turn, jiggle ±30° three times within 1.2 s, drive
  back blending to the shoot heading.

## Transfer

- One transfer motor (`transfer`). Modes: kick-one (0.5 power, 300 ms kick),
  shoot-all (1.0), slow (0.5), panic-shoot (1.0), reverse-eject (−0.7),
  block (−0.05 hold). Feeding in auto is gated on heading and both flywheels
  up to speed (40 ticks/s enter, 60 exit hysteresis, 1500 ms timeout, then
  feeds anyway with a warning).

## Shooter

- Two flywheel motors, 28 ticks/rev, FLOAT zero-power behavior:
  `mainShooter` FORWARD, `counterShooter` REVERSE (counter roller above/
  against the main wheel; exact geometry **unknown** from code).
- Each wheel runs a composite controller: full velocity controller
  (PID + kS/kV/kA feedforward, voltage compensation at 12.0 V nominal)
  inside a 500 ticks/s error band, bang-bang outside it. Spin-up applies
  full power until 85% of target (breakaway floor — 0.65 power stalled
  against static friction at normal battery voltage).
- Live shot model is a measured **table**, not the physics model: main wheel
  760–900 ticks/s and counter 600–860 ticks/s over 36.9–72.5 in. The counter
  table is non-monotonic and flagged for re-measurement in code.
- Characterization constants are known-implausible (main kS 0.1445 V,
  counter kS 3.15347 V, fit R² 0.33/0.65) and have not been refit; the
  characterization OpMode exists for that.
- Shoot-on-the-move (SOTM) exists behind a stored flag, default off: coupled
  solver for aim direction + wheel-speed ratio (cap 1.5× stationary),
  inheritance gain 1.10, release delay 0.30 s, shooter exit offset
  −3.8 in forward of center (team-measured 2026-12-28).
- Driver trims: shooter speed ±2%/press to 100% (gamepad2 dpad), heading
  ±1°/press to ±10° (bumpers), reset on right-stick button. Autos never
  see trims.

## Vision

| Camera | Name | Job | Notes |
|---|---|---|---|
| ArduCam | `Arducam` | AprilTags: hive state, tag-seen, tx bearing | 640×480, decimation 2, tag size 3.25 in, IDs 30–45 registered as singles. Streaming is demand-gated: stopped in teleop, resumed on approach legs for lineup. Intrinsics scaled from a 2362×1574 calibration — tx bias possible until recalibrated at 640×480. |
| Limelight 3A | `limelight` | Neural detector: `yellow_pollen`, `red_nectar`, `blue_nectar` | Detector model on pipeline 0. Switch POST before `start()`, retry every 750 ms, capped at 10 attempts so a stuck pipeline cannot stall the loop. Ball-follow use is calibration-gated (area scale unmeasured). |

Hive inference: any fresh alliance tag seen at a shoot pose means that
side's scoring face is toward the robot (shoot); no tag in the tree auto
means switch sides immediately after settle, or blind-feed if the switch
budget (corridor ≈ 4.7 s + feed + park) does not fit the clock. The tip
model itself is cycle-count only — there is no ball counting; AprilTags are
the only physical tip detector.

## Electronics and hardware map

Fourteen production devices, names centralized in `Constants.Hardware`
(`planners/Common.kt`) and checked by the Preflight Checker OpMode:

| Name | Device | Role |
|---|---|---|
| `frontLeft` `backLeft` `frontRight` `backRight` | Drive motors | Mecanum drivetrain |
| `pinpoint` | goBILDA Pinpoint | Odometry (sole pose source) |
| `imu` | Hub IMU | Heading reference / re-zero |
| `intake` | Motor | Counter rollers |
| `deployer` | Servo | Deployable flower ramp |
| `transfer` | Motor | Feed into shooter |
| `mainShooter` `counterShooter` | Motors | Flywheel + counter roller |
| `limelight` | Limelight 3A | Ball detector |
| `Arducam` | ArduCam webcam | AprilTags |
| `prism` | goBILDA Prism | LED strips (alliance/team colors, event animations, flash-red last 7 s) |

Battery: voltage is cached (300 ms), minimum tracked per OpMode, Preflight
flags below 13.8 V. The fresh-battery need is voltage sag under load, not
capacity; intake full-power-always is the biggest draw. Hub layout, wiring
runs, and battery placement are **unknown** from code (CAD has battery-holder
parts; placement not verified).

## Software architecture

```mermaid
flowchart TD
    subgraph OpModes
        Tele[MainTeleOp]
        Auto[PathPlannerOpMode autos]
        Pre[Preflight / Config]
    end
    subgraph RobotCore[mechanisms/Robot]
        Drive[Pedro follower + Pinpoint]
        IntakeM[Intake + deployer]
        TransferM[Transfer]
        ShooterM[Shooter + SOTM]
        VisionM[Vision ArduCam + Limelight]
        LightsM[Lights / Prism]
    end
    subgraph Planning[planners/]
        PP[PathPlanner legs]
        STS[SideSwitchShoot tree]
        Common[Common.kt constants + poses]
    end
    Tele --> RobotCore
    Auto --> Planning --> RobotCore
    Pre --> RobotCore
    Common -.-> Planning
    Common -.-> RobotCore
```

- **Libraries:** BehaviorArchitectures v1.1.0 (cmd1 commands; cmd2 only in
  the deprecated StreamTeleOp), transitive FTCUtils v0.1.4, Pedro Pathing
  3.0.2 vendored. CommandTeleOp/StreamTeleOp are deprecated; MainTeleOp is
  the teleop.
- **`mechanisms/Robot`** owns the follower and every subsystem and runs the
  update loop in stages (drive, outtake, telemetry, battery, vision,
  auto-aim, park), each stage isolated so one failure degrades instead of
  stopping the robot.
- **`planners/`** is the auto layer: one `PathPlanner` leg = one command
  between named `Position`s; plain module legs plus `SideSwitchShoot` tree
  legs that read the current side from `TreeState` and switch shooting
  sides when the hive has not tipped. Park is path-estimated (A* route +
  trapezoidal time + 0.7 s safety), triggered inside the final 12 s.
- **`planners/Common.kt`** is the single home for numeric constants,
  hardware names, and field poses (red coordinates, blue point-mirrored).
  Field is 141.5 × 141.5 in; hive bases x 43.75–49.75 / 91.75–97.75,
  y 50–94; shoot poses garden (40, 10, 69.4°) and loading
  (58.75, 115, −90°) red.
- **Target auto:** Garden Solo Partner — preloads, garden intake to loading
  shoot, north flower, partner preloads, west flower — aiming for two hive
  tips plus buffer inside 30 s. GardenSoloAuto is deprecated/disabled.

## CAD (Onshape)

Document "20373 RMS CHIMERA: BIOBUZZ 26-27", main assembly
"Main Assembly-BrianTesting" (401 instances). Element names confirm the
modeled structure: intake wheels (2.5/3.5/4.5 in hex-bore), transfer wheels
and transfer assembly, ramp + funnel, deployer ramp (full-width) with servo
block mount, Limelight holder + angle adjustor, battery holder, number
plates, goBILDA channel/standoffs, 104 mm mecanum wheels.

Caveats, plainly: the assembly name and Dec 15 last-modified date mean CAD
may lag the physical V2 robot; no dimensions, masses, or component
coordinates were extracted for this doc, and modeled parts (e.g. a
"pollen-hood" part studio, nectar shooter copies) include experiments the
current robot does not use. Treat CAD as structure evidence, not a spec.

## Known unknowns

- Exact in-frame placement/coordinates of shooter, cameras, Pinpoint pods,
  hubs, and battery; center of mass; total weight.
- Wheelbase/track width (sim values are placeholders).
- Flywheel/counter-roller diameters and compression (model wheel radius
  2.83 in is a shot-model value).
- ArduCam mount pose and whether 640×480 is a crop or scale of the
  calibrated readout (tx accuracy).
- Ball-follow area-distance scale (unmeasured; motion calibration-gated).
- Shooter characterization refit (constants implausible, see Shooter).
