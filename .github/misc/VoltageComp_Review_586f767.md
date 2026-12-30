# Voltage compensation review: shooter + drivetrain

| | |
|---|---|
| Reviewed commit | `586f767` (origin/main on 2026-12-29 20:40; code identical to `1ad38c6`, which is one commit past `33e7763`) |
| Fix commit | `022e0b8`: comp window clamp, one battery read per shooter loop, dev OpMode cache fix, tests |
| Scope | All voltage-related logic for the shooter (`Shooter`, `SmartFlywheel`, `DoubleFlywheelFullVelocityController`, composite and bang-bang, breakaway floor, `CachedMotor`), the drivetrain (Pedro `Follower` / Foresight / revhub `Mecanum`, manual drive), shared battery code (`Robot`, `PreflightChecker`), autotuners, and tests |

## Verdict

- **The compensation math has the right direction and is not double-counted.** Feedforward volts are divided by the measured voltage, feedback is scaled by `nominal / measured`, and the SVA fit stores `power × Vbatt`, so the three agree.
- **Two clear bugs are fixed** in `022e0b8`, plus a dev-only bug:
  - **F2:** the plausibility window `[9.0, 14.4] V` threw away real readings. A fresh 14.5 V pack fell back to the 12 V nominal and ran about 21% hot.
  - **F3:** each flywheel swept every hub voltage sensor on every loop. That is 4 uncached hub round trips per loop.
- **Shooter spin-up is mainly limited by tuning, not compensation (F1).**
  - The live PIDSVA `kD` makes the near controller limit-cycle between −1 and +1 power. This shows up in a model of the fitted plant, and I checked the model against the real Java classes.
  - With 20 ms loops, the main wheel averages 30–70 ticks/s below its target and the up-to-speed gate turns on late or not at all.
  - With 25 ms loops or longer, the gate is never reached.
  - With `kD = 0`, the wheel settles in 0.4–0.5 s at every voltage.
- **The old "only spins up at 14.5 V" behavior fits F1 plus F2.** Above 14.4 V, the window bug turned compensation off, which added about 21% unintended power and partly covered up the limit cycle.
  - After `022e0b8`, a 14.5 V pack behaves like a 14.4 V pack.
  - If the robot still fails to reach the gate, the next step is F1 (`kD`), not more floor or compensation changes.
- **The drivetrain has no voltage compensation anywhere (F6).** Speed, heading gain, and braking all scale with battery voltage, about ±12–15% around 13 V. Adding compensation is a design decision, so this is flagged rather than changed.

## Method (what was run)

1. **Code trace.** I read every file listed in Scope, plus the vendored Pedro sources:
   - `com.pedropathing:revhub:3.0.2` `CachedMotor` and `Mecanum`
   - `com.pedropathing:core:3.0.2`, where the only voltage mention is a braking clamp comment in `utils/Control.java`
   - the FTC SDK `LynxVoltageSensor` bytecode. `getVoltage()` sends a new `LynxGetADCCommand(BATTERY_MONITOR)` and waits for the reply. `LynxGetBulkInputDataResponse` has no voltage field, so voltage is never bulk cached.
2. **Model.** A Python copy of the exact control law: the PIDSVA controller (filtered D, saturation anti-windup, kA clamp, zero deadband), the composite controller (near when |error| ≤ 500, else bang-bang 1/0), the breakaway floor (1.0 below 85% of target), and `CachedMotor` (0.005 threshold).
   - Plant: `kA·dv/dt = u·Vbatt − kV·v − kS·sgn(v)`, using the fitted constants in `Common.kt:809-830`. It includes stiction and uses 1 ms substeps with a 20 ms control loop.
3. **Model check against the real classes.** I ran a temporary JUnit probe (not committed) that drives the real `Shooter` with competition gains on `FakeDcMotorEx`, matched to the fitted `kV` and `kA`.
   - Real classes at 20 ms: main wheel mean in the last second is 766/755/743/733/737 ticks/s at 11/12/13/14/14.5 V.
   - Python model: 765/754/743/732/738.
   - At 30 ms, neither reaches the gate.
4. **Tests, build, lint.** See [Validation](#validation).

The fitted plant is only as good as the SVA fit, and the main fit is poor (R² 0.33, F4). Treat the absolute model numbers as a guide. The way they change with voltage, `kD`, and loop time is the reliable part.

## Findings (ranked)

Status key: **FIXED** means fixed in `022e0b8` with tests. **FLAG** means a tuning or design choice that needs a decision or on-robot data.

### F1: High, FLAG (tuning). PIDSVA `kD` limit-cycles the near controller, so the shooter never settles

- `planners/Common.kt:811` main `KD = 0.00245114`, `:824` counter `KD = 0.00174155`.
- Applied at `util/control/DoubleFlywheelFullVelocityController.java:277-280`, with a derivative filter of `DERIVATIVE_FILTER_TAU_SECONDS = 0.02` (`:125`).

**Mechanism.**
- These are Ziegler–Nichols "no overshoot" gains (`Td = Tu/3 = 0.45 s`). During acceleration, the D path gain is `kD · nominal / kA ≈ 0.00245 · 12 / 0.00584 ≈ 5`, far above what a 20 ms sampled loop with a 20 ms filter can tolerate.
- **At handoff.** When the wheel accelerates at about 1600–2000 ticks/s², the D term is about −4 to −5 power. So when the floor releases at 85% of target, the near controller commands **−1 (full reverse) in the very next loop**. The wheel then bangs between ±1 about every 100 ms.
- **Why the average sits low.** The output is clamped at ±1, and at speed full reverse decelerates harder than full forward accelerates. So the limit cycle centers below target.
- **Why higher voltage makes it worse.** ±1 power is ±V volts, so the swing is larger.

**Model (live gains, 20 ms loop, main 800 / counter 820).**

| V | First gate entry | Main 2.5–4 s mean (range) | Main time in ±40 gate | Counter |
|---|---|---|---|---|
| 11 | 1.26 s | 765 (743–785) | 55% | OK, 814 mean, 100% |
| 12 | 1.38 s | 754 (728–777) | 45% | OK |
| 13 | 2.30 s | 743 (713–770) | 24% | OK |
| 14 | 2.84 s | 732 (700–761) | 4% | OK |
| 14.5, old window | 1.88 s | 737 (705–769) | 25% | OK |
| 14.5, after `022e0b8` | never | 727 (694–758) | 0% | OK |

**Loop-time sensitivity (live gains, 13 V, main 800).**

| Loop dt | First gate | Mean (range) |
|---|---|---|
| 10 ms | 0.75 s | 803 (694–821) |
| 15 ms | 0.92 s | 785 |
| 20 ms | 2.30 s | 743 |
| 25 ms | never | 707 |
| 30 ms | never | 683 |

**Impact in auto.** The feed gate times out after `upToSpeedShooterTimeoutTimeMs = 1500` (`Common.kt:251`, `planners/commands/ShooterCommands.java:291-306`). At 13–14 V the model's first gate entry is later than that, so autos feed "without speed confirmation" at about 7–9% below target. This matches "power applied but not spun up." It also explains why the Dec 28 floor of 0.65 and the Dec 29 floor of 1.0 up to 85% did not cure it: the floor only covers spin-up below 85%, and the limit cycle happens above it.

**What-ifs (model, not applied).**
- `kD = 0`, keeping the live kP/kI: gate at 0.52/0.48/0.44/0.42/0.40 s for 11–14.5 V. Steady at 800 ± 1, peak 810. Recovers from a 12% shot drop in 0.06 s. Insensitive to dt (same at 30 ms).
- The repo's own `FlywheelPidDesign.designDefault`, which designs `kD = 0` (`util/autotune/FlywheelPidDesign.java:30`) with ωn = 12:
  - main kP 0.011257, kI 0.070104
  - counter kP 0.012596, kI 0.078015
  - Gate at 0.38–0.52 s (main) and 0.56–0.90 s (counter). Overshoot ≤ 9 ticks/s at both 20 and 30 ms.

**Recommendation.** Set both `KD` values to 0 in a test build and A/B it on the robot (see [On-robot validation](#on-robot-validation)). It is not changed here because it is a tuning decision and the plant fit is weak.

### F2: High, FIXED. The compensation window discarded real readings and fell back to 12 V

**Where (pre-fix, at `586f767`):**
- `util/control/DoubleFlywheelFullVelocityController.java:328-332`: accepted only `9.0 ≤ V ≤ 14.4`, otherwise used `nominalVoltage`.
- `util/hardware/actuator/SmartFlywheel.java:169-191`: also dropped each per-hub reading outside the window, so two hubs reading 14.5 V returned NaN.

**Effect.**
- **Fresh pack above 14.4 V.** These are normal off the charger, and Preflight requires ≥ 13.8 V (`opmodes/PreflightChecker.java:56`). Feedforward used `V_ff/12`, so it delivered `14.5/12 = 1.21×` the intended volts, and the feedback scale was 1.0 instead of 0.83.
- **Sag below 9.0 V.** This happens under spin-up plus drive (see the sag table). Feedforward delivered 71% of the intended volts at 8.5 V, exactly when the pack is weakest.
- **Toggling at the bounds.** A reading jittering around 14.4 V switched the main feedforward between 0.2955 and 0.3534 power from loop to loop (about 0.84 V). With `kD = 0`, the model's steady-speed standard deviation is 1.8 ticks/s with the old window and 0.0 after the fix.

**Fix.**
- `DoubleFlywheelFullVelocityController.java:324-355` now clamps any finite positive reading into the window (`compensationDivisor`). A non-finite or non-positive reading still uses the nominal.
- `SmartFlywheel.java:189` returns the lowest finite positive reading.
- Remaining error is 0.7% at 14.5 V and 5.6% at 8.5 V.
- The ratios themselves (`Common.kt:850-851`) are unchanged. See Q3.

**Tests.**
- `DoubleFlywheelFullVelocityControllerTest`: `clampsLowSagReadingToWindowFloorInsteadOfNominal`, `clampsFreshPackReadingToWindowCeilingInsteadOfNominal`, `fallsBackToNominalVoltageWhenThereIsNoReading`, `feedbackScaleUsesTheClampedReading`.
- `SmartFlywheelParamsTest`: `compensationVoltageKeepsRealReadingsOutsideTheCompensationWindow`.
- `FlywheelSimulationTest.shooterSweepsBatteryOncePerUpdateAndCompensatesAFreshPack` checks a 14.5 V pack gives scale `1/14.4`, not `1/12`.
- Two old tests that pinned the 8.5 V → nominal behavior were updated.

> **Expect this on the robot.** With the live `kD`, a 14.5 V pack no longer gets the accidental +21%. In the model it now behaves like the 14 V row of F1. The 14.5 V "success" was that bug. Fix F1 next.

### F3: Medium, FIXED. Four uncached battery reads per loop, even with the shooter idle

**Where (pre-fix):** `Shooter.java:103-117` gave each `SmartFlywheel` its own supplier, and each supplier swept every hub sensor (Control Hub + Expansion Hub). So one loop made 2 wheels × 2 hubs = 4 `LynxGetADCCommand` round trips. They are not bulk cached, as confirmed in the SDK bytecode.
- Both near controllers update every loop, even while bang-bang is selected (`util/control/CompositeController.java:32-33`).
- The target-0 deadband also reads voltage, for the telemetry scale only (`DoubleFlywheelFullVelocityController.java:210-215`).
- `Robot.getBatteryVoltage` adds one more sweep every 300 ms (`mechanisms/Robot.java:476-497`).

**Why it matters.** Each round trip typically takes about 1–3 ms (not measured here). F1 shows the shooter loop gets much worse with every extra few ms, and so does Pedro following.

**Fix.** `Shooter.java:258-289`: within one `Shooter.update()`, both wheels share one sweep (2 reads per loop instead of 4). Outside `update()`, a direct wheel update still reads fresh, so the "never stale" rule holds.
- Test: `FlywheelSimulationTest.shooterSweepsBatteryOncePerUpdateAndCompensatesAFreshPack` verifies exactly one `getVoltage()` per `update()` (Mockito spy).

**Not changed.** The idle-deadband read is still there (a deliberate telemetry choice), and reads are not cached across loops (Q4).

### F4: Medium, FLAG (tuning data). Nominal voltage and characterization constants

- **Nominal 12.0 is not the tuning voltage.**
  - The live gains (`Common.kt:809-830`) were pasted on 2026-11-18 (`4bd860d`), from the tuner version where "Nominal Voltage" was an input defaulting to 12.0. The averaged-voltage rule arrived later, on 2026-12-21 (`0056ee3`).
  - The relay test applies raw power, so Ku, kP, kI and kD are power-per-error at the real tuning voltage V_tune.
  - The controller treats them as power-at-12 V (`nominal/measured`), so the effective loop gain is off by `12 / V_tune` at every battery (for example −8% if tuned at 13 V).
- **The kS fits are implausible.**
  - Main `KS = 0.144501` V (1.2% of 12 V) with fit RMSE 7.09 V and R² 0.33 (`Shooter.java:40-41`). That R² means the fit explains almost nothing.
  - Counter `KS = 3.15347` V (26% power just to break away) with R² 0.65 (`Shooter.java:56-57`).
  - The Nov tuner also computed preliminary kS with the 12.0 nominal rather than the measured voltage. The current tuner fixed this (`ShooterPIDSVATuner.java:574-578`).
- **Effect of a wrong kS.** It is a constant volts offset. Compensation scales it correctly, and the integral (limit 0.25 power main, 0.25 counter) has to absorb the error.
  - The counter's 3.15 V `kS` uses up headroom: at 11 V, steady counter power at 820 is 0.650, leaving only 3.85 V for recovery.
  - At 13 V the main wheel has 0.674 power (8.8 V) of headroom.
- **kV values are plausible.** Main 0.00512 V per tick/s gives a 12 V free speed of about 2340 ticks/s for a 2800 ticks/s motor under load.

**Recommendation.** Re-run the current PIDSVA tuner, or `ShooterCharacterizationOpMode` plus `FlywheelPidDesign`, on a charged pack with no balls. Paste the averaged `NOMINAL_VOLTAGE` it reports.

### F5: Medium, FLAG (design). Interaction between the breakaway floor, the composite controller and the integral

- **The floor makes bang-bang mostly redundant.** `BREAKAWAY_MIN_POWER = 1.0` up to `BREAKAWAY_UNTIL_FRACTION = 0.85` (`Common.kt:872-873`, `SmartFlywheel.java:127-141`). The bang-bang far controller only acts when error > 500 (`Shooter.java:134`). For every table target (≤ 900, below 3333 ticks/s), error > 500 only happens below 85% of target, where the floor already gives 1.0. So bang-bang's only remaining effect is coasting (output 0) when the wheel is more than 500 ticks/s over target.
- **Full power ignores compensation, as intended (saturation).** So time to 85% scales with voltage:

  | V | Main 0→680 | Counter 0→697 |
  |---|---|---|
  | 11 | 0.44 s | 0.76 s |
  | 12 | 0.40 s | 0.65 s |
  | 13 | 0.36 s | 0.56 s |
  | 14 | 0.33 s | 0.50 s |
  | 14.5 | 0.32 s | 0.48 s |

  This assumes the fitted plant at the stated voltage. Under real spin-up sag, use the loaded voltage from the sag table.
- **The controller cannot see the floor.**
  - Its anti-windup (`DoubleFlywheelFullVelocityController.java:286`) freezes the integral only when its own output saturates in the direction of the error.
  - While the floor is forcing 1.0, the near output is typically +0.3 (unsaturated) or −1 with the live `kD`, so the integral winds up to its limit (main 30.86 ticks, about 0.25 power).
  - That stored integral is released at handoff, which adds overshoot. It is small with `kD = 0` (peak 810 for 800 in the model).
  - Possible fix after F1: freeze the integral while the floor is active. That is a design change, so it is not made here.
- **Recovery headroom after a shot** (`1 − steady power`, in volts):

  | Wheel | 11 V | 13 V | 14.5 V |
  |---|---|---|---|
  | Main | 6.8 V | 8.8 V | 10.2 V |
  | Counter | 3.9 V | 5.9 V | 7.3 V |

  So recovery takes about 1.5× (main) to 1.9× (counter) as long at 11 V as at 14.5 V. Compensation cannot help here because the output saturates.

### F6: Medium, FLAG (design). The drivetrain has no voltage compensation

- **Nothing compensates for voltage in the drive path.**
  - Pedro core 3.0.2 and revhub 3.0.2 `Mecanum.applyDrive` only normalize wheel powers when they exceed 1 (`maxPower ≥ 1`).
  - The TeamCode `pedro/Follower.java` (path `:109-115`, hold `:120-121`, manual `:125`) passes powers through unchanged.
  - Manual drive is scaled by `Drive.SCALE = 0.7` (`Common.kt:1198`, `Robot.java:584`).
- **Foresight gains are in power units, tuned at an unknown voltage** (`pedro/Constants.java:79-97`): heading P 2.27, translational P 0.30/0.42, and brake coefficients. `maxAchievableForwardVelocity = 81.5 in/s` and `maxAchievableStrafeVelocity = 65.4 in/s` were also measured at that unknown voltage.
- **Path following at low voltage.** The robot saturates earlier and brakes with less force, so expect more end-of-path error and a slower final settle. It does not destabilize, because lower voltage means lower loop gain.
- **Heading hold** (auto-aim) loses about 15% of its gain at 11 V and gains about 12% at 14.5 V compared with 13 V.
- **Motor directions.** FL is REVERSE on the real robot and FORWARD in the sim (`pedro/Constants.java:27`, `Direction.of(true) = REVERSE`). BL, FR and BR are FORWARD (`:28-30`). Having only one left motor reversed is unusual for mecanum. That is a wiring or mounting fact the code cannot verify, and it is not voltage related (Q5).

### F7: Low, FIXED. The dev OpMode battery cache never refreshed

`robotDev/customSW/TestRobotUtilMathGeomAndFeatureRegistrar.java:31` checked `lastBatteryTime − cur < CACHE_MS`, which is always ≤ 0. So after the first read, the telemetry stayed frozen. It is now `cur − lastBatteryTime`. Test: `TestRobotUtilMathGeomAndFeatureRegistrarTest` (added to `UnitTestAll`).

### F8: Low, FLAG (naming). `*_CACHE_INTERVAL_S` values are `CachedMotor` power thresholds

`CachedMotor(motor, powerThreshold)` skips a write when |Δpower| is below the threshold and the sign does not flip (`revhub-3.0.2 CachedMotor.setPower`).
- Shooter 0.005 (0.06 V at 12 V) is fine. Its comment is fixed in `Common.kt:852-855`.
- Intake 0.1 and Transfer 0.01 (`Common.kt` Intake/Transfer objects) are fine for their fixed power levels, but the names say "seconds". Renaming them is cosmetic and was left alone.

### F9: Low, FIXED (docs). Stale Javadoc

- `DoubleFlywheelFullVelocityConstants` said nominal was "display/fallback only". Nominal is in fact the feedback reference voltage.
- `setVoltageSupplier(null)` said "inert at scale 1.0". It actually uses the nominal divisor: feedforward ÷ 12 and feedback ×1.0.

### F10: Info. Shared battery code

- `Robot.getBatteryVoltage` (`Robot.java:476-497`): 300 ms cache, minimum over sensors with `> 0`, minimum voltage tracked per OpMode.
  - It returns `+Infinity` when no sensor reads (ftcsim), which is telemetry only.
  - The shooter does not use it; it reads its own value each loop (F3).
- Low-power mode is disabled on purpose: both branches set `false` (`:489-490`). So `smartIntakeUpdate` (`:1230`) always runs the intake at `FULL_POWER`. This matches the team decision not to change the intake.
- There are no brownout thresholds in code. The only thresholds are Preflight 13.8 V at rest (`PreflightChecker.java:56,120`) and the disabled 11.0 ± 0.25 V low-power band (`Common.kt:1148-1149`).

## Voltage table

### Steady shot: commanded power and effective volts (main 800 / counter 820 ticks/s, about 60 in)

Feedforward volts: main `0.1445 + 0.00512·800 = 4.24 V`. Counter `3.153 + 0.00487·820 = 7.15 V`. "Fb scale" is `nominal/divisor`.

| Measured V | Main ff power, old → V | Main ff power, new → V | Counter ff power, old → V | Counter ff power, new → V | Fb scale old / new |
|---|---|---|---|---|---|
| 11 | 0.386 → 4.24 | same | 0.650 → 7.15 | same | 1.091 / 1.091 |
| 12 | 0.353 → 4.24 | same | 0.596 → 7.15 | same | 1.000 / 1.000 |
| 13 | 0.326 → 4.24 | same | 0.550 → 7.15 | same | 0.923 / 0.923 |
| 14 | 0.303 → 4.24 | same | 0.511 → 7.15 | same | 0.857 / 0.857 |
| **14.5** | **0.353 → 5.12 (+21%)** | 0.294 → 4.27 | **0.596 → 8.64 (+21%)** | 0.496 → 7.20 | **1.000** / 0.833 |
| 9.5 (sag) | 0.446 → 4.24 | same | 0.753 → 7.15 | same | 1.263 / 1.263 |
| **8.5 (sag)** | **0.353 → 3.00 (−29%)** | 0.471 → 4.01 | **0.596 → 5.06 (−29%)** | 0.794 → 6.75 | **1.000** / 1.333 |

Far shot (main 900 / counter 860): steady power at 11 V is 0.432 / 0.668. **The steady output never reaches 1 for any table target between 9 and 14.5 V.**

**Where saturation cuts off compensation:**
- **Spin-up.** Floor or bang-bang give 1.0 below 85% of target.
- **Shot recovery.** The output pins at 1.0 until the wheel is back inside about 15% of target.
- **The live-`kD` limit cycle** (F1), which pins the output at ±1.

In all three cases the volts delivered equal the loaded battery voltage, and compensation has no effect.

### Spin-up and steady (model)

| V | Main 0→85% (full power) | Main first gate: live gains / `kD = 0` | Main steady: live / `kD = 0` | Counter first gate: live / `kD = 0` | Main recovery from −12%: live / `kD = 0` |
|---|---|---|---|---|---|
| 11 | 0.44 s | 1.26 / 0.52 s | 743–785 / 800 ± 1 | 1.00 / 0.90 s | none / 0.06 s |
| 12 | 0.40 s | 1.38 / 0.48 s | 728–777 / 800 ± 1 | 0.88 / 0.76 s | none / 0.06 s |
| 13 | 0.36 s | 2.30 / 0.44 s | 713–770 / 800 ± 1 | 0.80 / 0.66 s | none / 0.06 s |
| 14 | 0.33 s | 2.84 / 0.42 s | 700–761 / 800 ± 1 | 0.74 / 0.58 s | none / 0.06 s |
| 14.5 | 0.32 s | never (was 1.88 with the old window) / 0.40 s | 694–758 / 800 ± 1 | 0.74 / 0.56 s | none / 0.06 s |

The counter does not limit-cycle with the live gains in the noise-free model (809–814 mean, range 797–823). With ±15 ticks/s velocity noise it does (649–708 at 13 V for a 700 target), so treat it as marginal.

### Sag under load (estimate)

Assumptions:
- Total battery + wiring resistance 0.10 Ω (**assumed, not measured**).
- goBILDA 5203 motors: 9.2 A stall at 12 V, a 6000 RPM free-speed back-EMF model for the flywheels.
- Intake 3 A (full power, always on), hubs/servos/cameras 1.5 A, drive cruising 8 A.

| Rest V | Idle (intake + hubs) | Holding shot speed | Shooter spin-up + intake | + drive cruising | + drive launch (4 motors at full power from rest) |
|---|---|---|---|---|---|
| 11 | 10.6 V (4 A) | 10.4 V | 9.1 V (19 A) | 8.5 V (25 A) | 7.2 V (38 A) |
| 12 | 11.6 | 11.3 | 10.0 | 9.3 | 7.9 |
| 13 | 12.6 | 12.3 | 10.9 | 10.2 | 8.6 |
| 14 | 13.6 | 13.2 | 11.7 | 11.1 | 9.3 |
| 14.5 | 14.1 | 13.7 | 12.2 | 11.5 | 9.6 (49 A) |

- A pack that passes Preflight at 13.8 V still sees about 9–11 V during spin-up with drive.
- Before `022e0b8`, readings under 9.0 V lost compensation entirely. Now they are clamped to 9.0 V.
- The fresh-14 V requirement from the Dec 17 battery audit fits this table: spin-up time and recovery headroom depend on the loaded voltage, and the always-on intake raises sag in every column.

### Drivetrain (no compensation; assumes the Foresight constants were measured at 13.0 V)

| V | Max forward / strafe (in/s) | Manual full stick (0.7) | Heading P (V/rad) | Translational P (V/in) |
|---|---|---|---|---|
| 11 | 69 / 55 | 7.7 V | 24.9 (×0.85) | 3.32 |
| 12 | 75 / 60 | 8.4 V | 27.2 (×0.92) | 3.62 |
| 13 | 82 / 65 | 9.1 V | 29.5 (×1.00) | 3.92 |
| 14 | 88 / 70 | 9.8 V | 31.7 (×1.08) | 4.22 |
| 14.5 | 91 / 73 | 10.1 V | 32.9 (×1.12) | 4.37 |

## Checked and correct

- Feedforward units: `kS`, `kV`, `kA` are volts and divided by the measured voltage (`DoubleFlywheelFullVelocityController.java:243-255`). This matches `SvaFit` (`y = power·Vbatt`) and `FlywheelPidDesign` (power gain = volt gain / nominal).
- Feedback scale is `nominal/measured`, applied once, with the right sign (more power at lower voltage). It is 1.0 on the no-reading fallback and when compensation is off. There is no double-counting.
- The kS sign follows the commanded direction. kS is zero at target 0. kA uses the target slew, clamped to ±4000 ticks/s².
- Anti-windup works within the controller's own saturation (see F5 for the floor gap). The zero-target deadband prevents chatter at standstill.
- The composite controller selects near when |error| ≤ 500, and both controllers update every loop so state stays continuous. Bang-bang outputs are below 1, above 0, same 0, tolerance 0.
- The breakaway floor passes NaN power and NaN velocity safely. `CachedMotor` silently ignores NaN, and the floor makes sure it never receives one. Target 0 never floors.
- Up-to-speed gate: 40 ticks/s to enter, 60 to exit, both wheels required. The latch is cleared on target 0, panic, reverse and stop (`Shooter.java:235-252`). The tolerances are reasonable. With F1 unresolved, the gate flickers because the limit-cycle range is wider than 60 ticks/s.
- Table targets: main 760–900 and counter 600–860 ticks/s need at most 0.67 power at 11 V, so there is no steady saturation. The counter table's non-monotonic note is already flagged in `Common.kt`.
- Autotuner nominal (current code): `NominalVoltageTracker` averages every tuner voltage read. `FlywheelPidDesign` scales by that average. `ShooterPIDSVATuner.readBatteryVoltage` uses the lowest finite positive reading, which now matches `selectCompensationVoltage`.
- Robot battery cache: 300 ms age check is correct (`cur − last`). Minimum voltage tracking is correct. The intake low-power path is deliberately disabled.
- Preflight: `!(volts >= 13.8)` treats NaN as low, which is correct.
- Motor directions: shooter main FORWARD, counter REVERSE. Drive FL REVERSE on the robot only (Q5).

## Tests: coverage and gaps

- **Existing:**
  - `DoubleFlywheelFullVelocityControllerTest`: measured voltage, fallback, compensation off, kA clamp, feedback scaling, deadband scale.
  - `FlywheelSimulationTest`: synthetic plant, recovery from a 9.6 V sag, stall, breakaway floor, NaN.
  - `SmartFlywheelParamsTest`, `RobotTestRigTest` (scale wiring through `Robot`), `RobotUpdateTest` (300 ms battery cache), `NominalVoltageTrackerTest`, `SvaFitTest`, `FlywheelPidDesignTest`.
- **Added in `022e0b8`:** see F2, F3 and F7.
- **Gaps (not added: they would pin tuning rather than behavior):**
  1. The sim plant (`FakeDcMotorEx`) scales free speed by `V/12` with a first-order lag. It has **no static friction, no battery internal resistance or sag under load, and no velocity quantization or hub filtering**, so the "stalls below 14.5 V" class of failure cannot be reproduced.
  2. **No test runs the competition gains** (`FlywheelSimulationTest` explicitly uses synthetic gains). An F1-style check would need a plant fitted to real data first.
  3. Loop dt is fixed at 20 ms in every simulation. Hardware-call cost is not modeled, and the F1 sensitivity to dt is exactly what this misses.
  4. No drivetrain voltage model. The Foresight sim behaves the same at every voltage.

## Validation

Run from the repository root on `586f767` plus the fix commit.

| Command | Result |
|---|---|
| `./gradlew :TeamCode:testDebugUnitTest --tests …DoubleFlywheelFullVelocityControllerTest --tests …SmartFlywheelParamsTest --tests …FlywheelSimulationTest --tests …RobotUpdateTest --tests …RobotTestRigTest --tests …TestRobotUtilMathGeomAndFeatureRegistrarTest` | **Passed:** 13 + 5 + 14 + 18 + 2 + 1 tests, 0 failures |
| `./gradlew :TeamCode:testDebugUnitTest` (full suite) | 1352 run, **6 failed = 3 unrelated cases**, each counted twice (directly and via `UnitTestAll`): `HiveBaseClearanceTest.allDelegatePathsClearHiveBasesWithWholeBody`, `UtilityPosesTest.partnerSweepRowGeometry`, `MatchOpModeSimulationTest.loadingSoloRunsPlannedLegsFeedsAndParksAtParkStop`. **The same 3 fail on clean worktrees at `586f767` and `33e7763`**, so they predate this change. They are path and pose geometry, not voltage. |
| `./gradlew :TeamCode:assembleDebug` | **Passed** |
| `./gradlew :TeamCode:lint` | **Passed** on rerun (0 issues in touched files, 47 existing warnings elsewhere). The first run crashed in `:FtcRobotController:lintAnalyzeDebug` with a missing `.class` file, caused by a concurrent Gradle build from another session in the same checkout. |

A build passing does not prove the shooter is safe on the robot. Run the on-robot checks below.

## On-robot validation

1. **Shooter PIDSVA Graph** (`robotDev/shooter/ShooterPidSvaGraph.java`, Dashboard).
   - Set `TARGET_TICKS_PER_SECOND = 800`.
   - Graph `target`, `mainVel`, `counterVel`, `mainOut`, `counterOut`.
   - Run on three packs: about 12.5 V, about 13.5 V, and fresh (≥ 14.4 V).
   - Record: time to ±40, steady ripple, and whether `mainOut` alternates sign. Alternating sign is the F1 limit cycle.
2. **Repeat step 1 with `KD = 0.0` for both wheels** (`Common.kt:811,824`). If the ripple disappears and time-to-gate drops to about 0.5 s, keep it, or re-tune with the current tuner (F4).
3. **Robot debug telemetry.**
   - Compare `Dt` before and after `022e0b8`. Expect a few ms lower with two fewer hub reads per loop.
   - Check that the shooter debug "Applied Power" never shows a sudden ~20% step when the pack is near 14.4 V.
4. **Auto** (`GardenSoloAutoPartner`, `Garden8`): watch for `Shooter spinup timeout — feeding without speed confirmation` and log `Min Battery Voltage`.
5. **Drivetrain:** run the same path at about 12.5 V and about 14 V and compare end-of-path error and settle time. This decides Q2.

## Questions

1. **What was the battery voltage during the 2026-11-18 tuner run?** If it was not about 12 V, `NOMINAL_VOLTAGE` is wrong for both wheels (F4). Re-tuning with the current tuner solves this automatically.
2. **Should the drivetrain get voltage compensation?** For example, scale Pedro powers by `V_tune/V` in `Follower`. It would need a measured `V_tune` and re-checking the Foresight gains (F6).
3. **Widen the clamp window?** Ratio 1.25 would give 15.0 V, so the freshest packs would be compensated exactly instead of within 1–3%. Also consider absolute bounds (for example 8–15 V) rather than ratios: with a pasted nominal of 13.3, the lower bound would rise to 10.0 V.
4. **Cache the battery reading across loops** (for example 50 ms)? And should the idle deadband skip its read? Either would remove the last 2 reads per loop when the shooter is idle. Both are trade-offs and were left as they are.
5. **Is FL as the only reversed drive motor intentional** (BL FORWARD)? It is correct only if BL is wired or mounted mirrored.
6. **Was the counter's 3.15 V kS physically checked?** For example, a slow ramp with no ball, noting the power at which it starts moving.
