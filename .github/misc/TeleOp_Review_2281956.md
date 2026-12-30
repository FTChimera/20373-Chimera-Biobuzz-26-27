# FTChimera BIOBUZZ TeleOp review: MainTeleOp

**Commit reviewed:** `origin/main` **2281956** ("Voltage compensation review report (shooter + drivetrain) at 586f767").

The review started at **586f767**. Two commits from the voltage-compensation work landed during it:
- **022e0b8**: Shooter, SmartFlywheel and the flywheel controller now share one hub-voltage sweep per loop.
- **2281956**: the voltage review report.

`MainTeleOp`, `Controls`, `Robot`, `Lights` and `Vision` are byte-identical between 586f767 and 2281956. The shooter files changed and were re-measured at 2281956. All line numbers below are at 2281956 unless marked otherwise.

**Fix commits (on top of 2281956):**
- **9de9d47**: Prism per-loop I2C resend removed; TeleOp stop no longer resets the alliance unless the match is over.
- **75d4d52**: `Loop dt` telemetry with a 1 s max.

**Scope:** MainTeleOp (both controller variants) and everything it calls: Controls, Robot, mechanisms, the Pedro wrapper, OpModeStorage, BA v1.1.0 (cmd1), FTCUtils 0.1.4, Pedro 3.0.2 and SDK 12.0.0, the last four decompiled. CommandTeleOp and StreamTeleOp are deprecated and were not reviewed. They share Robot, Lights and Shooter, so they get fixes F1 and F2 (F1 only changes MainTeleOp; F2 changes Lights).

## Verdict

**MainTeleOp is match-usable, with one match-losing bug now fixed. Loop time is dominated by hub round trips, not CPU.**

- **Match-losing, fixed.** Every TeleOp stop reset the stored alliance to RED and the pose to the garden start. That included a stop during INIT (wrong controller variant picked, then switched) and a mid-match restart. The next INIT then drove as RED: for BLUE, field-centric sticks are reversed, and aim and park target the wrong side.
- **Lag.**
  - CPU is negligible: `robot.update()` costs 2.6–2.8 µs with debug off and 13.6–15 µs with debug on (desktop JVM, warmed).
  - The time goes to blocking hub transactions on the loop thread. Before the fixes, SMART mode while driving was an estimated **~40–50 ms/loop**. The biggest item, fixed here, was the Prism lights re-sending every animation slot over I2C on every loop. That starts at the first driver light event and lasts the rest of the match.
  - That matches the Dec 26 report ("kept driving the old vector … throughout match"), but this is an inference. It has not been measured on the robot.
- **No stale-vector bug.** The sticks are sampled and a new vector is written every loop. The only places the robot ignores the sticks are by design: park HOLD with neutral sticks, and the auto-park FOLLOW leg (question Q2).
- **Still open (proposed, not applied):**
  - repeated shooter velocity reads: 1–4 bulk reads per loop
  - 2 uncached battery reads per loop
  - the endgame park A* on the loop thread every 0.5 s
  - Limelight HTTP calls on the loop thread, for results nothing uses
  - debug telemetry on in matches

**Before Jan 10, on the robot:** read the new `Loop dt` line (last loop and 1 s max) in four situations:
1. idle;
2. SMART with Y held while driving;
3. after a few light events;
4. during the last 12 s.

Compare against the budget table below.

## Fix status

| # | Status | What changed |
|---|---|---|
| F1 | **Fixed (9de9d47)** | `MainTeleOp.recordStopInStorage()`. A stop before START leaves storage untouched. A stop with more than `Constants.TeleOp.END_MATCH_WINDOW_SEC` (10 s) left keeps the alliance and saves the pose. Otherwise `OpModeStorage.endMatch()` runs as before. Tests in `MatchOpModeSimulationTest`: `teleOpStoppedDuringInitLeavesStoredMatchUntouched` (new; also re-INITs and checks BLUE and the pose), a mid-match stop in `teleOpRunsRealInputsAndStopsEveryMotorOnDriverStop`, and a full-length end of match in `teleOpDoesNotSelfStopWhenMatchTimerRunsOut`. |
| F2 | **Fixed (9de9d47)** | `Lights.update()` no longer calls `prism.updateAllAnimations()`. New `LightsTest` (mock Prism): there is no Prism traffic on steady-state loops. |
| F3 | Proposed | Shooter velocity re-reads (bulk reads). |
| F4 | Partly fixed by the team (022e0b8) | Flywheel battery reads went from 4.13 to 2.13 per loop (measured). Proposal: use the 300 ms cached battery value. |
| F5 | Proposed | Endgame A* park estimate on the loop thread. |
| F6 | Proposed / question | Limelight HTTP on the loop thread; results unused. |
| F7 | Question | `robot.debug = true` in matches. |
| F8 | **Added (75d4d52)** | `Loop dt` telemetry: last loop and worst loop of the last full second, also with debug off. Covered by an assertion in `teleOpRunsRealInputsAndStopsEveryMotorOnDriverStop`. |
| C1–C3 | Cosmetic, proposed | See below. |

The new tests fail on 2281956 without the fixes. Checked by reverting `MainTeleOp.java` and `Lights.java`:
- `LightsTest.steadyStateUpdatesSendNothingToThePrism` (`NoInteractionsWanted`)
- `teleOpRunsRealInputsAndStopsEveryMotorOnDriverStop`
- `teleOpStoppedDuringInitLeavesStoredMatchUntouched`

## Findings (ranked)

### Match-losing

**F1. Any TeleOp stop reset the alliance to RED and the pose to the garden start. FIXED (9de9d47). Confidence: high (bug); medium (the 10 s window, see Q1).**

- **Where:** `MainTeleOp.java:311-332` (`cleanup()`, called from `onStop()`) called `OpModeStorage.endMatch()` unconditionally. `OpModeStorage.java:188-204` then sets the alliance to RED, re-mirrors the poses, resets the pose to the garden start, sets matchState OFF and `initialized` false.
- **Trigger:**
  - **Stop during INIT.** Every competition auto preselects `MainTeleOp.NAME`, which is the One Controller variant (`MainTeleOp.java:33`). A two-driver team that INITs it and then switches to "Two Controllers" stops it during INIT. BA calls `onStop` on an INIT stop (ArchitecturalOpMode javadoc: "stop during init … onStop runs exactly once").
  - **Mid-match restart.** A crash, a DS disconnect or a driver STOP, followed by a re-INIT and START.
- **Evidence:**
  - The re-INIT reads storage: `createRobot()` uses `OpModeStorage.allianceColor.get()` and `OpModeStorage.pose.get()` (`MainTeleOp.java:73-76`).
  - Field-centric drive applies the alliance offset: `Robot.setTeleOpDrive` → `DriveVector.fieldCentric(heading, alliance)`, with an offset of 0° for RED and 180° for BLUE (FTCUtils core 0.1.4, `DriveVector.java:118-121`). A BLUE robot re-INIT'd as RED therefore has its translation sticks reversed.
  - The pose jumps to the garden start, so aim, auto-park and the hive state are wrong until the driver re-zeros a corner.
  - Sim reproduction: the new test fails on 2281956 with the stored alliance RED after an INIT stop.
- **Fix applied** (`recordStopInStorage()`):
  - Never started: nothing changes.
  - Started, with more than 10 s left on the TeleOp timer: `setEndVals(robot.getPose())`. The alliance is kept, and the restart resumes from the current pose.
  - Otherwise: `endMatch()`, unchanged.
  - The 10 s window also covers a START pressed up to 10 s late.
- **Residual, by design (Q1):**
  - A restarted TeleOp's 2:00 timer starts at its own START. FLASH_RED, the one-minute lights and auto-park fire late relative to the real match.
  - Its stop at the real match end usually has more than 10 s left, so the alliance is not reset to RED. The next match keeps the previous alliance unless Config is run.

### Lag / time-losing

The cost estimates use about 2 ms per hub transaction (gm0 "SDK communication"; Control Hub UART; the Expansion Hub over RS-485 is similar or slower), and I2C needs several transactions. The robot configuration (which hub hosts which device) is not in the repo, so these are per-loop estimates. Call counts are measured in the sim (`OpModeRunner` + `RobotTestRig`, 20 ms ticks, counting fake-device calls).

**F2. The Prism re-sent every animation slot over I2C on every loop. FIXED (9de9d47). Confidence: high (calls), medium (ms).**

- **Where:** `Lights.java:117-122` called `prism.updateAllAnimations()` every loop.
  - That method is `GoBildaPrismDriver.java:349-356`. It calls `updateAnimationOverI2C` on every non-null slot: brightness, start and stop writes plus 1–6 animation-specific writes (`PrismAnimations.java:199-207`).
- **Trigger:** the first driver event that plays a light animation: intake toggle, deployer, eject, shoot, panic, reverse, park, or re-zero.
  - While the event runs: 6–9 writes per loop (Pulse 6, Blink, Sparkle 7, Police 8, SineWave 9).
  - After it expires, `clearEventAnimation()` inserts a transparent Solid, which costs 4 writes per loop.
  - Only a transition into the OFF base (`clearAllAnimations`) nulls the slot. Artboard loads (green, one-minute, flash-red) do not.
  - With the shooter idle the base stays OFF and does not transition, so the slot persists for most of the match.
- **Cost:** about 8–18 ms per loop, every loop, from the first event onward. This is the best match for "throughout match".
- **Fix:** removed the per-loop resend. The Prism renders its layers on the device, and every write path already sends once: `insertAndUpdateAnimation`, the artboard load, and clear. Nothing else used `updateAllAnimations`. The configurator calls `updateAnimationFromIndex` itself.
- **Risk:** if the Prism browns out and reboots mid-match, the code-inserted layers are no longer replayed (artboards persist on the device). The next event or status change re-sends them.

**F3. Shooter velocity is read 2–8 times per loop, forcing extra bulk reads. PROPOSED. Confidence: high (counts), medium (ms).**

- **Where:**
  - The hubs run AUTO bulk caching (`Robot.java:213`). In AUTO mode, reading a channel a second time issues a new bulk read.
  - Reads per loop:
    - `MainTeleOp.java:233` → `Shooter.upToSpeed()` (`Shooter.java:235-251`, both wheels; only when the target is non-zero)
    - `Shooter.update()` → `SmartFlywheel.update()` (`SmartFlywheel.java:101-103`)
    - `Robot.lightsControl()` → `shooter.upToSpeed()` again (`Robot.java:1287`)
    - the debug string (`Shooter.java:291-294`)
- **Measured** `getVelocity` calls per loop (main + counter):

  | Shooter mode | Debug off | Debug on |
  |---|---|---|
  | OFF | 2 | 4 |
  | SMART (Y held) | 6 | 8 |

  That is 1, 2, 3 or 4 bulk reads per loop on the shooter's hub, about 2–8 ms.
- **Side effect:** `upToSpeed()` also advances the hysteresis latch twice per loop. That is harmless, but it means the lights and the gate both mutate the same latch.
- **Proposed fix:**
  - Read both velocities once in `Shooter.update()`. Store them in `SmartFlywheel` (e.g. `lastMeasuredTicksPerSecond`) and update the latch there.
  - Make `upToSpeed()` a getter of the latch, and have the debug string print the stored values.
  - The outtake gate then uses a measurement that is at most one loop old. Today's gate reads before `shooter.update()` anyway.
  - Alternative: MANUAL bulk caching with one `clearBulkCache()` at the top of `Robot.update()`.
- **Not applied:** `Shooter` and `SmartFlywheel` were being edited by the voltage work (022e0b8) during this review. It is a follow-up for whoever owns those files (Q10).

**F4. Two uncached battery ADC reads per loop for flywheel compensation. PARTLY FIXED by the team (022e0b8). PROPOSED. Confidence: high.**

- **Measured:** 4.13 reads per loop at 586f767 and 2.13 at 2281956, in every shooter state including OFF.
  - Of that, 0.13 is `Robot.getBatteryVoltage()`, which has a 300 ms cache (`Common.kt:1150`).
  - `LynxVoltageSensor.getVoltage()` is one uncached `LynxGetADCCommand` round trip (SDK decompile).
- **Remaining cost:** about 4 ms per loop.
- **Proposal:** supply the shooter with `Robot.getBatteryVoltage()` (cached), which brings it to about 0.13 reads per loop. Or skip the read in the zero-target deadband. This is the same as `VoltageComp_Review_586f767.md` Q4; it is not duplicated here.

**F5. The endgame park estimate runs A* on the loop thread every 0.5 s for the last 12 s. PROPOSED. Confidence: medium (unmeasured on the Control Hub).**

- **Where:**
  - `MainTeleOp.java:163` → `Robot.shouldPark()` → `parkTimeEstimateSeconds()` (`Robot.java:964-977`), which is cached for `ESTIMATE_REFRESH_SEC` = 0.5 within `ESTIMATE_WINDOW_SEC` = 12 (`Common.kt:1159-1160`).
  - It calls `parkTimeEstimateSecondsFrom` → `field.generateParkingPath` (A*), plus `parkingStagingPose`.
  - On trigger, `moveToParkZone()` and `ParkingCommand.beginApproach()` each run A* again.
- **Measured** in the sim (desktop JVM, warmed), per estimate call by start pose:

  | Start pose | Time per call |
  |---|---|
  | (30,120) | 0.87 ms |
  | (20,72) | 0.96 ms |
  | (40,30) | 3.5 ms |
  | (72,72) | 4.6 ms |
  | (120,72) | 4.9 ms |
  | (110,20) | 9.7 ms |

  - In a full-match sim, the last 12 s show a spike every 25 loops: 2–3.5 ms warm, and 75 ms on the first (cold) call. At 586f767 it was 129 ms cold, then 12–23 ms.
  - The first 108 s have a maximum of 7.5 ms.
- **On the Control Hub (Cortex-A53, ART):** likely 5–20× slower, so roughly 10–100+ ms stalls twice per second in the final 12 s. During a stall the previous drive vector keeps running.
  - In a real match the auto has already run A* in the same app process, so the cold first-call cost is mostly prepaid.
- **Proposed fixes** (design choice, Q3):
  - Skip the recompute when the pose has moved less than about 2 in and 5° since the last one (stationary while shooting).
  - Use a cheaper straight-line × detour estimate in TeleOp.
  - Raise `ESTIMATE_REFRESH_SEC`.
  - Verify with the `Loop dt` max during the last 12 s.

**F6. Limelight HTTP on the loop thread, and nothing consumes its results. PROPOSED / question. Confidence: medium.**

- **Where:**
  - `Vision.start()` (`Vision.java:427-429`, run by `robot.start()` on the first TeleOp loop) always makes one `pipelineSwitch` POST.
  - `Vision.update()` → `ensureDetectorPipeline` (`Vision.java:524-545`) retries every 750 ms, up to 10 times (`PIPELINE_SWITCH_MAX_ATTEMPTS`, `Vision.java:95`), while the reported pipeline does not match, which includes having no result.
  - SDK `Limelight3A.pipelineSwitch` is a blocking POST with a 100 ms connect timeout and a **15 000 ms read timeout** (decompiled).
- **Trigger:**
  - Limelight unplugged: up to 10 stalls of about 100 ms or less in the first 7.5 s.
  - Limelight that accepts TCP but does not answer (booting or hung): each POST can block up to 15 s. This is unlikely but would be match-losing.
- **Evidence that the results are unused:** nothing in match code reads `vision.getLatestResult()` or calls `AutoAimerCalculator.updateLimelight`; the only reader is Vision's own pipeline check. The SDK still polls at 100 Hz on a background thread (CPU and USB-Ethernet load on the hub).
- **Proposal:** do not start the Limelight in TeleOp (or anywhere) until something consumes it. Or move the switch off the loop thread. Q8.

**F7. Debug telemetry is on in matches. Question. Confidence: high.**

- **Where:** `MainTeleOp.java:64` sets `robot.debug = true`. `Robot.debug()` (`Robot.java:417-430`) adds about 10 multi-line strings per loop, plus `getPose()`, `String.format` and the follower debug, and causes one extra shooter bulk read (F3).
- **Measured:** `robot.update()` costs 13.6–15 µs with debug vs 2.6–2.8 µs without (desktop). Estimated 0.2–0.5 ms CPU on the hub, plus about 2 ms for the bulk read, plus a larger Dashboard packet.
- **Note:** debug already shows the raw last-loop `Dt` (`Robot.java:418`). The new `Loop dt` line (F8) keeps a loop-time readout if debug is turned off.

### Cosmetic / low

- **C1. Two telemetry updates per loop.**
  - **Where:** `MainTeleOp.java:106` calls `robot.telemetry.update()`, and `ArchitecturalOpMode` calls `telemetry.update()` again after `onLoop`. The second call has no new items.
  - **Effect:** the SDK transmits at most every 250 ms, so this is nearly free. If the 250 ms boundary falls between the two calls, a blank frame can be sent. The chance is about (gap between the calls)/(loop period), well under 1%.
  - **Proposal:** keep the one MultipleTelemetry update and let the base update stay empty, or drop the line. Not applied, because the RecordingTelemetry-based tests count updates.
  - **Confidence:** medium.
- **C2. A comment in `Controls.kt:120-123` is wrong.** It says the left-stick button is "free in both one- and two-controller modes". In one-controller mode it is a click on the drive stick (see Q6).
- **C3. Field-centric uses the previous loop's heading.** `setTeleOpDrive` (`Robot.java:582`) runs before `follower.update()` reads the Pinpoint. Turning at 360°/s with 45 ms loops skews translation by up to about 16°. This shrinks as loop time drops. No change proposed.

## Lag budget per loop (estimates; Control Hub not measured)

Assumes about 2 ms per hub transaction. Calls per loop are measured in the sim at 2281956. The scenario is SMART with Y held while driving, after at least one light event.

| Item | Where | Calls / loop (sim) | Before (586f767) | At 2281956 | After 9de9d47 | After proposals |
|---|---|---|---|---|---|---|
| Drive motor writes | Pedro `CachedMotor` (0.01 threshold, sign flip) | 0–4 | 0–8 ms | same | same | same |
| Pinpoint read | `follower.update` | 1 I2C read | ~3–7 ms | same | same | same |
| Battery, Robot cache | `Robot.java:476` (300 ms) | 0.13 | ~0.3 ms | same | same | same |
| Battery, flywheels | `SmartFlywheel` / controller | 4.13 → 2.13 | ~8 ms | ~4 ms | ~4 ms | ~0 (F4) |
| Shooter-hub bulk reads | F3 | 4 (3 with debug off) | ~6–8 ms | same | same | ~2 ms (F3) |
| Flywheel motor writes | `CachedMotor` 0.005 | ~2 (PID output moves) | ~4 ms | same | same | same |
| Intake / transfer / deployer | change-only; servo LastKnown | ~0 | ~0 | ~0 | ~0 | ~0 |
| Prism | F2 | 4 (6–9 during an event) | ~8–18 ms | same | **0** | 0 |
| Debug CPU + Dashboard | F7 | — | ~0.5 ms | same | same | ~0 (debug off) |
| Main TeleOp CPU | `onLoop` without debug | — | <0.1 ms | same | same | same |
| **Total (steady)** | | | **~37–54 ms** | **~33–50 ms** | **~25–32 ms** | **~13–20 ms** |
| Endgame A* spike | F5, every 0.5 s, last 12 s | 1 A* | +10–100+ ms (est.) | same | same | rare / small |
| Limelight POST | F6, first loop + ≤10 retries | 0–1 | 0.1 s … 15 s worst | same | same | 0 |

In the sim, `onLoop` median is 0.016–0.020 ms with debug off and 0.033–0.094 ms with debug on (desktop JVM). CPU is not the bottleneck.

## Checked and correct

- **Loop order** (`Robot.java:288-361`): clock → battery (cached) → drive dispatch → vision (cached `getLatestResult`) → auto-aim (one SOTM solve) → park command → `follower.update` (Pinpoint read, then motor writes) → smart intake/shooter → mechanism updates → lights → debug. The sticks are sampled once in `driveLoop` (`MainTeleOp.java:204-220`) before `robot.update()`.
- **No stale drive vector outside park.** A new `DriveVector` is built and written every loop.
  - Park HOLD with neutral sticks keeps the endpoint. Sticks or Y cancel it (`MainTeleOp.java:214-218`).
  - During the auto-park FOLLOW the sticks are ignored by design (`Robot.java:578`; Q2).
- **Bindings and edges:**
  - The cmd1 scheduler polls triggers and runs `runOnce` bindings in the same tick.
  - Nothing ticks during INIT (BA `ArchitecturalOpMode`), so a button held through START gives no edge.
  - `Controls.clearEdges()` runs at the end of every loop.
- **No scheduler or binding leak across OpModes:** each OpMode instance has its own manager and scheduler, and `invalidateAll` runs before `onStop`. `DrivetrainCommands.setMaxPowerOnFly` restores the speed on end.
- **Intake and feed controls:**
  - The intake toggle starts ON (`Controls.kt:77`; `MainTeleOp.java:66`).
  - Eject restores FULL_POWER or IDLE from the toggle (`MainTeleOp.java:135-140`).
  - The deployer starts stowed (`Controls.kt:96`). Re-asserting it every loop is free, because the SDK servo controller only sends on change.
  - The feed triggers use a strict `> 0.5` (`Controls.kt:100-108`; `Common.kt:1215`).
- **Shooter priority** is REVERSE > PANIC > SMART > OFF. The override end methods run before the winner is applied (`MainTeleOp.java:268-273`). EJECT beats auto-fire, slow and burst.
- **RT burst:** gated on speed at entry, not cut by each ball's speed dip, and ended by release, mode change, eject or a zero target. An existing sim test covers this.
- **Auto-fire gates:** previous mode is SMART, the up-to-speed latch has hysteresis, the heading check uses the heading predicted at release, and there is a heading-rate gate.
- **Drive and trims:**
  - SOTM `useSotm` is stored, defaults off, and is shown in Preflight.
  - Drive scale is 0.7 with a 0.1 deadband, and the SOTM drive cap applies while aligning.
  - There is no separate driver slow mode.
  - Trims: speed ±2% per press clamped to ±100%, bound only with two controllers; heading ±1° clamped to ±10°; reset on R3. All are edge-triggered, and new trims start each OpMode.
- **Endgame:**
  - FLASH_RED shows at ≤7 s left (`Robot.java:1284`), and the one-minute artboard window is correct.
  - TeleOp has no timer self-stop (sim test past 120 s).
  - Park: dpad-down wins over dpad-up and suppresses automatic retries; retries are spaced by the retry interval; the `isFeeding` guard applies only to automatic park; a short follow is re-requested.
- **Vision in TeleOp:** the ArduCam is demand-gated (stopped all TeleOp); the portal guard closes leaked portals; the Limelight retry cap is 10 per mismatch episode.
- **Parking rules:** LEAVE is auto-only, so TeleOp correctly has none. TeleOp park only needs partial overlap of the loading zone (`Ranking_Points.md`).
- **CPU details:** `DriverTrims.telemetryString` takes 0.6 µs; one `DriveVector` allocation per loop; `getPower()` is SDK-cached.
- **Voltage (022e0b8):** one sweep per `Shooter.update()`, measured at 2.13 reads per loop.

## Tests

- **Coverage.**
  - `ControlsTest` (7 tests) covers binding map, toggle initial states, trigger threshold, one-controller mapping and trim gating.
  - `MainTeleOpTest` covers only `headingReady`.
  - `MatchOpModeSimulationTest` runs the real MainTeleOp:
    - inputs reach the hardware, and the driver stop shuts everything down;
    - no self-stop at 120 s;
    - RT burst vs an infeasible target;
    - INIT stop and re-INIT (new);
    - mid-match and end-of-match storage (new);
    - the `Loop dt` line (new).
  - `RobotParkingTest` (17 tests) covers the park logic in Robot.
  - `LightsTest` (new) is the first test of the real `Lights` (the sim uses `StubLights`).
- **Gaps (not added):**
  - auto-park trigger and cancel through the TeleOp loop;
  - panic/reverse/eject transitions asserted one by one;
  - one-controller end-to-end in the sim;
  - a per-loop hardware-call budget test, which would need call-counting fakes.
- **Validation at 75d4d52** (2281956 + fixes):
  - `./gradlew :TeamCode:testDebugUnitTest --console=plain --continue`: 1354 tests, **6 failed**. These are three pre-existing auto/geometry tests, each run twice via `UnitTestAll`. They fail identically without these commits:
    - `UtilityPosesTest.partnerSweepRowGeometry` (expected 8.5, was 9.2)
    - `HiveBaseClearanceTest.allDelegatePathsClearHiveBasesWithWholeBody` (garden→loading return clearance −2.52 in)
    - `MatchOpModeSimulationTest.loadingSoloRunsPlannedLegsFeedsAndParksAtParkStop` (3 of 4 batches)

    They date from the 1ad38c6 pose and table edits and are out of TeleOp scope.
  - `./gradlew :TeamCode:assembleDebug --console=plain`: passed.
  - `./gradlew :TeamCode:lint --console=plain`: passed.

## On-robot validation

1. **INIT-stop check.** Set BLUE in Config. INIT TeleOp One Controller, STOP, then INIT Two Controllers. Preflight or the debug block should show BLUE. Push the left stick toward the far wall: the robot should move away from the BLUE driver.
2. **Mid-match restart.** Run TeleOp for 20 s, STOP and re-INIT. The pose should stay where the robot is, not jump to the garden start.
3. **Loop time.** Read `Loop dt` idle, in SMART with Y held while driving, after several light events, and in the last 12 s with auto-park armed. A steady max above about 40 ms, or spikes in the endgame, means F3–F5 should be done before Jan 10.
4. **Lights.** After the per-loop resend was removed, check that each event animation still plays and clears, and that flash-red and the one-minute artboards still show.

## Questions for the team

1. **Q1. End-of-match reset.** Is 10 s right for `END_MATCH_WINDOW_SEC`? And should TeleOp ever reset the alliance to RED? Never resetting would make Config/Preflight the only alliance source, and would also cover the "restart, then run to the real end" case. Alternatively, store the TeleOp START time so a restart keeps the match clock (lights, auto-park).
2. **Q2. Auto-park FOLLOW ignores the sticks.** Only gamepad1 dpad-down cancels (`MainTeleOp.java:154-155`; `Robot.java:578`). Should strong stick input cancel it, as it does in HOLD?
3. **Q3. Auto-park when already partly in the zone.** PARK needs only partial overlap, but auto-park still drives to the exact pose. Should it skip when already overlapping? And which F5 option: a pose-delta skip, a cheaper estimate, or a slower refresh?
4. **Q4. LT slow feed is not gated by the shooter state** (`MainTeleOp.java:264`). It feeds even with the shooter OFF. Is that intended (indexing), or should it require SMART?
5. **Q5. Speed trim at −100%.** It makes the target 0 (`DriverTrims.applySpeedTrim`), which silently blocks every feed. It takes 50 presses. Should it be capped at about ±20%?
6. **Q6. One-controller stick clicks.** Reverse-outtake is on L3 and trim reset on R3, both drive-stick clicks (`Controls.kt:124,150`). That invites accidental presses while driving, and speed trim is unbound there. Move them?
7. **Q7. Debug telemetry.** Keep `robot.debug = true` (`MainTeleOp.java:64`) in matches? (F7)
8. **Q8. Limelight.** Nothing consumes its results. Stop starting it in TeleOp, or move `pipelineSwitch` off the loop thread? (F6)
9. **Q9. Manual brake off.** TeleOp sets FLOAT on zero power (`MainTeleOp.java:65`), so the robot coasts and can be pushed. Is that intended?
10. **Q10. Shooter refactors.** Now that 022e0b8 has landed, may F3 (single velocity read and latch getter) and F4 (cached battery supplier) change `Shooter` and `SmartFlywheel`? Who owns them?
11. **Q11. Gamepad 2 re-pair.** Start+B toggles the deployer (start) and pulses panic (B) mid-match. Is that acceptable, or should these be gated?
