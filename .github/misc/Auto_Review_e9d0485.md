# FTChimera BIOBUZZ autonomous review: Garden Solo Partner

**Commit reviewed:** `origin/main` **e9d0485** ("Jiggle bounded 1.2s, shooter breakaway power floor", Dec 28 17:43 -0800). A re-fetch at the end of the review found no newer commits.

The review ran in a throwaway detached worktree, which has since been deleted. The working checkout was left as it was (`7d80c00`, clean). Nothing was committed or pushed.

## Verdict

**Partner is not match-ready for Jan 10.**

The main blocker shows up when vision works as designed. In a match-clock simulation where the tag is visible from the side the plan expects:

- The garden→loading return stops early, about 5 in short of the loading shoot pose.
- The tree shooter then holds that short position instead of the shoot pose, feeds there, and marks the arrival as unverified. That aborts the control path.
- Every later leg still drives, but builds its path from the wrong side and never shoots again. Result: 2 batches. The robot also finishes unparked next to the west flower, because the park pathfinder (A*) can't route from within about 13 in of a flower or hive base.

Two more problems need a fix or an on-robot check before the event:

- **Hive base contact.** In the geometry model, the robot body overlaps the west hive base on two paths: the garden→loading return that Partner uses in every run (by 1.8 in) and the north-flower outbound from the garden side (by 3.2 in).
- **Aim during the shot.** Auto-align switches the follower to manual drive during every shot. Position hold is lost, and the last turn power keeps being applied through the feed.

With finding 1 and the turn-most gate (finding 5) fixed, the timing below suggests 4 batches (two tips plus buffer) in about 24–26 s. The west flower leg would never start.

## Fix status (re-checked against `main` d80a055)

Team commit **d80a055** ("Fix auto review findings…") addressed most findings. The follow-up fixes below are in the working tree and not yet committed. Full test run after them: `./gradlew :TeamCode:testDebugUnitTest --console=plain --continue` gives 1316 test executions with 0 failures (86 classes; the count includes the `UnitTestAll` duplicates). Before them, d80a055 had 11 failures.

| # | Status | What changed |
|---|---|---|
| 1 | Fixed (d80a055) | `shootingHoldPose` holds the intended pose. `SideSwitchShoot.legStartPose` corrects or rebuilds a leg from the measured pose. Sim: 4 batches by 21.66 s, no abort. |
| 2 | Fixed (d80a055 + follow-up) | d80a055 builds the park path before `cancelPlan` and adds `Field.parkingEscapePath`. Its own new Partner match-clock test still failed: the robot ended unparked at (59.4, 31.7), because escape candidates were sorted by distance from the start only and the route went 161 in via `underHiveSouth`. The follow-up adds candidates from own-half free cells within 24 in and sorts them by detour (start→candidate→park). The west-flower escape is now 75.6 in, and the Partner run ends parked at (15.9, 111.4). New test: `FieldTransitTest.parkingEscapeHeadsTowardTheParkPoseOnOwnHalf`. |
| 3 | Fixed (d80a055) | Control points moved. `HiveBaseClearanceTest` added. |
| 4 | Fixed (d80a055) | Auto-align re-holds (holdX, holdY, aim) in auto. Garden heading set to 69.4°. |
| 5 | Fixed (d80a055) | Exit gate set to 38°. |
| 6 | Fixed (d80a055 + follow-up) | d80a055 switched to the tree settle tolerances. In the follow-up, the Partner tree flower leg (`SideSwitchShoot.flowerIntake`) uses `headingFinish`, so it also writes a heading-finish leg-timing line. |
| 7 | Fixed (d80a055) | Enter at 40, exit at 60, with a hysteresis latch. |
| 8 | Fixed (d80a055) | Stage caps 1850/2250/1100 ms. Stage 3 removed. |
| 9 | Open: team design | d80a055 scales the swing timeouts by distance. The sim still shows `7 swings (6 swing timeouts)`. ±30° × 3 within 1.2 s is near the drivetrain's turn-rate limit. |
| 10 | Resolved by 1 | — |
| 11 | Fixed (d80a055) | Auto lineup timeout capped at 2 s. |
| 12 | Fixed (d80a055) | PartnerPreloads `finallyDo` stows the deployer and stops the intake. |
| 13 | Fixed (follow-up) | The VISION decision waits only while the ArduCam reports `warming`, for at most `VISION_WARMING_GRACE_MS` = 500 ms. The vision leg-timing line now includes `camera=<state>`. New test: `TreeShooterCommandsTest.decisionWaitsBoundedOnlyForTheFirstFrameAfterACameraResume`. |
| 14 | Fixed (follow-up) | The last GardenTwoTip leg is now the runtime `FromShootAnyPosition.NorthFlower`. A new `GardenTwoTipAutoTest` case covers it. |
| 15 | Fixed (follow-up) | `.github/copilot-instructions.md` now uses real paths. Corrected the `PathPlannerOpMode` start-hook comment and the `Common.kt` corridor-heading comment. |
| 16 | Open: team decision | `MAX_LAUNCH_SPEED_RATIO` is 1.5 (changed from 1.25 in 1bd326e, Dec 28). BallFollow calibration constants are still unmeasured. Auto does not use ball follow. |
| 17 | Fixed (follow-up) | `UnitTestAll` now lists all 86 test classes; it had 57. The "Unit Test All" IDE configuration runs only the suite. `MatchOpModeSimulationTest` now covers Garden12 and LoadingSoloAuto. |
| Known failing tests | Fixed (follow-up) | `AutoAimerCalculatorTest` expected values updated for gain 1.10. `IntakeBallPath.generate` now throws on non-finite config values. `Config.numBalls` defaults to 1, matching the javadoc ("one ball"); `BallFollowTestOpMode` already sets 1. The SOTM counter-wheel test now checks table(release pose) × ratio for both wheels: the counter target can drop because the release pose is closer to the goal, on the steep part of the counter table. |

On-robot confirmation for the follow-ups:
- Watch the latched "Park deferred" and "Park path unavailable" lines during a west-flower-time park.
- Check the `heading-finish` leg timing on the flower legs.
- Check `vision … camera=` on each tree decision. A `warming` result means the 500 ms grace expired.
- Check the tree decision and feed-end position errors.

## Findings (ranked)

### Match-losing

**1. The garden return's early stop leads to an unverified-arrival abort, and later legs then run from the wrong position without shooting.**

- **Where:**
  - Early end of the return follow: `DrivetrainCommands.java:138-157, 240-244`, `Common.kt:298-299` (stops at completion ≥0.95 and within 6 in)
  - Garden return call: `SideSwitchShoot.java:158`
  - `shootingHoldPose` holds the robot's **actual** position when it is more than 2 in from the shoot pose: `TreeShooterCommands.java:80-85, 298-304`
  - Arrival-verification check: `TreeShooterCommands.java:444-452`
  - Each leg picks its path from the stored side, not from the robot's pose: `SideSwitchShoot` leg `buildPaths`
- **Trigger:** an alliance tag is seen at the early-stopped loading pose. That is the expected batch-2 case, because the tip model expects to shoot from the loading side after batch 1.
- **Evidence (ideal-tag probe):**

  ```text
  PROBEPHASE t=  8.80 phase SETTLE/LOADING_SHOOT   pose=(54.3, 117.5, 266.8 deg) decision=null err=null warn=Approach endpoint unverified; holding actual position for degraded planned attempt
  legTiming 5: SideSwitch garden return: 2160 ms, completion 0.95 early-end
  legTiming 6: Tree shoot LOADING_SHOOT settle: 1500 ms settled=false
  state position=GARDEN_SHOOT batches=2 intakesDone=[GARDEN] controlPathFailure='Batch attempted without verified arrival at LOADING_SHOOT' lastDecErr=5.131433075768733 lastFeedEndErr=5.1316360931051195
  legTiming 15: From Shoot Garden Pose to Intake Partner Preloads (side-switch): 20 ms, completion 1.00
  inParkZone=false finalPose=(15.752131670366186, 39.08978837826545, 3.9349760859305007)
  ```

  The partner-preload approach path is built from the garden side. Followed from the loading pose, it "completed" in 20 ms, and the robot then swept diagonally across the field.
- **Why it happens:** the early-end comment says "settle absorbs the tail crawl", but `shootingHoldPose` prevents that.
- **Why no-tag runs avoid it:** with no tag, a 5.13 in error is within the 7 in switch tolerance. The robot side-switches, and the arrival verifies.
- **Fix:**
  - Hold the intended shoot pose whenever the error is ≤ `followEarlyEndDistanceIn` (or the 7 in switch tolerance).
  - Add a check at the start of each leg: if the actual pose is more than about 6 in from `poseFor(position)`, rebuild the path from the actual pose or go to park. The `TreeState.java:256` javadoc says "never launch another leg from an invented pose", but nothing enforces it.
  - Add a match-clock Partner sim test where tags are visible.
- **Confidence:** proven in sim and from code. On the robot, check the latched telemetry lines "Tree last shot position error decision/feed-end" and "Tree control-path failure".

**2. Park can't route from near flowers or hive bases, and the plan is cancelled before park is attempted, so the robot ends unparked.**

- **Where:**
  - `PathPlannerOpMode.java:238-239`: `cancelPlan()` runs before `moveToParkZone()`.
  - `Field.java:249-257`: flowers and hive bases are inflated by 13.02 in for path planning.
  - `Field.java:230-241`: the staging pose only moves the robot away from walls.
- **Trigger:** the park trigger fires while the robot is at the west flower, in a switch corridor, or on a crossed path. After the first failure the robot is stopped, so every 0.5 s retry fails too.
- **Evidence:** this line was printed twice:

  ```text
  PROBEDUMP    Park path unavailable = Park unavailable: No body-clear transit route from (15.555491033856255, 39.00452364802368, 3.1672028176212317) to (10.0, 111.5, 0.0)
  ```

  I also tried to plan a park path from every 5th sample point along each path. These had no route:

  | Path | Samples with no park route |
  |---|---|
  | Switch corridors | 12/21 |
  | North flower from garden | 13/21 |
  | Garden G→L return | 5/21 |
  | West flower pose | 1/21 |

- **Fix:** build the park path first, and cancel the plan only if that succeeds. Also let A* start from a blocked cell (for example, by routing via the nearest shoot pose).
- **Confidence:** proven in sim and from code.

**3. The robot body overlaps the west hive base on two Partner paths.**

- **Where:** `FromShootGardenPose.java:30-34, 42-49` and `Common.kt:445, 451, 635-638`. The code comments claim "4.2 in" clearance and "west of x=43.75 until above y=94". Those numbers describe the path centre line, not the robot body.
- **Paths:**
  - **North flower outbound from the garden side.** It runs whenever the loading shot side-switched to garden. The no-tag sim drove it between 16.4 s and 21.4 s.
  - **Garden→loading return.** This is the normal Partner return.
- **Evidence:** a 17×17 in body, rotated to the path heading, sampled along each path:

  ```text
  DEPTH North G->L out               maxPenetration=3.20 in @t=0.78
  DEPTH Garden G->L back             maxPenetration=1.79 in @t=0.58
  ```

  - Blue alliance: 2.75 in and 0.61 in.
  - The north overlap doesn't depend on heading. At t=0.78 the path centre is (55.0, 98.4) at heading 90°, so the body's west edge is at x=46.5. That is inside the base (x 43.75–49.75, y up to 94).
  - The old snap heading and a plain tangent heading also overlap the base (1.97 in and 3.03 in).
- **Fix:** move the `northFlowerFromGarden` and `gardenToLoading` control points away from the base. Add a unit test that checks body-to-base clearance for all 16 delegate paths.
- **Confidence:** proven in the geometry model. Whether the real robot touches the base needs an on-robot check at the base's north-west and north-east corners.

**4. Auto-align puts the follower in manual drive for every shot.**

- **Where:**
  - `Robot.java:604-629`: `setAutoAlign` sets `setTeleOpDrive` when the follower isn't following a path.
  - `Robot.java:293-304`: the update loop then calls `follower.manual`.
  - `Follower.java:125`: manual mode re-applies the same `drivePowers` object every tick.
  - Callers: `TreeShooterCommands.java:344`, `ShooterCommands.java:256-259`, and the lineup extra-settle at `ShooterCommands.java:382`.
- **Effect:** the follower stops holding position, and the last turn power keeps being applied through spin-up and feed.
- **Evidence (sim, frictionless plant):** the transfer started 2.2° past the aim heading, and the heading kept drifting.

  ```text
  PROBETICK t=  3.28 FEED/GARDEN_SHOOT      hdg=  71.6 aim=  69.4 fmode=MANUAL turn=(0.00, 0.00, 0.01) xfer=1.00 upToSpeed=true main=807/0
  FEED summary: 2.44 s, drift 0.40 in, heading 64.6 -> 76.2 deg, aim 69.3 deg, follower=FOLLOW, drivePowers=(0.00, 0.00, 0.01)
  ```

- **Real robot:** it may go the other way. Turn powers of 0.01–0.03 may not move the robot at all. Every shot would then wait out the 2 s align timeout and feed with the warning "feeding without confirmed aim".
- **Fix:** in auto, align by re-holding `(holdX, holdY, aimHeading)`. Also set the shoot-pose headings to the aim bearing: garden is 65° in code against an aim of 69.4°, and loading is 270° against 275.6°.
- **Confidence:** proven from code. On the robot, log heading versus aim during FEED and how often the align timeout fires.

### Time-losing

5. **Turn-most never finishes on its own.** It holds a target exactly 30° from the flower heading, and its exit gate is ≤30° (`DrivetrainCommands.java:345, 485-490`), so it only exits on overshoot or timeout. Sim: `SideSwitch flower: turn-most 2500 ms TIMEOUT, heading err -30 deg`. That costs about 2.5 s on the north flower from loading (180° turn) and on the west flower (115°). **Fix:** set the gate to about 38° (30° plus a margin).
6. **The heading-finish gate after the flower return is very strict:** 0.4°, 0.1 in/s and 0.1 rad/s (`Common.kt:890`, used via `DrivetrainCommands.java:681-690`). It passed in sim, but on the robot it may cost up to 2.5 s per flower leg. **Fix:** use the tree settle tolerances (3°, 5°/s), and add a leg-timing line for this step.
7. **The up-to-speed tolerance is 20 ticks/s with no dwell** (`Common.kt:780`; the comment there still says 40). In sim, the shooter was up to speed at 1.82 s, then read false from 2.12 s to 3.26 s, so about 1.0 s was lost after aligning. **Fix:** use 40 ticks/s with hysteresis. On the robot, log each wheel's velocity error.
8. **The side-switch timeouts don't match its time budget.** The stage timeouts add up to 16.5 s against a 4.7 s budget, and stage 3 re-holds the same pose (up to 2.5 s more). If a switch runs slow, the park trigger can fire inside the corridor, which runs into finding 2. **Fix:** cap the traverse timeout near the budget and remove stage 3.
9. **Most of the jiggle amplitude is lost.** Seven swing targets in 1200 ms leaves 171 ms per swing (`DrivetrainCommands.java:412-413`). Sim: `jiggle 1100 ms, 7 swings (6 swing timeouts)`.
10. **Early stop adds a 1.5 s settle penalty.** The fix for finding 1 removes it.
11. **Plain-leg lineup can cost 10 s plus a 2 s blind wait** (`ShooterCommands.java:347-421`). This only happens when no fresh alliance tag arrives. It affects Garden8, Garden12, Loading8, LoadingPreloads, LoadingSoloAuto and GardenTwoTip, but not Partner. **Fix:** a timeout of about 2 s in auto.

### Medium / low

12. **PartnerPreloads interrupt cleanup is incomplete.** Its `finallyDo` (`SideSwitchShoot.java:507/529`) only releases the camera. It doesn't stow the deployer or stop the intake. In sim, park cancelled the leg at 26.52 s, only 20 ms after the deployer stowed (at path completion 0.5). **Fix:** stow the deployer and stop the intake there, as the flower legs do (`SideSwitchShoot.java:194-195`). The deployer does get stowed at the end of auto (`Intake.stopImmediately`).
13. **The tree vision decision doesn't wait for a fresh frame.** The risk is a missed tag (camera not warmed up yet, so the robot switches sides and loses about 5.6 s), not a false tag. Frames from before the camera resumed are discarded. In sim, the camera warm-up lead was at least 1.0 s on every tree leg. On the robot, log the time from resume to first frame and the frame age at the decision.
14. **GardenTwoTip's last plain north leg builds its path from the declared loading pose.** Low risk: the `FromShootAnyPosition` leg before it always drives to the loading pose.
15. **Stale comments and docs:**
    - `PathPlannerOpMode.java:140-142` says there's no start hook, but BehaviorArchitectures 1.1.0 has `onStart`.
    - The switch corridor is described as "constant heading", but it uses `reversingTangent`.
    - The up-to-speed comment says 40; the code uses 20.
    - The clearance comments from finding 3 are wrong.
    - These paths named in `copilot-instructions.md` don't exist: `.github/skills`, `library/robot`, `tele/TeleOp.java`, `autos/Garden8.java`.
16. **Constants that differ from the review brief:**
    - `MAX_LAUNCH_SPEED_RATIO` is 1.5, not 1.25 (`Common.kt:872`).
    - The up-to-speed tolerance is 20, not 40.
    - The BallFollow area scale is 0.0 (brief says 18), and the minimum target area is 0.01 % (brief says 15 %) (`BallFollowTestOpMode.java:58-65`).
    - Auto doesn't use ball follow. `IntakeBallPath` and `BallFollowController` are only used by `BallFollowTestOpMode`.
17. **Test gaps:**
    - The Partner sim test runs on the TEST clock with no tags, so it never exercises findings 1–3.
    - Garden12 and LoadingSoloAuto have no tests.
    - `UnitTestAll` lists 56 classes. About 29 test classes aren't in it, including the TreeShooterCommands, DrivetrainCommands, PathPlanner, MatchOpModeSimulation and ShootOnMoveSimulation tests.
    - Gradle runs both the suite and the individual classes, so the 9 reported failures are 5 unique tests.

## Partner timing budget (red, match clock)

Times are in seconds. Sim = my match-clock sim runs. Bound = the timeout in code. Guess = my estimate for the real robot.

| Step | Sim | Bound | Guess |
|---|---|---|---|
| Preload approach | 1.06 | 10 | 1.2–1.5 |
| Settle | 0.66 | 1.5 | 0.4–1.0 |
| Vision decision | 0.02 | 0 (no wait) | 0.02 |
| Align + spin-up + feed | 2.44 | 2 + 1.5 + 0.9 | 1.5–4.4 |
| Garden intake (includes 0.7 s dwell) | 2.44 | not checked | 2.5 |
| Garden return G→L | 2.16 (early stop) | 6 | 2.2–3 |
| Loading settle | 1.5 (penalty) | 1.5 | 0.5 after fix |
| Loading feed | 1.52 | 4.4 | 1.2–4.4 |
| North: turn-most | 2.5 (timeout) | 2.5 | 2.5 |
| North: outbound / jiggle / return | ~0.5 / 1.1 / 1.3 | 3.5 / 1.2 / 3.5 | same |
| North: heading gate | ~0 | 2.5 | 0.3–2.5 |
| North: settle + feed | 1.5 | 1.5 + 4.4 | 1.5–2.5 |
| Partner: approach / sweep / return | 1.64 / 0.42 / ~1.8 (est.) | 5 / – / 5 | same |

**Running totals:**

- **Estimated total, finding 1 fixed:**
  - About 11.9 s through the loading feed.
  - About 19–22 s after the north flower.
  - About 24.5–28 s after the partner preloads.
- **Park trigger:** fires when remaining time ≤ park estimate + 0.7 s (the estimate falls back to 5 s when no route is found), so around 24–26 s. The west flower leg never starts.
- **No-tag sim:**
  - The side switch ran from 10.34 s to 15.02 s.
  - At 21.80 s the shooter logged `No time to side switch, feed and park; blind batch from current side`.
  - 3 batches, parked at (15.9, 111.3).

## Checked and found correct

- **Hive lineup:** the plain-leg lineup only counts frames captured after the lineup started (system clock), the extra wait reads no tags, and the camera is released on every exit.
- **Side switch:**
  - The decision table and the time-budget check both work on the match clock.
  - Arrival error after the switch was 0.012 in.
  - Body clearance in the corridor is 1.38 / 1.50 in: tight but clear.
- **Leg building:** all 16 delegate paths built for both alliances, and no leg-path failure occurred.
- **Flower sequence:**
  - The deployer is lowered during the turn and raised only after the return turn.
  - The flower legs' `finallyDo` stows the deployer.
  - The 1.2 s jiggle limit held (1100 ms).
  - Turn-most is skipped when the turn is under 30°.
- **Plan logic:** `Plan.sequence` skips ANY legs, and the intake write-back happens only when a leg finishes normally.
- **Vision:**
  - Frames from before the camera resumed are discarded, and wrong-alliance tags are excluded.
  - Vision portal closing and post-stop handling are in place.
  - The Limelight order (poll rate → pipeline → start) and the 10-attempt retry cap are correct.
- **Park from reachable positions:** worked for red, ending at (15.9, 111.3), and for blue, ending at (125.6, 30.1).
- **Known open items, status confirmed:**
  - Shooter characterization constants: kS values 0.144501 and 3.15347 are still in the code.
  - Branches `bug-fixes-dec13`, `bug-fixes-dec13-merge` and `sim/solversscope-simauto` still exist.
  - The unverified field anchors (44, 121) and (64, 128, −90) are still in the code.

### Known failing tests

These are exactly the 5 unique failures expected. The full run printed "1042 tests completed, 9 failed".

- **`IntakeBallPathTest.conservativeDefaultsPlanOnlyOneBall`:** "expected:<1> but was:<2>". `numBalls` defaults to 4.
- **`IntakeBallPathTest.nanThresholdCannotBypassSafetyGates`:** "Expected exception: java.lang.IllegalArgumentException". A NaN `minConfidence` slips past the `<` comparison. This is a real bug, but only in BallFollow.
- **`AutoAimerCalculatorTest` (two tests):** "expected:<5.993387850175452> but was:<5.925077012161172>" and "expected:<0.28979745700413434> but was:<0.3581082950184136>". The expected values assume the old inheritance gain of 0.9; the code now uses 1.10. The ratio of the sines of the two angles (1.226) matches 33/27 (1.222), the ratio of the inherited sideways speeds (33 vs 27 in/s).
- **`ShootOnMoveSimulationTest`:** "coupled solve must move COUNTER wheel target the same way". I didn't trace the cause. Shoot-on-the-move is off in auto.

## Probe code (core part; the probe files were throwaway and are deleted)

```java
com.pedropathing.math.Pose p = path.get(t);   // t = i/100
double[][] o = {{-8.5,-8.5},{8.5,-8.5},{8.5,8.5},{-8.5,8.5}};
c[j] = new Coordinate(p.x()+o[j][0]*cos-o[j][1]*sin, p.y()+o[j][0]*sin+o[j][1]*cos);
if (body.intersects(bases)) { Envelope env = body.intersection(bases).getEnvelopeInternal();
    depth = Math.min(env.getWidth(), env.getHeight()); }
robot.field.generateParkingPath(Pose.fromPedro(...), park);  // every 5th sample, count throws
```

The Partner probe ran `GardenSoloAutoPartner` in `RobotTestRig` on the AUTONOMOUS (match) clock. Its stub vision showed a tag only from the side that `TreeState.predictHiveState(attemptedBatches())` predicts. It printed `PROBETICK` and `PROBEPHASE` lines every tick.

## Questions for the team

1. Are the hive base rectangles in code the true physical footprint? Is about 1.4 in of clearance in the switch corridor acceptable?
2. Should "alliance tag" include both of your tag clusters (audience side and opposite side)?
3. Was the early stop meant to rely on the settle phase closing the gap? The answer decides the fix for finding 1.
4. Are the 65° and 270° shoot headings deliberate?
5. Is the smaller jiggle amplitude acceptable?
6. Is the garden-corner wall overlap in the model (up to 10.8 in) a deliberate push into the corner?
7. `Auto_Plan.md` says not to drive under the hive and to pause feeding on a tip. Does that still apply?
8. Is the west flower leg expected to run at all?
