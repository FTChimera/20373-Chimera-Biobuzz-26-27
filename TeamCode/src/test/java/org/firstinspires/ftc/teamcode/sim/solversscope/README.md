# SolversScope simAuto slice (branch `sim/solversscope-simauto`)

First slice of the Level 2 port: run a real auto headlessly and write
the run as a PsiKit `.rlog` that SolversScope opens as a robot-code
sim log. No production code is touched — everything here lives in
`TeamCode/src/test`, next to the existing ftcsim rig.

## What slice 1 does

`GardenSoloSimAutoTest` runs the Plan-version Garden Solo auto in the
JUnit rig (`RobotTestRig` + `OpModeRunner`, the same setup as
`GardenSoloAutoSimulationTest`) and samples the true pose every 20 ms
tick into `TeamCode/build/sim/GardenSoloAuto.rlog` — the layout
23511's `simAuto` uses (`<Class>.rlog`).

Why Garden Solo: single robot, no partner, and the rig already runs
it end to end. The slice only adds pose sampling, so a failure here
means the log is wrong, not the auto.

## What the log contains (slice 1)

Two keys — the minimum SolversScope needs to draw the run:

| Key | Type | Content |
| --- | --- | --- |
| `RealOutputs/Field/Robot` | `struct:Pose2d` | True pose, meters, FTC frame. This one key is what makes SolversScope apply its sim layout (3D + 2D field with the robot) and play from START. |
| `RealOutputs/Auto/leg` | `string` | `INIT`, then `START`. SolversScope plays from the first `START`. |

Plus the struct schemas PsiKit writes, as `/.schema/struct:Pose2d`
(and `Translation2d`, `Rotation2d`) with type `structschema`.

## How the pieces fit

- `RlogWriter` — minimal RLOG revision 2 writer (big-endian; file
  revision byte, then `[0x00][double]` cycles with `[0x01]` key defs
  and `[0x02]` value updates). Written directly from PsiKit's
  `RLOGEncoder` and SolversScope's `RLOGDecoder`; no PsiKit
  dependency, so the slice adds zero dependencies and works under the
  kotlinc+javac harness with no Gradle.
- `PedroToFtc` — Pedro pose (inches, corner origin, +X to the
  audience's right, +Y away from the audience) to SolversScope's FTC
  frame (meters, center origin, +X toward the audience, +Y toward
  the blue wall): `xFtc = C - yPedro`, `yFtc = xPedro - C`,
  `hFtc = hPedro + PI/2`, with `C = 70.75` in for Chimera's 141.5 in
  field. Same formula as NextFTC's Pedro docs.
- `SimAutoLog` — owns the writer and the keys; `cycle()` per tick,
  `robotPose()` per tick, `leg()` on change. Output path:
  `<repo>/TeamCode/build/sim/<Auto>.rlog`, overridable with the
  `solversscope.sim.logDir` system property.

## How to use it

Run the harness; the test runs with the suite and prints the log
path (`SolversScope sim log: ...`). Then in SolversScope: File → Open
Log(s)… and pick `TeamCode/build/sim/GardenSoloAuto.rlog`. With no
field tabs configured it applies the sim layout; the robot should
drive the Garden Solo route from the blue garden start. First open
it will be a gray model (no Chimera CAD yet — Level 1); "Use Default
Robot" is fine for checking the route.

## What is NOT in slice 1 (next slices)

- Auto Check keys: `RealOutputs/Sim/Launch/count`,
  `RealOutputs/Field/Pollen`, `Sim/Pollen/transitions/*` — needs a
  ball-flight model in the rig (ftcsim has no balls). Without them,
  Auto Check stays empty and shots are not re-flown.
- `RealOutputs/Field/RobotBelief` (ghost), HIVE poses, components
  (`RealOutputs/Field/RobotComponents`), mechanism graphs.
- Chimera CAD as `.glb` (Level 1) and the hood as a moving component.
- The Gradle `simAuto` task (`./gradlew :TeamCode:simAuto
  -Pauto=GardenSoloAuto`) for Shlok's Mac — the JUnit test here is
  the task's body; the Gradle wiring is a later slice, and it needs
  his Mac (no Gradle on this VM).
- A `RunAutos`-style registry listing the autos, and Multisim support
  (SolversScope parses `@Test ... simulate(new <Class>(` in
  `RunAutos.java`).

## Sources for the contract

- SolversScope `setup.md` part 5A, `src/hub/simLayout.ts`
  (`RealOutputs/Field/Robot` is the sim-log trigger),
  `src/hub/autoShotExtract.ts` (Auto Check keys),
  `www/layouts/biobuzz-sim.json` (tab sources),
  `src/hub/dataSources/rlog/RLOGDecoder.ts` (byte format).
- PsiKit `core/.../rlog/RLOGEncoder.java` (byte format, schema keys),
  `core/.../wpi/math/Pose2dStruct.java` (24-byte layout, schemas).
- 23511's robot repo (BioBuzz-2026, with `BioBuzzSim` /
  `BioBuzzField` / `RunAutos`) is not public, so the port is built
  from the SolversScope-side contract, not from their sim code.
