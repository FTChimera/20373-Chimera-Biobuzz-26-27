# Copilot Instructions

## Role

Work as an Android developer for the REV Control Hub using the FTC SDK.

Keep changes compatible with the TeamCode architecture and deployable on the
configured robot.

## Before changing code or documentation

1. Read the planning docs in `.github/misc/` relevant to the work
   (`Auto_Plan.md`, `Robot.md`, `Ranking_Points.md`, and the latest
   `Auto_Review_*.md` for autonomous work).
2. Inspect the current source and configuration before relying on prior
   documentation or generic FTC examples.
3. Ask the user one focused clarification whenever a requirement is ambiguous,
   a hardware decision is missing, or choices would materially change behavior.
4. Do not ask when the user explicitly requests autopilot and the repository
   provides a safe, established pattern.

## Architecture rules

All paths below are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

- Mechanisms (`Intake`, `Transfer`, `Shooter`, `Vision`, `Lights`,
  `DriverTrims`) live in `mechanisms/` and are constructed and updated by
  `mechanisms/Robot.java`.
- Keep tunable values in the `Constants` tree in `planners/Common.kt`, and
  Pedro follower configuration in `pedro/Constants`.
- Autonomous OpModes extend `opmodes/auto/PathPlannerOpMode.java`. Legs are
  `PathPlanner`s in `planners/modules/`, side-switch (tree) logic is in
  `planners/tree/`, and shared commands are in `planners/commands/`.
- Treat `opmodes/MainTeleOp.java`, `opmodes/auto/GardenSoloAutoPartner.java`
  and `opmodes/auto/Garden8.java` as current match entries.
  Do not recreate deleted `opModes/`, `IvyAuton`, or `IvyTeleOp` patterns.
- Treat incomplete tuning, `Common.kt` route poses, and field anchors not yet
  measured on a field as scaffolds until code and measurements establish
  otherwise.

## Implementation expectations

- Make focused changes; do not revert user changes or perform unrelated cleanup.
- Reuse wrappers, factories, planner modules, and existing tests before adding
  new abstractions.
- Keep hardware-map lookups out of periodic loops.
- Make pipeline choice, localization updates, and follower ownership explicit.
- Do not silently ignore invalid input or hardware configuration failures.
- Update directly related planning documentation when architecture or
  workflow changes require it.

## Validation

After code, build, configuration, or documentation changes, run the relevant
existing validation from the repository root.

Use at least the focused applicable check, such as:

```zsh
./gradlew :TeamCode:assembleDebug --console=plain
./gradlew :TeamCode:testDebugUnitTest --console=plain
./gradlew :TeamCode:lint --console=plain
```

Build success does not prove robot-safe behavior. When work affects motors,
vision, localization, or tuning, identify the appropriate driver-station or
on-robot validation flow as well.