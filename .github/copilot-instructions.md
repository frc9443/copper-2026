# Copilot Coding Agent Instructions (Repository: frc9443/carbon)

Trust these instructions first. Only search the codebase if information is missing or appears incorrect.

---

## 1. Repository Summary

This is an FRC (FIRST Robotics Competition) robot software project using WPILib (Java) with GradleRIO. It controls a competition robot and integrates vendor libraries (vendordeps) and AdvantageKit (telemetry/logging).
Primary language: Java.
Build system: Gradle (wrapper included).
Target runtime: WPILib robot program running on a roboRIO (Java VM, Java 17 for 2024+ seasons).
CI: A `.github/` directory exists (check for workflows if modifying deployment/build logic).

No `README.md` was returned in the initial inventory—treat the absence as real unless one is later added.

---

## 2. High-Level Structure (Observed Root)

```
.github/             (Workflows / issue templates / actions -- inspect if behavior-sensitive changes)
.gitignore
.vscode/             (Editor settings)
.wpilib/             (WPILib project metadata; DO NOT DELETE)
AdvantageKit-License.md
WPILib-License.md
build.gradle         (Main build + dependency + GradleRIO configuration)
settings.gradle      (Root project settings)
gradle/              (Gradle wrapper internal files)
gradlew              (Unix wrapper executable)
gradlew.bat          (Windows wrapper executable)
src/                 (Project source tree -- see below)
vendordeps/          (JSON vendor dependency descriptors)
```

Expected (typical for WPILib Java even if not yet enumerated here):
- `src/main/java/...` (robot code; usually `frc/robot/Robot.java` is the entrypoint)
- `src/main/deploy/` (optional: files copied to roboRIO e.g. path files)
- `src/test/java/...` (unit tests if present)

---

## 3. Toolchain & Environment Requirements

Always ensure:
1. Java 17 JDK (WPILib 2024+ requires this; the GradleRIO plugin enforces it).
2. Internet access on first build (to download dependencies & vendor libraries).
3. Executable permission on `gradlew` (Unix: `chmod +x gradlew` if needed).
4. Correct vendor dependency JSON files in `vendordeps/` (do not rename them).
5. If adding new vendor libraries, add their JSON to `vendordeps/` instead of editing `build.gradle` manually unless required by library instructions.

---

## 4. Core Commands (Canonical Workflow)

ALWAYS use the Gradle wrapper (`./gradlew` or `gradlew.bat`). Do not invoke a system Gradle installation.

| Purpose | Command | Notes |
|---------|---------|-------|
| Bootstrap (first time) | `./gradlew tasks` | Triggers dependency + plugin download. |
| Build (compile + jar) | `./gradlew build` | Runs `compileJava`, `processResources`, tests (if any). |
| Compile only | `./gradlew classes` | Skips tests. |
| Run unit tests | `./gradlew test` | Fails build on test failures. |
| Deploy to roboRIO | `./gradlew deploy` | Requires network access to roboRIO; ensure team number set in `.wpilib` JSON or build config. |
| Clean | `./gradlew clean` | Removes build outputs; follow with `./gradlew build`. |
| Vendor dependency refresh | `./gradlew vendordep` (if configured) | Some seasons include helper tasks; otherwise manage manually. |

If formatting or static analysis plugins (e.g., Spotless, Checkstyle) appear in `build.gradle`, then run their tasks (e.g., `./gradlew spotlessApply`). If absent, skip.

---

## 5. Ordered Build/Test Flow (Safe Sequence)

Use this exact order for reliability when performing multi-step changes:

1. `./gradlew clean`
2. `./gradlew build`
3. `./gradlew test`
5. (On hardware) `./gradlew deploy`

If `deploy` fails:
- Confirm team number (check `.wpilib/wpilib_preferences.json` or `build.gradle` `deploy {}` block).
- Ensure roboRIO reachable (ping `roborio-<team>-FRC.local`).

ALWAYS run `./gradlew build` before creating a pull request that modifies Java sources.

---

## 6. Common Failure Modes & Mitigations

| Symptom | Likely Cause | Mitigation |
|---------|--------------|-----------|
| Gradle cannot find JDK | JDK not installed or wrong version | Install Java 17 (Temurin or Zulu); re-run wrapper. |
| Vendor class not found | Missing/changed vendordep JSON | Restore JSON in `vendordeps/`; do not edit manually unless required. |
| Deploy fails with timeout | Network / mDNS | Connect to robot network; ensure firewall allows Java; verify team number. |
| Unexpected formatting diffs in CI | Formatting plugin enforced | Search `build.gradle` for `spotless` or `checkstyle`; run appropriate fix tasks. |

---

## 7. Project Layout & Architectural Notes

Typical WPILib Java architecture (verify in `src/main/java`):
- `frc.robot.Robot` class (extends `TimedRobot` or uses Command-Based initialization).
- Subsystems under `frc/robot/subsystems/`
- Commands under `frc/robot/commands/`
- Constants class (often `frc/robot/Constants.java`) centralizing hardware IDs & tunables.
- Logging/telemetry (AdvantageKit) likely initialized early in `Robot` or a dedicated logging util.
- Autonomous routines: Could be in `frc/robot/auto/` or as `Command` factories.

If adding new subsystem:
1. Create class in `subsystems/`.
2. Register in container (often `RobotContainer.java`).
3. Bind default command & controller mappings in `RobotContainer`.

If using Command-Based:
- Avoid direct scheduling in multiple places; prefer `RobotContainer` orchestration.
- Follow existing naming patterns.

---

## 8. Configuration & Supporting Files

- `build.gradle`: Central: dependency versions, WPILib plugin (`id "edu.wpi.first.GradleRIO"`). Edit cautiously.
- `settings.gradle`: Defines root name and potentially includes composite builds.
- `vendordeps/*.json`: Each lists `mavenUrls`, `jniDependencies`, `cppDependencies`, etc. DO NOT hand-edit except when adding/updating per vendor instructions.
- `.wpilib/`: Contains `wpilib_preferences.json` (team number settings). Needed for deploy.
- `.github/`: May contain CI workflows (e.g., Java build, style checks). Replicate locally by running the listed Gradle tasks (most workflows just call `./gradlew build`).

---

## 9. Adding / Modifying Code Safely

When creating or modifying Java code:
1. Keep package structure consistent (`package frc.robot...`).
2. Update imports; avoid unused imports to preempt style failures.
3. If adding constants, modify centralized constants file instead of scattering literal IDs.
4. Run `./gradlew build` after each significant change; fix compile errors immediately.
5. If referencing new vendor APIs, ensure corresponding vendordep JSON already exists.

---

## 10. Validation Before Submitting Changes

ALWAYS do:
1. `./gradlew clean build`
2. (If tests exist) `./gradlew test`
4. Inspect git diff to avoid committing large binary or generated files (these should already be ignored via `.gitignore`).

If CI workflow exists, mimic its sequence; usually:
- Checkout
- Cache Gradle
- `./gradlew build`

---

## 11. Extensibility & Dependency Notes

- AdvantageKit present (license), so telemetry hooks may exist; follow existing usage pattern when instrumenting new subsystems (e.g., add log signals not heavy logic).
- If introducing new logging frameworks or scheduler logic, ensure no conflict with AdvantageKit's periodic integration.

---

## 12. File Inventory (Root)

Already observed (see Section 2). Prioritize inspecting:
- `build.gradle`
- `src/main/java/**`
- Any `Robot*.java`, `RobotContainer.java`, `Constants.java`.

If a file you expect is missing (e.g., `Robot.java`), search ONLY then.

---

## 13. Guidance to the Agent

- Trust the commands and sequences above.
- Use only the Gradle wrapper.
- Prefer incremental, minimal changes.
- Assume Java 17.
- Only perform searches if: (a) adding behavior needing an existing pattern, (b) a referenced class name is unknown, or (c) build fails with unresolved symbols.
- Do not modify vendor JSON unless explicitly required to add a new external dependency.
- Keep deployment-specific logic minimal in pull requests unless explicitly requested.

---

By following this document, you minimize trial-and-error shell exploration and reduce CI or deployment failures. Trust these instructions first.
