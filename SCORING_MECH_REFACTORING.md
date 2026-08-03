# Scoring Mechanism Refactoring Proposal

Status: implemented. The project builds successfully with this design.

## Goal

Make the scoring mechanism easier for an 11th-grade programmer to understand and tune without changing the robot's intended behavior.

The design should stay straightforward:

- `Intake` controls the intake motor.
- `ScoringMech` controls and coordinates the cascade, two-bar, claw motor, claw piston, and scoring transitions.
- `main.cpp` maps controller buttons to subsystem methods.
- `scoringSettings.hpp` contains all scoring positions, speeds, tolerances, and timing values.

Do not introduce a generic command framework, transition planner, templates, or unnecessary abstractions.

## Naming Rules

Keep the existing hardware names:

```cpp
cascadeMotor
cascadeRotation
twoBarMotor
twoBarRotation
clawMotor
clawRotation
clawPiston
```

Use `CLAW` for both parts of the claw mechanism:

- A claw position refers to `clawMotor` and `clawRotation`.
- Opening, closing, or toggling the claw refers to `clawPiston`.
- Do not introduce `pivot`, `grip`, `wrist`, or `clamp` terminology.

Use `TWO_BAR`, never `BAR`, in constant and function names.

Use consistent constant suffixes:

- `_POSITION` for rotation positions.
- `_SPEED` for motor speeds.
- `_MAX_SPEED` and `_MIN_SPEED` for speed limits.
- `_TOLERANCE` for acceptable position error.
- `_TIME` for durations.
- `_TIMEOUT` for failure timeouts.
- `_CYCLES` for control-loop cycle counts.

All timing constants are in milliseconds. They do not need an `_MS` suffix.

## File Structure

```text
include/barc/intake.hpp
src/barc/intake.cpp

include/barc/scoringSettings.hpp

include/barc/scoringMech.hpp
src/barc/scoringMech.cpp

src/config.cpp
src/main.cpp
```

## Intake Class

The `Intake` class only knows how to operate the intake motor.

```cpp
class Intake {
public:
  explicit Intake(pros::Motor &motor);

  void forward();
  void reverse();
  void stop();

private:
  pros::Motor &motor;
};
```

Example implementation:

```cpp
void Intake::forward() {
  motor.move_velocity(600);
}

void Intake::reverse() {
  motor.move_velocity(-600);
}

void Intake::stop() {
  motor.move_velocity(0);
}
```

Both `main.cpp` and `ScoringMech` use the same `Intake` object.

`main.cpp` uses it for manual L1/L2 control. `ScoringMech` uses it when an automatic transition, such as LOAD to HIGH, requires the intake.

## Scoring States

A scoring state represents a completed physical position.

```cpp
enum class ScoringState {
  LOAD,
  HIGH_POSITION,
  LOW_POSITION,
  MANUAL
};
```

The `_POSITION` suffix is required here because PROS already defines `HIGH`
and `LOW` as hardware macros.

`MANUAL` means the driver moved the two-bar directly. X and B then use the
measured two-bar position to choose the next target. Cascade movement remains
independent except when entering or leaving the LOAD safety zone.

FAULT recovery uses the same position-based routing without forcing LOAD. X
and B compare the two-bar directly with `HIGH_TWO_BAR_POSITION`; Y clears the
fault and operates the claw without moving the two-bar or cascade.

The `state` variable changes only after the mechanism successfully completes a transition.

## Scoring Phases

A scoring phase describes the operation currently running.

```cpp
enum class ScoringPhase {
  IDLE,

  LOAD_TO_HIGH_PREPARE,
  LOAD_TO_HIGH_MOVE,

  HIGH_TO_LOW_MOVE,
  LOW_TO_HIGH_MOVE,

  HIGH_TO_LOAD_PREPARE,
  HIGH_TO_LOAD_MOVE,

  LOW_CLAW_CLOSE,
  LOW_CLAW_RETURN,

  FAULT
};
```

While a phase is running:

- Ignore additional X and B presses.
- Manual two-bar control may cancel the automatic transition.
- A failed sensor or timeout enters `FAULT`, not `IDLE`.

## State Machine

### LOAD to HIGH

```text
LOAD
  | X
  v
LOAD_TO_HIGH_PREPARE
  |
  v
LOAD_TO_HIGH_MOVE
  |
  v
HIGH
```

`LOAD_TO_HIGH_PREPARE` performs the current preparation operation:

- Close `clawPiston`.
- Run the intake forward.
- Move `clawMotor` to `LOAD_TO_HIGH_PREPARE_CLAW_POSITION`.
- Raise the cascade for `LOAD_TO_HIGH_CASCADE_TIME`.
- Keep the two-bar stopped.

`LOAD_TO_HIGH_MOVE` moves the two-bar and claw to their final HIGH positions.

### HIGH to LOW

```text
HIGH
  | X
  v
HIGH_TO_LOW_MOVE
  |
  v
LOW
```

The two-bar and claw move toward their LOW positions together.

### LOW to HIGH

```text
LOW
  | B
  v
LOW_TO_HIGH_MOVE
  |
  v
HIGH
```

The two-bar and claw move toward their HIGH positions together.

### HIGH to LOAD

```text
HIGH
  | B
  v
HIGH_TO_LOAD_PREPARE
  |
  v
HIGH_TO_LOAD_MOVE
  |
  v
LOAD
```

`HIGH_TO_LOAD_PREPARE`:

- Open `clawPiston`.
- Move `clawMotor` to the LOAD position.
- Lower the cascade.
- Keep the two-bar stopped.

`HIGH_TO_LOAD_MOVE` moves the two-bar to its LOAD position and keeps the claw at its LOAD position.

### Y at LOW

```text
LOW
  | Y
  v
LOW_CLAW_CLOSE
  |
  v
LOW_CLAW_RETURN
  |
  v
LOW
```

`LOW_CLAW_CLOSE`:

1. Save the current claw position.
2. Move `clawMotor` to `LOW_CLAW_CLOSE_POSITION`.
3. Close `clawPiston`.

`LOW_CLAW_RETURN`:

1. Keep `clawPiston` closed.
2. Move `clawMotor` back to the saved position.
3. Return to `IDLE` while the completed state remains LOW.

## Why the LOAD-to-HIGH Preparation Position Exists

The current LOAD-to-HIGH operation first rotates the claw into a negative preparation position while raising the cascade. The two-bar waits until this preparation is complete.

This is not the final HIGH claw position. It is an intermediate transition position used to keep the closed claw from being trapped at its LOAD angle.

Use the explicit transition-specific name:

```cpp
LOAD_TO_HIGH_PREPARE_CLAW_POSITION
```

If robot testing later proves that this intermediate movement is unnecessary, the setting and the preparation movement can be removed together.

## scoringSettings.hpp

```cpp
#pragma once

namespace ScoringSettings {

// Completed state positions. Rotation positions are in centidegrees.
constexpr int LOAD_TWO_BAR_POSITION = 0;
constexpr int LOAD_CLAW_POSITION = 0;

constexpr int HIGH_TWO_BAR_POSITION = -14000;
constexpr int HIGH_CLAW_POSITION = 13500;

constexpr int LOW_TWO_BAR_POSITION = -29500;
constexpr int LOW_CLAW_POSITION = -2500;

// LOAD to HIGH preparation.
constexpr int LOAD_TO_HIGH_PREPARE_CLAW_POSITION = -6250;
constexpr int LOAD_TO_HIGH_CASCADE_SPEED = 600;
constexpr int LOAD_TO_HIGH_CASCADE_TIME = 1000;
constexpr int LOAD_TO_HIGH_PREPARE_TIMEOUT = 1500;

// HIGH to LOAD preparation.
constexpr int HIGH_TO_LOAD_CASCADE_POSITION = 0;
constexpr int HIGH_TO_LOAD_CASCADE_MAX_SPEED = 400;
constexpr int HIGH_TO_LOAD_CASCADE_MIN_SPEED = 30;
constexpr int HIGH_TO_LOAD_CASCADE_TOLERANCE = 500;
constexpr int HIGH_TO_LOAD_CASCADE_TIMEOUT = 2000;
constexpr int HIGH_TO_LOAD_CASCADE_MIN_TRAVEL = 1000;

constexpr int HIGH_TO_LOAD_PREPARE_CLAW_MAX_SPEED = 150;
constexpr int HIGH_TO_LOAD_PREPARE_CLAW_MIN_SPEED = 20;

// LOW claw close operation.
constexpr int LOW_CLAW_CLOSE_TWO_BAR_POSITION = -27500;
constexpr int LOW_CLAW_CLOSE_POSITION = 750;
constexpr int LOW_CLAW_CLOSE_SPEED = 200;
constexpr int LOW_CLAW_CLOSE_TIME = 150;
constexpr int LOW_CLAW_TIMEOUT = 1000;

// General state completion.
constexpr int TWO_BAR_TOLERANCE = 400;
constexpr int CLAW_TOLERANCE = 300;
constexpr int REQUIRED_STABLE_CYCLES = 5;
constexpr int SCORING_MOVE_TIMEOUT = 1500;

// HIGH movement speed profile.
constexpr int HIGH_TWO_BAR_FAST_ERROR = 4000;
constexpr int HIGH_TWO_BAR_PRECISE_ERROR = 2500;
constexpr int HIGH_TWO_BAR_FAST_SPEED = 160;
constexpr int HIGH_TWO_BAR_MEDIUM_SPEED = 125;
constexpr int HIGH_TWO_BAR_PRECISE_SPEED = 30;

// LOW movement speed profile.
constexpr int LOW_TWO_BAR_PRECISE_ERROR = 4000;
constexpr int LOW_TWO_BAR_FAST_SPEED = 150;
constexpr int LOW_TWO_BAR_PRECISE_SPEED = 30;

// LOAD return speed profile.
constexpr int HIGH_TO_LOAD_TWO_BAR_TOLERANCE = 200;
constexpr int HIGH_TO_LOAD_TWO_BAR_PRECISE_ERROR = 2500;
constexpr int HIGH_TO_LOAD_TWO_BAR_FAST_SPEED = 100;
constexpr int HIGH_TO_LOAD_TWO_BAR_PRECISE_SPEED = 30;
constexpr int HIGH_TO_LOAD_CLAW_TOLERANCE = 200;

// Cascade bottom detection.
constexpr int CASCADE_STOPPED_SPEED = 20;
constexpr int CASCADE_STOPPED_CYCLES = 5;

} // namespace ScoringSettings
```

This file may still contain several tuning constants because the robot has multiple moving mechanisms. The goal is not to hide or eliminate necessary tuning values. The goal is to group them by operation and name them consistently.

## ScoringMech Public Interface

Keep familiar method names.

```cpp
class ScoringMech {
public:
  ScoringMech(
      pros::Motor &cascadeMotor,
      pros::Motor &twoBarMotor,
      pros::Motor &clawMotor,
      pros::Rotation &cascadeRotation,
      pros::Rotation &twoBarRotation,
      pros::Rotation &clawRotation,
      Piston &clawPiston,
      Intake &intake
  );

  void initialize();
  void update();

  void nextState();
  void previousState();

  void toggleClaw();

  void manualTwoBarUp();
  void manualTwoBarDown();
  void stopManualTwoBar();

  bool isUsingIntake() const;
  bool isUsingCascade() const;
};
```

`openClaw()`, `closeClaw()`, `cancel()`, and `stopAll()` are private helpers
because controller code does not call them directly.

## ScoringMech Runtime Variables

Keep the runtime state small and understandable.

```cpp
ScoringState currentState = ScoringState::LOAD;
ScoringPhase currentPhase = ScoringPhase::IDLE;

std::uint32_t phaseStartTime = 0;
int stableCycles = 0;

int savedClawPosition = 0;
bool cascadeFinished = false;
bool twoBarReachedTarget = false;
```

Remove:

- `requestedState`
- `effectiveState()`
- Unused `clawCalibrationMode`
- Dead `LOW_TO_HIGH_LEVEL_CLAW` phase
- Commented transition code
- Duplicate variables that describe the same transition state

## ScoringMech Private Functions

Use consistent transition names.

```cpp
void startLoadToHigh();
void startHighToLow();
void startLowToHigh();
void startHighToLoad();

void updateLoadToHighPrepare();
void updateLoadToHighMove();

void updateHighToLowMove();
void updateLowToHighMove();

void updateHighToLoadPrepare();
void updateHighToLoadMove();

void updateLowClawClose();
void updateLowClawReturn();
```

Keep simple low-level movement helpers:

```cpp
bool moveTwoBarTo(int position, int maxSpeed, int tolerance);
bool moveClawTo(int position, int maxSpeed, int tolerance, int minSpeed = 0);
bool lowerCascadeTo(int position, int maxSpeed, int tolerance, int minSpeed = 0);
```

## Main Update Function

The main update function should only dispatch to the function for the active phase.

```cpp
void ScoringMech::update() {
  switch (phase) {
  case ScoringPhase::LOAD_TO_HIGH_PREPARE:
    updateLoadToHighPrepare();
    break;

  case ScoringPhase::LOAD_TO_HIGH_MOVE:
    updateLoadToHighMove();
    break;

  case ScoringPhase::HIGH_TO_LOW_MOVE:
    updateHighToLowMove();
    break;

  case ScoringPhase::LOW_TO_HIGH_MOVE:
    updateLowToHighMove();
    break;

  case ScoringPhase::HIGH_TO_LOAD_PREPARE:
    updateHighToLoadPrepare();
    break;

  case ScoringPhase::HIGH_TO_LOAD_MOVE:
    updateHighToLoadMove();
    break;

  case ScoringPhase::LOW_CLAW_CLOSE:
    updateLowClawClose();
    break;

  case ScoringPhase::LOW_CLAW_RETURN:
    updateLowClawReturn();
    break;

  default:
    break;
  }
}
```

Each update function should ideally stay between 10 and 30 lines and describe one physical operation.

## Intake Coordination

`ScoringMech` receives an `Intake&` instead of the raw intake motor.

```cpp
ScoringMech::ScoringMech(
    // Scoring hardware...
    Intake &intake
) : intake(intake) {}
```

During LOAD-to-HIGH preparation:

```cpp
void ScoringMech::updateLoadToHighPrepare() {
  intake.forward();

  // Prepare the claw and raise the cascade.

  if (clawReady && cascadeReady) {
    intake.stop();
    phase = ScoringPhase::LOAD_TO_HIGH_MOVE;
  }
}
```

Manual intake control remains in `main.cpp` and only runs when the scoring mechanism is not using the intake.

```cpp
if (!scoringMech.isUsingIntake()) {
  if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
    intake.forward();
  } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
    intake.reverse();
  } else {
    intake.stop();
  }
}
```

## Controller Handling

`main.cpp` maps controller buttons to subsystem commands.

```cpp
if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
  scoringMech.nextState();
}

if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
  scoringMech.previousState();
}

if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
  scoringMech.toggleClaw();
}

scoringMech.update();
```

Button behavior remains:

```text
X: LOAD -> HIGH -> LOW
B: LOW -> HIGH -> LOAD
Y: Toggle the claw or run the safe LOW claw-close sequence
```

## Refactoring Order

Perform the refactor in small, testable steps.

1. Add `Intake` without changing behavior.
2. Replace the raw intake motor in `ScoringMech` with `Intake&`.
3. Add `scoringSettings.hpp` and move constants without changing values.
4. Move controller button handling into `main.cpp`.
5. Replace the existing phases with the consistent phase names.
6. Split the large state-machine switch into the small transition functions.
7. Remove `requestedState`, `effectiveState()`, dead phases, unused variables, and commented code.
8. Test each transition individually after every step.

## Expected Result

After the refactor:

- Hardware names remain familiar.
- Button method names remain familiar.
- Intake motor details live in one small class.
- Scoring transition logic stays in `ScoringMech`.
- Tuning values are grouped and consistently named.
- The state machine reads like the robot's physical sequence.
- Each transition can be understood and tuned without reading the entire scoring implementation.
