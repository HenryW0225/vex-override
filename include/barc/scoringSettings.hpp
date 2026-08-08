#pragma once

namespace barc::ScoringSettings {

// Completed state positions. Rotation positions are in centidegrees.
// All TIME and TIMEOUT values are in milliseconds.
constexpr int LOAD_TWO_BAR_POSITION = 0;
constexpr int LOAD_CLAW_POSITION = 250;
constexpr int HIGH_TWO_BAR_POSITION = -14000;
constexpr int HIGH_CLAW_POSITION = 13000;
constexpr int LOW_TWO_BAR_POSITION = -29500;
constexpr int LOW_CLAW_POSITION = -2900;

// Position-control gains.
constexpr float TWO_BAR_KP = 0.04f;
constexpr float CLAW_KP = 0.05f;
constexpr float CASCADE_KP = 0.06f;

// General state completion.
constexpr int TWO_BAR_TOLERANCE = 400; // centidegrees
constexpr int CLAW_TOLERANCE = 300;    // centidegrees
constexpr int CLAW_MIN_SPEED = 10;     // rpm
constexpr int REQUIRED_STABLE_CYCLES = 5;
constexpr int SCORING_MOVE_TIMEOUT = 2000; // ms

// Manual cascade control.
constexpr int MANUAL_CASCADE_SPEED = 200; // rpm

// Manual two-bar control.
constexpr int MANUAL_STATE_POSITION_THRESHOLD = 2000;
constexpr int MANUAL_TWO_BAR_REAR_SLOW_POSITION = -25000;
constexpr int MANUAL_TWO_BAR_REAR_VERY_SLOW_POSITION = -29000;
constexpr int MANUAL_TWO_BAR_REAR_LIMIT_POSITION = -29500;
constexpr int MANUAL_TWO_BAR_REAR_SLOW_SPEED = 88;
constexpr int MANUAL_TWO_BAR_REAR_VERY_SLOW_SPEED = 30;
constexpr int MANUAL_TWO_BAR_FULL_SPEED = 100;

// Manual claw correction after the two-bar is released.
constexpr int CLAW_FOLLOW_REAR_POSITION = -12000;
constexpr int CLAW_FOLLOW_POSITION_OFFSET = 27000;
constexpr int CLAW_FOLLOW_MAX_SPEED = 50;
constexpr int CLAW_FOLLOW_MIN_SPEED = 15;
constexpr int CLAW_FOLLOW_TOLERANCE = 300;
constexpr int CLAW_FOLLOW_STABLE_POSITION_DELTA = 50;
constexpr int CLAW_FOLLOW_STABLE_CYCLES = 5;

// LOW claw close operation.
constexpr int LOW_CLAW_CLOSE_TWO_BAR_POSITION = -27500;
constexpr int LOW_CLAW_CLOSE_POSITION = 750;
constexpr int LOW_CLAW_AUTON_DROP_POSITION = -200;
constexpr int LOW_CLAW_CLOSE_SPEED = 100;
constexpr int LOW_CLAW_CLOSE_TIME = 150;
constexpr int LOW_CLAW_MAX_SPEED = 50;
constexpr int LOW_CLAW_TIMEOUT = 1000;

// LOAD to HIGH preparation.
constexpr int LOAD_TO_HIGH_PREPARE_TWO_BAR_POSITION = -700;
constexpr int LOAD_TO_HIGH_PREPARE_TWO_BAR_SPEED = 30;
constexpr int LOAD_TO_HIGH_PREPARE_CLAW_POSITION = -6500;
constexpr int LOAD_TO_HIGH_PREPARE_CLAW_MAX_SPEED = 100;
constexpr int LOAD_TO_HIGH_PREPARE_CLAW_MIN_SPEED = 30;
constexpr int LOAD_TO_HIGH_INTAKE_TIME = 500;
constexpr int LOAD_TO_HIGH_CASCADE_SPEED = 200;
constexpr int LOAD_TO_HIGH_CASCADE_TIME = 1250;
constexpr int LOAD_TO_HIGH_CASCADE_RAISED_POSITION = 24000;
constexpr int LOAD_TO_HIGH_PREPARE_TIMEOUT = 2000;

// LOAD to HIGH movement.
constexpr int LOAD_TO_HIGH_TWO_BAR_FULL_SPEED = 75;
constexpr int LOAD_TO_HIGH_CLAW_MAX_SPEED = 75;
constexpr int LOAD_TO_HIGH_CLAW_MIN_SPEED = 30;
constexpr int LOAD_TO_HIGH_CLAW_SETTLE_TIMEOUT = 1000;

// Continuous LOAD to LOW movement used by autonomous.
constexpr int LOAD_TO_LOW_CLAW_MAX_SPEED = 100;
constexpr int LOAD_TO_LOW_TWO_BAR_PRECISE_SPEED = 20;
constexpr int LOAD_TO_LOW_TWO_BAR_TOLERANCE = 300;
constexpr int LOAD_TO_LOW_TIMEOUT = 3500;
constexpr int LOAD_TO_LOW_SAFE_TWO_BAR_FAST_SPEED = 65;
constexpr int LOAD_TO_LOW_SAFE_CASCADE_CLEARANCE_POSITION = 35000;

// Continuous LOW to LOAD movement used by autonomous.
constexpr int LOW_TO_LOAD_CLAW_DELAY = 100;
constexpr int LOW_TO_LOAD_WAIT_POSITION = -15000;
constexpr int LOW_TO_LOAD_SLOW_POSITION = -7000;
constexpr int LOW_TO_LOAD_SLOW_SPEED = 55;
constexpr int LOW_TO_LOAD_CLAW_TOLERANCE = 50;
constexpr int LOW_TO_LOAD_TIMEOUT = 3500;

// Movement toward HIGH.
constexpr int HIGH_TWO_BAR_FAST_ERROR = 4000;
constexpr int HIGH_TWO_BAR_PRECISE_ERROR = 2500;
constexpr int HIGH_TWO_BAR_FAST_SPEED = 80;
constexpr int HIGH_TWO_BAR_MEDIUM_SPEED = 63;
constexpr int HIGH_TWO_BAR_PRECISE_SPEED = 15;
constexpr int LOW_TO_HIGH_CLAW_MAX_SPEED = 75;

// Movement toward LOW.
constexpr int LOW_TWO_BAR_PRECISE_ERROR = 4000;
constexpr int LOW_TWO_BAR_FAST_SPEED = 73;
constexpr int LOW_TWO_BAR_PRECISE_SPEED = 15;
constexpr int HIGH_TO_LOW_CLAW_MAX_SPEED = 75;

// HIGH to LOAD preparation.
constexpr int HIGH_TO_LOAD_CASCADE_POSITION = 0;
constexpr int HIGH_TO_LOAD_CLAW_POSITION = -100;
constexpr int HIGH_TO_LOAD_CASCADE_MAX_SPEED = 200;
constexpr int HIGH_TO_LOAD_CASCADE_MIN_SPEED = 50;
constexpr int HIGH_TO_LOAD_CASCADE_TOLERANCE = 300;
constexpr int HIGH_TO_LOAD_CASCADE_TIMEOUT = 3000;
constexpr int HIGH_TO_LOAD_CASCADE_MIN_TRAVEL = 1000;
constexpr int HIGH_TO_LOAD_PREPARE_CLAW_MAX_SPEED = 75;
constexpr int HIGH_TO_LOAD_PREPARE_CLAW_MIN_SPEED = 15;
constexpr int HIGH_TO_LOAD_PREPARE_CLAW_TOLERANCE = 200;

// HIGH to LOAD movement.
constexpr int HIGH_TO_LOAD_TWO_BAR_TOLERANCE = 150;
constexpr int HIGH_TO_LOAD_TWO_BAR_PRECISE_ERROR = 2500;
constexpr int HIGH_TO_LOAD_TWO_BAR_FAST_SPEED = 70;
constexpr int HIGH_TO_LOAD_TWO_BAR_PRECISE_SPEED = 30;
constexpr int HIGH_TO_LOAD_TWO_BAR_MIN_SPEED = 15;
constexpr int HIGH_TO_LOAD_MOVE_CLAW_MAX_SPEED = 30;
constexpr int HIGH_TO_LOAD_CLAW_TOLERANCE = 100;

// Cascade bottom detection.
constexpr int CASCADE_STOPPED_SPEED = 20;
constexpr int CASCADE_STOPPED_CYCLES = 5;

} // namespace barc::ScoringSettings
