#include "RobotConfig.h"
#include <math.h>

static bool carryTurnFinished = false;
static unsigned long goalSequenceStartTime = 0;
static uint8_t goalSequencePhase = 0; // 0:前進、1:停止して確認、2:後退、3:180度旋回
static float goalReturnHeadingDeg = -1.0f;

// 左右モーターの出力値を更新する。
void drive(int leftSpeed, int rightSpeed) {
  motorL = leftSpeed;
  motorR = rightSpeed;
}

// モーターを停止する。
void stopMotors() {
  drive(0, 0);
}

// 前進する。
void moveForward(int speed) {
  drive(speed, speed);
}

// 後退する。
void moveBackward(int speed) {
  drive(-speed, -speed);
}

// その場で旋回する。
void rotateInPlace(int speed) {
  drive(speed, -speed);
}

// カップ運搬開始時の状態を初期化する。
void resetCarryMotion() {
  carryTurnFinished = false;
  goalReturnHeadingDeg = -1.0f;
  resetCupLost();
}

// 運搬を向き直しなしで再開する。今の向きのまま前進し、向きは次にラインを踏むまで変えない。
void resumeCarryStraight() {
  carryTurnFinished = true;
  goalReturnHeadingDeg = -1.0f;
  resetCupLost();
}

// 自チーム色を3回連続で検出したらゴールと判定する。
bool detectGoal() {
  static uint8_t ownColorSamples = 0;

  if (sensors.floorColor == MY_TEAM_COLOR) {
    if (ownColorSamples < 3) ++ownColorSamples;
  } else {
    ownColorSamples = 0;
  }

  if (ownColorSamples >= 3) {
    ownColorSamples = 0;
    goalReturnHeadingDeg = readHeadingDeg();
    return true;
  }
  return false;
}

// 走行開始時の向きを0°として、CARRY_GOAL_HEADING_DEGへ正確に旋回し、ゴール検出まで直進する。
// カップが前方から無くなったら探索へ戻る。
void carryToGoal() {
  if (cupLost()) {
    resumeSearch();
    return;
  }

  if (detectGoal()) {
    stopMotors();
    sensors.targetDetected = false;
    goalSequencePhase = 0;
    goalSequenceStartTime = millis();
    state = GOAL;
    return;
  }

  if (!carryTurnFinished) {
    if (!turnToHeading(CARRY_GOAL_HEADING_DEG, CARRY_HEADING_TOLERANCE_DEG)) return;
    carryTurnFinished = true;
    stopMotors();
    tone(buzzerPin, 880, 80);
    return;
  }

  // ゴール方位を向いたら、ライン（黒・相手色）を踏まない限り向きは変えず、そのまま直進する。
  moveForward(FORWARD_SPEED);
}

// 自チーム色検出後、GOAL_FORWARD_MS 前進してカップを押し込み、
// 停止して確認 → 2秒後退 → ゴール進入時と反対を向く → 探索を再開する。
void checkGoal() {
  // 0: 自陣色を踏んだら1秒前進する。
  if (goalSequencePhase == 0) {
    if (cupLost()) {
      resumeSearch();
      return;
    }
    if (millis() - goalSequenceStartTime < GOAL_FORWARD_MS) {
      moveForward(FORWARD_SPEED);
      return;
    }
    stopMotors();
    goalSequenceStartTime = millis();
    goalSequencePhase = 1;
    return;
  }

  // 1: 停止してカップが前方にあるか確認する。無ければ探索へ戻る。
  if (goalSequencePhase == 1) {
    stopMotors();
    if (cupLost()) {
      resumeSearch();
      return;
    }
    if (millis() - goalSequenceStartTime < GOAL_CONFIRM_MS) return;
    moveBackward(BACKWARD_SPEED);
    goalSequenceStartTime = millis();
    goalSequencePhase = 2;
    return;
  }

  // 2: 2秒後退する。
  if (goalSequencePhase == 2) {
    if (millis() - goalSequenceStartTime < 2000UL) {
      moveBackward(BACKWARD_SPEED);
      return;
    }
    stopMotors();
    goalSequencePhase = 3;
  }

  // 3: ゴール進入時と反対を向く。
  if (goalSequencePhase == 3) {
    if (goalReturnHeadingDeg < 0.0f) {
      stopMotors();
      return;
    }
    float oppositeHeadingDeg = goalReturnHeadingDeg + 180.0f;
    if (oppositeHeadingDeg >= 360.0f) oppositeHeadingDeg -= 360.0f;
    if (!turnToHeading(oppositeHeadingDeg)) return;
  }

  stopMotors();
  sensors.goalDetected = true;
  sensors.targetDetected = false;
  goalSequencePhase = 0;
  resetCarryMotion();
  resetSearchPattern();
  state = SEARCH;
}

// 探索状態を初期化して再開する。
void resumeSearch() {
  stopMotors();
  goalSequencePhase = 0;
  sensors.targetDetected = false;
  resetCarryMotion();
  resetSearchPattern();
  state = SEARCH;
}