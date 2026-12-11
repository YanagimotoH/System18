#include "RobotConfig.h"
#include <math.h>

static bool carryTurnFinished = false;
static unsigned long goalSequenceStartTime = 0;
static uint8_t goalSequencePhase = 0; // 0:後退開始、1:180度旋回
static float goalReturnHeadingDeg = -1.0f;
static bool goalFaceBeeped = false; // このカップでゴール方向を向いた音をすでに鳴らしたか
static unsigned long carryStraightStartTime = 0; // CARRYに入った（ゴール方向を向いた）時刻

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
  goalReturnHeadingDeg = -1.0f;
  resetCupLost();
}

// カップを掴んだ時の処理。保持機構は未実装のため、運搬の初期化とブザーの準備だけ行う。
void grabCup() {
  stopMotors();
  goalFaceBeeped = false; // 新しいカップなので、ゴール方向を向いた時の音をまた1回鳴らす
  resetCarryMotion();
}

// ゴール方向を向く。初めて向いた時に1回だけ音を鳴らし、以後はCARRYのゴール走行を優先する。
void faceGoal() {
  if (cupLost()) {
    resumeSearch();
    return;
  }

  if (turnToHeading(CARRY_GOAL_HEADING_DEG, CARRY_HEADING_TOLERANCE_DEG)) {
    if (!goalFaceBeeped) {
      tone(buzzerPin, 880, 80);
      goalFaceBeeped = true;
    }
    state = CARRY;
    carryStraightStartTime = millis();
  }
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

// 一度ゴール方向を向いたら、ゴール検出までCARRYのままゴールへ向かう（ゴール走行を優先）。
// ずれてもDIRECTIONへは戻らず、CARRYの中で補正する。
//   小さなずれ : 前進しながら左右の速度差で補正する（磁気センサ使用時のみ）
//   大きなずれ : CARRYのまま、その場でゴール方位へ向き直してから前進を再開する
// カップが前方から無くなったら探索へ戻る。
void carryToGoal() {
  if (cupLost()) {
    resumeSearch();
    return;
  }
  const float heading = readHeadingDeg();
  if (heading >= 0.0f) {
    // 向いた直後は方位を見ずにまっすぐ進む
    if (millis() - carryStraightStartTime < CARRY_STRAIGHT_MS) {
      moveForward(FORWARD_SPEED);
      return;
    }
    // 校正
    float error = CARRY_GOAL_HEADING_DEG - heading;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;

    if (fabs(error) > CARRY_REALIGN_DEG) {
      // 状態は変えず、CARRYの中でゴール方位へ向き直す。
      turnToHeading(CARRY_GOAL_HEADING_DEG, CARRY_HEADING_TOLERANCE_DEG);
      return;
    }

    // 固定方位モードの方位は旋回時間からの推定値で、前進中のずれは分からないため補正しない。
    if (!isFixedHeadingMode()) {
      int steer = (int)(error * getHeadingRotationSign() * CARRY_STEER_GAIN);
      steer = constrain(steer, -CARRY_STEER_MAX, CARRY_STEER_MAX);
      drive(FORWARD_SPEED + steer, FORWARD_SPEED - steer); // steer>0で右へ曲がる
      return;
    }
  }

  moveForward(FORWARD_SPEED);
}

void beginGoal() {
  goalReturnHeadingDeg = readHeadingDeg();
  sensors.goalDetected = true;
  sensors.targetDetected = false;
  goalSequencePhase = 0;
  goalSequenceStartTime = millis();
  state = GOAL;
}

void resumeGoalAfterAvoid(unsigned long pausedMs) {
  // 赤・黒の回避に使った時間を、青の前進・後退時間に含めない。
  goalSequenceStartTime += pausedMs;
  state = GOAL;
}



// 自チーム色検出後、2秒後退してゴール進入時と反対を向き、探索を再開する。
void checkGoal() {
  const unsigned long now = millis();

  // 0: 青を確認した位置から1秒前進
  if (goalSequencePhase == 0) {
    if (now - goalSequenceStartTime < 500UL) {
      moveForward(FORWARD_SPEED / 2);
      return;
    }
    goalSequencePhase = 1;
    goalSequenceStartTime = now;
  }
  // 1: 2秒後退
  if (goalSequencePhase == 1) {
    if (now - goalSequenceStartTime < 2000UL) {
      moveBackward(BACKWARD_SPEED);
      return;
    }
    if (goalReturnHeadingDeg < 0.0f) {
      goalReturnHeadingDeg = readHeadingDeg();
    }
    goalSequencePhase = 2;
    goalSequenceStartTime = now;
  }

  // 2: 青への進入方向から180度旋回
  if (goalReturnHeadingDeg >= 0.0f) {
    float opposite = goalReturnHeadingDeg + 180.0f;
    if (opposite >= 360.0f) opposite -= 360.0f;

    if (turnToHeading(opposite)) {
      resumeSearch(opposite);
      return;
    }

    // 既存のライン回避と同じ旋回上限を使う。
    if (now - goalSequenceStartTime >= AVOID_TURN_TIMEOUT_MS) {
      const float heading = readHeadingDeg();
      resumeSearch(heading >= 0.0f ? heading : opposite);
    }
    return;
  }

  // 進入時も後退終了時も方位を取得できなかった場合の時間旋回
  if (now - goalSequenceStartTime < ROTATE_180_TIME_MS) {
    rotateInPlace(ROTATE_SPEED);
    return;
  }

  resumeSearch();
}


// 探索状態を初期化して再開する。
void resumeSearch(float travelHeadingDeg) {
  stopMotors();
  sensors.targetDetected = false;
  goalSequencePhase = 0;
  resetCarryMotion();
  resetSearchPattern(travelHeadingDeg);
  state = SEARCH;
}
