#include <Arduino.h>
#include "RobotConfig.h"

// 探索開始時の方位合わせと通常の右旋回に同じ制限時間を使う。
static bool searchTurnActive = false;
static unsigned long searchSpinLastTime = 0;
static bool searchForwarding = false;
static bool searchAiming = false;          // 前進する向きへ旋回中
static float searchAimHeadingDeg = NORTH_HEADING_DEG; // 今回の前進方位
static unsigned long searchPhaseStartTime = 0;
static bool searchInitialized = false;
static float searchTravelHeadingDeg = NORTH_HEADING_DEG; // 探索で前進する向き
static bool turningAway = false;    // 動体から向きを変えている間だけtrue

// 対象候補の確認（検出 → 中心探索 → 最短距離の方位へ戻る → 停止して判定）
static uint8_t probeStep = 0;                 // 0:候補待ち、2:中心探索、3:向き直り、1:停止判定、4:探索再開
static unsigned long probeStartTime = 0;      // 初検知時刻。中心探索から停止判定まで共通
static unsigned long probeLastSampleTime = 0; // 停止中に最後に測定した時刻
static int probeNearestCm = 0;
static int probeFarthestCm = 0;
static uint8_t probeHits = 0;                 // 停止中に候補を検出できた回数
static unsigned long turnAwayBeepTime = 0;    // 動体を見つけた時のブザー基準時刻
static bool secondBeepPending = false;

// カップ中心探索用
static int centerMinDistance = 0;
static float centerBestHeading = 0.0f;
static uint8_t centerMissCount = 0;
static uint8_t centerRiseCount = 0;


// ライン回避の状態
static bool avoidInitialized = false;
static unsigned long avoidStartTime = 0;
static unsigned long avoidTurnStartTime = 0;
static float avoidTurnTargetDeg = -1.0f;    // 反対向きへの旋回目標（-1は旋回しない）
static uint8_t avoidPhase = 0;              // 0:後退、1:180度旋回
static RobotState stateBeforeAvoid = SEARCH;

static float wrapDeg(float deg) {
  while (deg < 0.0f) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

// baseDegから右回りにdeg度進んだ方位を返す（負の値なら左側）。
static float rightOf(float baseDeg, float deg) {
  return wrapDeg(baseDeg + getHeadingRotationSign() * deg);
}

// 探索の前進方向から右へminOffsetDeg～+SEARCH_FORWARD_SPREAD_DEGの範囲で、ランダムな前進方位を決める。
// 負のminOffsetDegは左側を含む（-SEARCH_FORWARD_SPREAD_DEGで前進方向±SEARCH_FORWARD_SPREAD_DEG）。
static void pickSearchAim(int minOffsetDeg) {
  static bool seeded = false;
  if (!seeded) { randomSeed(micros()); seeded = true; }
  searchAimHeadingDeg = rightOf(searchTravelHeadingDeg,
                                (float)random(minOffsetDeg, SEARCH_FORWARD_SPREAD_DEG + 1));
}

// 探索の前進方向を指定して探索パターンを初期化する。
void resetSearchPattern(float travelHeadingDeg) {
  searchTurnActive = false;
  searchForwarding = false;   // 前進中かどうか
  searchTravelHeadingDeg = travelHeadingDeg;
  // 開始直後・ライン回避直後は向きがほぼ前進方向なので、右側(0～+SPREAD)だけから選び、左回りを避ける。
  pickSearchAim(0);
  searchAiming = true;        // 前進する向きへ旋回中
  searchInitialized = true;   // 探索パターンを初期化済み
  avoidInitialized = false;   // ライン回避中ではない
  probeStep = 0;              // 対象候補の確認待ち
  probeHits = 0;
  turningAway = false;        // 動体から向きを変えている間だけtrue
  secondBeepPending = false;
}

// 対象物を検出したかを返す。接近中も見失ったかを毎周期確認する。
// 探索中はOBSTACLE_LIMIT_CM以内だけを候補とし、接近中は広い範囲で見失いを判定する。
bool detectTarget() {
  // ゴール直後は自陣色の領域を出るまでカップ候補を無視する。
  const int limitCm = (state == SEARCH) ? SEARCH_DETECTION_LIMIT_CM : TARGET_DETECTION_RANGE_CM;
  return !sensors.goalDetected &&
         sensors.distanceCm >= 0 &&
         sensors.distanceCm <= limitCm;
}

// 現在の超音波距離を返す。
int targetDistance() {
  return sensors.distanceCm; // 超音波センサの測定距離（cm）
}

// 動体と判断し、今見ていた方向から右へ90度向きを変えて探索を続ける。
// 1音目のブザーを鳴らし、70ms後に2音目を鳴らす。
static void startTurnAway(unsigned long now) {
  probeStep = 0;
  probeHits = 0;
  turningAway = true;
  stopMotors();
  tone(buzzerPin, 1200, 70);  // 1音目
  secondBeepPending = true;
  turnAwayBeepTime = now;
  searchForwarding = false;
  searchAiming = true;
  searchTurnActive = false;

  const float heading = readHeadingDeg();
  searchAimHeadingDeg = rightOf(heading >= 0.0f ? heading : searchTravelHeadingDeg, 90.0f);
}

static void beginStationaryProbe(unsigned long now) {
  stopMotors();
  probeStep = 1;
  probeLastSampleTime = now;
  probeHits = 0;
}

// 検出不足の直後に同じ候補の判定を繰り返さず、通常の右旋回を再開する。
static bool resumeScanAfterMiss(unsigned long now) {
  probeStep = 4;
  probeLastSampleTime = now;
  searchAiming = false;
  searchForwarding = false;
  return false;
}

// 探索中の対象を確認する。
// 中心に向き直って停止した後、有効な測定値の最大差だけで動体を判定する。
// 未検出は読み飛ばし、検出回数が足りなければ回避せずに探索を続ける。
static bool checkSearchCandidate() {
  const unsigned long now = millis();
  if (turningAway) { // turningAway中は、2音目のブザーが鳴るまで旋回を止める。
    if (secondBeepPending && now - turnAwayBeepTime >= 140UL) {
      tone(buzzerPin, 1200, 70);  // 2音目
      secondBeepPending = false;  // 2音目を鳴らしたので、旋回を再開する
      turnAwayBeepTime = now;     // 2音目のブザーを鳴らした時刻を記録する
    }
    if (secondBeepPending || now - turnAwayBeepTime < 70UL) { // 2音目が鳴っている間は旋回を止める
      stopMotors(); // 旋回を止める
      return true;  // 2音目が鳴っている間は旋回を止めるので、search() の旋回に進まない
    }
    return false;  // 2音目が終わったので、search() の旋回に進む
  }
  if (probeStep == 4) {
    if (now - probeLastSampleTime < 200UL) return false;
    probeStep = 0;
  }

  // 0: 方位を取得できない場合も、現在の向きで停止判定を始める。
  if (probeStep == 0) {
      if (!sensors.targetDetected) return false;

      probeStartTime = now;
      float heading = readHeadingDeg();
      if (heading < 0.0f) {
          beginStationaryProbe(now);
          return true;
      }

      centerMinDistance = sensors.distanceCm;
      centerBestHeading = heading;
      centerMissCount = 0;
      centerRiseCount = 0;

      probeStep = 2;

      rotateInPlace(SEARCH_SLOW_SPEED);
      return true;
  }

  const unsigned long elapsed = now - probeStartTime;
  if (probeStep != 1 && elapsed >= SEARCH_DECISION_MS) {
    return resumeScanAfterMiss(now);
  }
  if (probeStep != 1 && elapsed >= SEARCH_ALIGN_END_MS) {
    beginStationaryProbe(now);
    return true;
  }

  // 1: 停止中の測定だけを比較する。向き直る前の測定値は含めない。
  if (probeStep == 1) {
    stopMotors();
    if (now - probeLastSampleTime >= SEARCH_PROBE_SAMPLE_MS) {
      probeLastSampleTime = now;
      if (sensors.targetDetected) {
        const int d = sensors.distanceCm;
        if (probeHits == 0) {
          probeNearestCm = probeFarthestCm = d;
        } else {
          probeNearestCm = min(probeNearestCm, d);
          probeFarthestCm = max(probeFarthestCm, d);
        }
        if (probeHits < 255) ++probeHits;
        if (probeFarthestCm - probeNearestCm > SEARCH_PROBE_VARIATION_CM) {
          startTurnAway(now); // 停止中に距離が変わった: 動体
          return true;
        }
      }
    }
    // 測定周期が長いときも、期限間際まで3回目の測定を待たない。
    const uint8_t requiredHits = elapsed >= SEARCH_PROBE_FINAL_MS
                                   ? SEARCH_PROBE_MIN_HITS : SEARCH_PROBE_EARLY_HITS;
    if (probeHits >= requiredHits) {
      probeStep = 0;
      state = APPROACH;
      approachTarget();
    } else if (elapsed >= SEARCH_DECISION_MS) {
      return resumeScanAfterMiss(now);
    }
    return true;
  }
  // 2: 低速旋回しながらカップ中心を探す
  if (probeStep == 2) {

      rotateInPlace(SEARCH_SLOW_SPEED);

      if (sensors.targetDetected) {

          int d = sensors.distanceCm;
          centerMissCount = 0;

          if (d < centerMinDistance) {
              float heading = readHeadingDeg();

              if (heading >= 0.0f) {
                  centerMinDistance = d;
                  centerBestHeading = heading;
              }

              centerRiseCount = 0;

          } else if (d >= centerMinDistance
                          + SEARCH_CENTER_DIFF_CM) {
              centerRiseCount++;

          } else {
              centerRiseCount = 0;
          }

      } else {
          centerMissCount++;
          centerRiseCount = 0;
      }

      // 中心を通過したと判断
      if (centerRiseCount >= SEARCH_CENTER_RISE_MAX ||
          centerMissCount >= SEARCH_CENTER_MISS_MAX ||
          elapsed >= SEARCH_SCAN_END_MS) {
          probeStep = 3;
      } else {
          return true;
      }
  }
  // 3: 最短距離を記録した方位へ戻る
  if (probeStep == 3) {
      float heading = readHeadingDeg();

      if (heading < 0.0f) {
          beginStationaryProbe(now);
          return true;
      }

      float error = centerBestHeading - heading;

      while (error > 180.0f) error -= 360.0f;
      while (error < -180.0f) error += 360.0f;

      // 最短距離の方位に到達
      if (fabs(error) <= SEARCH_CENTER_TOLERANCE) {
          beginStationaryProbe(now);
          return true;
      }

      // 低速で方位を修正
      if (error * getHeadingRotationSign() > 0) {
          rotateInPlace(SEARCH_SLOW_SPEED);
      } else {
          drive(-SEARCH_SLOW_SPEED, SEARCH_SLOW_SPEED);
      }

      return true;
  }
  return false;
}

// 対象を検出したら中心合わせ・判定を優先し、通常は右旋回と1秒前進を繰り返す。
void search() {
  if (!searchInitialized) resetSearchPattern();
  if (checkSearchCandidate()) {
    searchTurnActive = false;
    return;
  }

  const unsigned long now = millis();
  if (searchForwarding) {
    if (now - searchPhaseStartTime < 1000UL) {
      moveForward(FORWARD_SPEED);
      return;
    }
    searchForwarding = false;
  }

  if (!searchTurnActive) {
    searchTurnActive = true;
    searchPhaseStartTime = now;
    searchSpinLastTime = now;
  }
  const bool timedOut = now - searchPhaseStartTime >= SEARCH_TURN_MS;

  if (searchAiming) {
    // 方位を通り過ぎても、次の一周を待たずに前進する。
    if (!timedOut && !turnRightToHeading(searchAimHeadingDeg)) return;
    searchAiming = false;
    if (turningAway) {
      turningAway = false;
      // 動体を避けた後は、残り時間だけ右旋回して周囲を確認する。
      if (!timedOut) {
        searchSpinLastTime = now;
        rotateInPlace(ROTATE_SPEED);
        return;
      }
    }
  } else {
    const unsigned long dt = now - searchSpinLastTime;
    searchSpinLastTime = now;
    if (dt <= FIXED_HEADING_MAX_STEP_MS) {
      fixedHeadingAdjust(FIXED_HEADING_DEG_PER_MS * (float)dt);
    }
    if (!timedOut) {
      rotateInPlace(ROTATE_SPEED);
      return;
    }
  }

  searchTurnActive = false;
  searchForwarding = true;
  searchPhaseStartTime = now;
  moveForward(FORWARD_SPEED);
}

static uint8_t cupMissCount = 0;

void resetCupLost() { cupMissCount = 0; }

// 前方APPROACH_LIMIT_CM以内にカップがない状態が続いたらtrue。運搬・ゴール処理中に使う。
bool cupLost() {
  const int d = sensors.distanceCm;
  if (d >= 0 && d <= APPROACH_LIMIT_CM) cupMissCount = 0;
  else if (cupMissCount < 255) ++cupMissCount;
  return cupMissCount >= CARRY_CUP_LOST_SAMPLES;
}

// 検出した方向へ直進し、接近距離に入ったら運搬へ移る。
void approachTarget() {
  const int distanceCm = sensors.distanceCm;

  // 対象を見失った状態がCUP_LOST_SAMPLES回続いたら探索へ戻る（単発の測定失敗では戻らない）。
  static uint8_t lostCount = 0;
  if (!sensors.targetDetected) {
    if (++lostCount >= CUP_LOST_SAMPLES) {
      lostCount = 0;
      stopMotors();
      state = SEARCH;
    }
    return;
  }
  lostCount = 0;
  // 接近完了時はゴール方向を向くDIRECTION
  if (distanceCm >= 0 && distanceCm <= APPROACH_LIMIT_CM) {
    sensors.targetDetected = false;
    grabCup(); // カップを掴んだ: 停止して運搬を初期化する
    state = DIRECTION; // ゴール方向を向く
    return;
  }

  moveForward(100);
}

// 状態sで「ラインを踏んだ」とみなす床色かを返す。
// 黒（外周）と相手チーム色は、どの状態でも回避して離れる。
// 自チーム色は、運搬中(CARRY)はゴール、ゴール処理中(GOAL)は自陣なので回避しない。
// ゴール直後(goalDetected)は自陣のラインから出る途中なので、自チーム色も回避しない。
bool isLineContact(RobotState s) {
  const FloorColor color = sensors.floorColor;
  if (color == FLOOR_BLACK || isOpponentColor(color)) return true;
  return color == MY_TEAM_COLOR && !sensors.goalDetected &&
         (s == SEARCH || s == APPROACH);
}

// ライン接触の回避(AVOID)を開始する。回避後に戻る状態fromを記録する。
static unsigned long avoidEndTime = 0;   // 前回の回避を終えた時刻（0はまだ一度も終えていない）
static uint8_t avoidReentryCount = 0;    // 回避直後にまたラインを踏んだ回数

void beginAvoid(RobotState from) {
  // 回避直後に再びラインを踏む状態が続く場合は、探索へ抜けるようにする。
  if (avoidEndTime != 0 && millis() - avoidEndTime <= AVOID_REENTRY_MS) {
    if (++avoidReentryCount >= AVOID_REENTRY_MAX) {
      avoidReentryCount = 0;
      from = SEARCH;
    }
  } else {
    avoidReentryCount = 0;
  }
  stateBeforeAvoid = from;
  avoidStartTime = millis();
  avoidTurnTargetDeg = -1.0f;
  avoidPhase = 0;
  avoidInitialized = true;
  state = AVOID;
}

// 回避を終え、回避前の状態に応じた続きの処理へ戻る。
static void endAvoid() {
  stopMotors();
  avoidInitialized = false;
  avoidEndTime = millis();

  if (stateBeforeAvoid == CARRY || stateBeforeAvoid == DIRECTION) {
    // 運搬中: ライン脱出後にゴール方位へ向き直してから、再びゴールへ前進する。
    resetCarryMotion();
    state = DIRECTION;
  } else if (stateBeforeAvoid == GOAL) {
    // ゴール処理中: ライン脱出後、ゴール後の処理の続きから再開する。
    resumeGoalAfterAvoid(avoidEndTime - avoidStartTime);
  } else {
    // 探索・接近中: 接近中だった対象は見失ったものとして探索へ戻る。
    // 同じラインへ戻らないよう、探索の前進方向を脱出した向き（反対向き）に変える。
    sensors.targetDetected = false;
    resetSearchPattern(avoidTurnTargetDeg >= 0.0f ? avoidTurnTargetDeg : NORTH_HEADING_DEG);
    state = SEARCH;
  }
}

// ラインを踏んだら、AVOID_BACK_MS 後退してから180度旋回する。
// 回避後は回避前の状態に応じて続きの動作を変える。
//   SEARCH/APPROACH: 探索の前進方向を旋回後の向き（反対向き）にして探索へ戻る
//   CARRY          : ゴール方位へ向き直して運搬を再開する
//   GOAL           : ゴール処理の続きを再開する
void avoidObstacle() {
  if (!avoidInitialized) beginAvoid(SEARCH); // 想定外の経路でAVOIDに入った場合の保険

  const unsigned long now = millis();

  // 例外処理:回避が長引いた場合は探索へ抜ける。
  if (now - avoidStartTime >= AVOID_MAX_MS) {
    avoidEndTime = now;
    resumeSearch(); // 停止し、探索状態へ戻す（avoidInitializedも解除される）
    return;
  }

  // 0: 一定時間後退
  if (avoidPhase == 0) {
    if (now - avoidStartTime < AVOID_BACK_MS) {
      moveBackward(BACKWARD_SPEED);
      return;
    }
    stopMotors();
    // 方位が取れれば現在方位+180度を目標にする。取れない場合は旋回時間で180度回る。
    const float heading = readHeadingDeg();
    if (heading >= 0.0f) {
      avoidTurnTargetDeg = heading + 180.0f;
      if (avoidTurnTargetDeg >= 360.0f) avoidTurnTargetDeg -= 360.0f;
    } else {
      avoidTurnTargetDeg = -1.0f;
    }
    avoidTurnStartTime = now;
    avoidPhase = 1;
    return;
  }

  // 1: その場で180度旋回。終わらない場合は上限時間で打ち切る。
  bool turned;
  if (avoidTurnTargetDeg >= 0.0f) {
    turned = turnToHeading(avoidTurnTargetDeg) ||
             now - avoidTurnStartTime >= AVOID_TURN_TIMEOUT_MS;
  } else {
    rotateInPlace(ROTATE_SPEED);
    turned = now - avoidTurnStartTime >= ROTATE_180_TIME_MS;
  }
  if (turned) endAvoid();
}
