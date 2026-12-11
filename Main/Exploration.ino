#include <Arduino.h>
#include "RobotConfig.h"

// 探索の旋回は常に右回りだけで行う（左へ回るのは候補検出直後の微調整だけ）。
//   1) 今の向きから右へ45度ずつ6回(270度)回りながら距離を見る
//   2) 続けて探索の前進方向の左端(前進方向-SEARCH_FORWARD_SPREAD_DEG)まで右回りで進む
//   3) 前進方向±SEARCH_FORWARD_SPREAD_DEGのランダムな向きへ右回りで向き、1秒前進する
// 方位が増える向きはロボットごとに違うため、右回り基準の角度はrightOf()で計算する。
static float searchScanStartDeg = -1.0f; // 今回の回転確認を始めた向き（-1は未記録）
static bool searchForwarding = false;
static bool searchAiming = false;          // 前進する向きへ旋回中
static float searchAimHeadingDeg = NORTH_HEADING_DEG; // 今回の前進方位
static unsigned long searchPhaseStartTime = 0;
static bool searchInitialized = false;
static float searchTravelHeadingDeg = NORTH_HEADING_DEG; // 探索で前進する向き
static bool turningAway = false;    // 動体から向きを変えている間だけtrue

// 対象候補の確認（右回転で検出 → 少し左へ戻す → 2秒停止して判定）
static uint8_t probeStep = 0;                 // 0:候補待ち、1:少し左へ旋回中、2:停止して判定中
static unsigned long probeStartTime = 0;      // 各段階の開始時刻
static unsigned long probeLastSampleTime = 0; // 停止中に最後に測定した時刻
static int probeNearestCm = 0;
static int probeFarthestCm = 0;
static uint8_t probeHits = 0;                 // 停止中に候補を検出できた回数
static uint8_t probeMisses = 0;               // 停止中に候補を見失った回数
static unsigned long turnAwayBeepTime = 0;    // 動体を見つけた時のブザー基準時刻
static bool secondBeepPending = false;

// カップ中心を探す用
static unsigned long searchSpinTargetMs = 0;  // 今回の回転確認で回す時間（0は未開始）
static unsigned long searchSpunMs = 0;        // 回した時間（停止中は加算しない）
static unsigned long searchSpinLastTime = 0;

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
  searchSpinTargetMs = 0;
  searchForwarding = false;   // 前進中かどうか
  searchTravelHeadingDeg = travelHeadingDeg;
  // 開始直後・ライン回避直後は向きがほぼ前進方向なので、右側(0～+SPREAD)だけから選び、左回りを避ける。
  pickSearchAim(0);
  searchAiming = true;        // 前進する向きへ旋回中
  searchInitialized = true;   // 探索パターンを初期化済み
  avoidInitialized = false;   // ライン回避中ではない
  probeStep = 0;              // 対象候補の確認待ち
  probeHits = probeMisses = 0;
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
  probeHits = probeMisses = 0;
  turningAway = true;
  stopMotors();
  tone(buzzerPin, 1200, 70);  // 1音目
  secondBeepPending = true;
  turnAwayBeepTime = now;
  searchForwarding = false;
  searchAiming = true;
  searchSpinTargetMs = 0;

  const float heading = readHeadingDeg();
  searchAimHeadingDeg = rightOf(heading >= 0.0f ? heading : searchTravelHeadingDeg, 90.0f);
}

// 探索中の対象を確認する。
// 右回転中にSEARCH_DETECTION_LIMIT_CM以内を測定したら、
// SEARCH_PROBE_HOLD_MS停止して距離を見る。
// 距離がほぼ変わらず検出が続けばカップとしてAPPROACHへ、
// 距離が変わる・見失うなら動体として右へ90度向きを変え、探索を続ける。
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
  // 0: 右回転中の候補待ち。検出したらその場で停止し、判定へ進む。
  if (probeStep == 0) {
    if (!sensors.targetDetected) return false;
    probeStep = 2;
    probeStartTime = now;
    rotateInPlace(ROTATE_SPEED);
    return true;
  }
  // 1: 停止して判定。SEARCH_PROBE_HOLD_MSの間、距離を測り続ける。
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
      } else if (++probeMisses > SEARCH_PROBE_MAX_MISS) {
        startTurnAway(now);   // 候補を見失った: 動体
        return true;
      }
    }
    if (now - probeStartTime >= SEARCH_PROBE_HOLD_MS) {
      if (probeHits >= SEARCH_PROBE_MIN_HITS) {
        // 2秒間ほぼ動かず検出し続けた: カップと判断して接近する。
        probeStep = 0;
        state = APPROACH;
      } else {
        startTurnAway(now);
      }
    }
  return true;
  }
  // 2: 検出後も右回転を続け、時間が来たら停止して判定へ進む。
  if (now - probeStartTime < SEARCH_CONTINUE_MS) {
    rotateInPlace(ROTATE_SPEED);
    return true;
  }
  stopMotors();
  // 固定方位モードでは、続けて回った分を推定方位へ反映する。
  fixedHeadingAdjust(FIXED_HEADING_DEG_PER_MS * (float)(now - probeStartTime));
  probeStep = 1;                         // 停止して判定する段階へ
  probeStartTime = now;
  probeLastSampleTime = now;
  probeHits = probeMisses = 0;
  return true;
}

// 右回りで確認 → 前進方向±30度のランダムな向きへ右回りで向く → 1秒前進、を繰り返す。
void search() {
  if (!searchInitialized) resetSearchPattern();
  if (checkSearchCandidate()) return;

  if (searchAiming) {
    if (turnRightToHeading(searchAimHeadingDeg)) {
      searchAiming = false;
      searchForwarding = !turningAway;
      if (turningAway) {
        searchSpinTargetMs = 0;
      }
      turningAway = false;
      searchPhaseStartTime = millis();
    }
    return;
  }

  if (searchForwarding) {
    if (millis() - searchPhaseStartTime < 1000UL) {
      moveForward(FORWARD_SPEED);
      return;
    }
    stopMotors();
    searchForwarding = false;
    searchSpinTargetMs = 0;
    return;
  }

  // 回転確認の開始方位を記録する（方位が取れない間は旋回せず待つ）。
  const unsigned long now = millis();
  if (searchSpinTargetMs == 0) {
    pickSearchAim(-SEARCH_FORWARD_SPREAD_DEG);
    float diffDeg = 0.0f;
    const float h = readHeadingDeg();
    if (h >= 0.0f) {
      diffDeg = (searchAimHeadingDeg - h) * getHeadingRotationSign();
      while (diffDeg > 180.0f) diffDeg -= 360.0f;
      while (diffDeg < -180.0f) diffDeg += 360.0f;
    }
    float totalDeg = 360.0f + diffDeg;
    if (totalDeg < 270.0f) totalDeg = 270.0f;
    searchSpinTargetMs = (unsigned long)(totalDeg * (float)ROTATE_180_TIME_MS / 180.0f);
    searchSpunMs = 0;
    searchSpinLastTime = now;
  }
  // 回している間だけ時間を加算する
  const unsigned long dt = now - searchSpinLastTime;
  searchSpinLastTime = now;
  if (dt <= FIXED_HEADING_MAX_STEP_MS) {
    searchSpunMs += dt;
    fixedHeadingAdjust(FIXED_HEADING_DEG_PER_MS * (float)dt); // 固定方位モードの推定方位へ反映
  }

  if (searchSpunMs >= searchSpinTargetMs) {
    // 1回転して前進方位付近を向いた: そのまま前進する。
    stopMotors();
    searchSpinTargetMs = 0;
    searchForwarding = true;
    searchPhaseStartTime = now;
    return;
  }
  rotateInPlace(ROTATE_SPEED);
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

  // 例外処理: 回避が長引いた場合は探索へ抜ける。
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
