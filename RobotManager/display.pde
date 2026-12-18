// 各Zumoの情報を画面に表示する
// id：ロボット番号
// x、y：表示領域の左上の座標
void drawZumo(int id, float x, float y) {

  // 画面を4分割したときの各領域の幅と高さ
  float pw = width / 2.0;
  float ph = height / 2.0;

  // Zumoのタイトルを表示する
  fill(255);
  textAlign(LEFT, TOP);
  textSize(20);
  text("ZUMO " + (id + 1), x + 20, y + 20);
  //COM番号表示
  textSize(16);
  fill(180);
  text(portNames[id], x + 20, y + 50);

  // RUN / STOPの表示
  // 通信が有効で、データが正常に届いているか確認する
  boolean communicationOK =
    enabled[id] &&
    connected[id] &&
    received[id] &&
    millis() - lastReceiveTime[id] <= TIMEOUT_MS;

  // 通信が正常で、ロボットの状態がRUNの場合
  boolean showRun = communicationOK && state[id] == 1;

  // RUNの場合は緑色、STOPの場合は灰色にする
  if (showRun) {
    fill(0, 255, 100);
  } else {
    fill(100);
  }

  // RUN / STOPを表す丸を描画する
  noStroke();
  ellipse(x + 45, y + 100, 28, 28);

  // ロボットの動作状態を文字で表示する
  fill(255);
  textSize(16);
  text(showRun ? "RUN" : "STOP",
       x + 68, y + 91);

  // 現在の動作モードを表示する
  textSize(19);
  text("MODE: " + getModeName(id), x + 20, y + 135);

  // 接続・受信状態を表示する
  // データを受信している場合は緑色、受信していない場合は赤色にする
  fill(received[id] ? color(0, 255, 100) : color(255, 100, 100));
  textSize(16);
  text(received[id] ? "RECEIVING" : "NO DATA",
       x + 20, y + 165);

  // カラーセンサの表示
  fill(255);
  textAlign(RIGHT, TOP);
  textSize(16);
  text("Color", x + pw - 30, y + 25);

  // センサから取得した色を四角形で表示する
  colorMode(RGB, 255);
  color c = color(sensorColor[id][0],
       sensorColor[id][1],
       sensorColor[id][2]);
  fill(c);
  stroke(255);
  rectMode(CORNER);
  rect(x + pw - 80, y + 45, 60, 40);
  strokeWeight(2);

  // ロボットの車体と進行方向を表示する
  // pitchの値に応じて車体の向きを変える
  drawCar(x + pw / 2, y + ph / 2 + 20, pitch[id], roll[id]);
  drawCompass(x + pw/2, y + ph/2 + 20, facing[id]);
  drawRadar(x + pw/2, y + ph/2 - 70, distanceCm[id]);
  drawMotorBars(x + pw / 2, y + ph / 2 + 20, motorLeft[id], motorRight[id]);
  drawPitchIndicator(x + 35, y + 245, pitch[id]);
  drawRollIndicator(x + 35, y + 335, roll[id]);

  // ロボットの傾きの数値を表示する
  fill(255);
  textAlign(LEFT, BOTTOM);
  textSize(18);
  
  // 物体までの距離を表示する
  fill(255);
  textAlign(RIGHT, BOTTOM);
  textSize(18);
}


//ロボットの車体, 現在向いている方角, 左右のモータ速度, 物までの距離
void drawCar(float x, float y, float pitchDeg, float rollDeg) {
  // 現在の座標や回転などの描画設定を保存する
  pushMatrix();
  // 車体の描画位置を指定する
  translate(x, y);
  
  // 車体サイズ
  stroke(255);
  strokeWeight(2);
  fill(100);
  
  rectMode(CENTER);
  rect(0,0,55,75);
  
  //中央姿勢マーカ
  noStroke();
  if (abs(pitchDeg) > 10 || abs(rollDeg) > 10) {
    fill(255, 150, 0);
  } else {
    fill(0, 220, 100);
  }
  ellipse(0, 0, 18, 18);

  // 保存していた描画設定に戻す
  popMatrix();
  // 次の描画に影響しないように設定を戻す
  rectMode(CORNER);
  strokeWeight(1);
}

// ロボットの動作モードを取得する
// id：ロボット番号
String getModeName(int id) {
  return robotState[id];
}

void drawMotorBars(float cx, float cy, int leftMotor, int rightMotor){
  float maxMotor = 200.0;
  float leftRatio = constrain(abs(leftMotor) / maxMotor, 0, 1);
  float rightRatio = constrain(abs(rightMotor) / maxMotor, 0, 1);
  float barHeight = 100;
  float barWidth = 18;
  drawSingleMotorBar(
    cx - 80,
    cy,
    leftMotor,
    leftRatio,
    barWidth,
    barHeight,
    "L"
  );
  drawSingleMotorBar(
    cx + 80,
    cy,
    rightMotor,
    rightRatio,
    barWidth,
    barHeight,
    "R"
  );
}
void drawSingleMotorBar(float x, float y, int motor, float ratio, float bw, float bh, String label){
  stroke(255);
  noFill();
  // 外枠
  rect(x - bw/2, y - bh, bw, bh * 2);
  // 0ライン
  stroke(180);
  line(x - bw/2, y, x + bw/2, y);
  // 色
  if (ratio > 0.8) {
    fill(255,80,80);
  } else {
    fill(0,255,100);
  }
  noStroke();
  if (motor >= 0) {
    // 正転
    rect(x - bw/2, y - bh * ratio, bw, bh * ratio);
  } else {
    // 逆転
    rect(x - bw/2, y, bw, bh * ratio);
  }
  fill(255);
  textAlign(CENTER, CENTER);
  text(label, x, y + bh + 15);
  
  textSize(12);
  fill(180);
  
  text(motor, x, y + bh + 32);
}

// コンパス表示
void drawCompass(float cx,float cy,String facing){
  float r = 60;

  stroke(100);
  noFill();

  textAlign(CENTER,CENTER);
  textSize(18);

  // North
  fill(facing.equals("North") ? color(0,255,100) : color(180));
  text("N",cx,cy-r);

  // South
  fill(facing.equals("South") ? color(0,255,100) : color(180));
  text("S",cx,cy+r);

  // West
  fill(facing.equals("West") ? color(0,255,100) : color(180));
  text("W",cx-r,cy);

  // East
  fill(facing.equals("East") ? color(0,255,100) : color(180));
  text("E",cx+r,cy);
}

// 前方距離センサ表示
void drawRadar(float x,float y,int dist){
  pushMatrix();
  translate(x,y);

  stroke(100);
  noFill();

  // レーダー波
  arc(0,0,90,90,-PI,0);

  if(dist >= 0){

    float d=constrain(dist,0,100);

    float targetY=map(d,0,100,-5,-35);

    noStroke();

    if(dist < 15){
      fill(255,80,80);
    }
    else if(dist < 30){
      fill(255,220,0);
    }
    else{
      fill(0,255,100);
    }

    ellipse(0,targetY,10,10);

    fill(255);
    textAlign(CENTER,BOTTOM);
    textSize(12);
    text(dist+"cm",0,targetY-10);
  }
  popMatrix();
}

// 前後傾き（左側面から見た車体）
void drawPitchIndicator(float x, float y, float pitchDeg) {
  float w = 75;
  float h = tan(radians(constrain(pitchDeg, -25, 25))) * w / 2;

  // タイトル
  fill(180);
  textAlign(LEFT, TOP);
  textSize(14);
  text("PITCH  SIDE", x, y - 30);

  // 水平基準
  stroke(100);
  strokeWeight(1);
  line(x, y, x + w, y);

  // 傾斜線
  stroke(0, 255, 100);
  strokeWeight(3);
  line(x, y + h, x + w, y - h);

  // 前後方向
  fill(160);
  textAlign(CENTER, TOP);
  textSize(10);
  text("BACK", x, y + 24);
  text("FRONT", x + w, y + 24);

  // 角度
  fill(255);
  textAlign(LEFT, CENTER);
  textSize(14);
  text(nf(pitchDeg, 1, 1) + "°", x + w + 18, y);

  strokeWeight(1);
}
// 左右傾き（後方から見た車体）
void drawRollIndicator(float x, float y, float rollDeg) {
  float w = 75;
  float h = tan(radians(constrain(rollDeg, -25, 25))) * w / 2;

  // タイトル
  fill(180);
  textAlign(LEFT, TOP);
  textSize(14);
  text("ROLL  REAR", x, y - 30);

  // 水平基準
  stroke(100);
  strokeWeight(1);
  line(x, y, x + w, y);

  // 傾斜線
  stroke(0, 255, 100);
  strokeWeight(3);
  line(x, y - h, x + w, y + h);

  // 左右方向
  fill(160);
  textAlign(CENTER, TOP);
  textSize(10);
  text("LEFT", x, y + 24);
  text("RIGHT", x + w, y + 24);

  // 角度
  fill(255);
  textAlign(LEFT, CENTER);
  textSize(14);
  text(nf(rollDeg, 1, 1) + "°", x + w + 18, y);

  strokeWeight(1);
}
