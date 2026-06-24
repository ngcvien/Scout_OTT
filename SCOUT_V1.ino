/* =========================================================================
 * DỰ ÁN: XE TỰ HÀNH DÒ LINE & GIẢI MÊ CUNG (STM32F103C8T6)
 * ========================================================================= */

// #include <Wire.h>
#include <SoftWire.h>
#include <AsyncDelay.h>
bool isDebug = false;
// bool isDebug = true;

// KHỐI 1: KHAI BÁO PIN MAPPING


// 1. Cảm biến Dò Line (5 mắt Analog)
const int LINE_PINS[5] = { PA4, PA3, PA2, PA1, PA0 };
int lineValues[5];
const int SENSOR_WEIGHTS[5] = { 0, 1000, 2000, 3000, 4000 };
const int NOISE_THRESHOLD = 1500;  // Ngưỡng nhận diện vạch đen


// Giá trị nhỏ nhất (Trắng) và lớn nhất (Đen) cho từng mắt
int sensorMin[5] = { 4095, 4095, 4095, 4095, 4095 };        // Ban đầu đặt mức cao nhất
int sensorMax[5] = { 0, 0, 0, 0, 0 };                       // Ban đầu đặt mức thấp nhất
int sensorThreshold[5] = { 1500, 1500, 1500, 1500, 1500 };  // Ngưỡng động sau khi Calib

// 2. Cảm biến Mê Cung (Quét 2 nhịp)
// const int MAZE_RX_PINS[4] = { PB0, PA7, PA6, PA5 };  // Thu: Trái, Trước Trái, Trước Phải, Phải
const int MAZE_RX_PINS[4] = { PA5, PA6, PA7, PB0 };  // Thu: Trái, Trước Trái, Trước Phải, Phải
const int TX_DIAGONAL = PB12;                        // Phát: 2 mắt Hông (Trái & Phải)
const int TX_FRONT = PB13;                           // Phát: 2 mắt Trước

// 3. Điều khiển Động cơ (TB6612FNG)
const int PWMA = PA8;  // Tốc độ Trái (Timer 1)
const int PWMB = PA9;  // Tốc độ Phải (Timer 1)
const int AIN1 = PB3;
const int AIN2 = PB4;  // Chiều quay Trái
const int BIN1 = PB10;
const int BIN2 = PB11;  // Chiều quay Phải

// 4. Cảm biến MPU6050 & Camera
const int MPU_INT = PB5;        // Chân ngắt MPU6050
const int CAMERA_START = PB14;  // Chân nhận tín hiệu Start từ Camera

// 5. Giao diện Người dùng (UI)
const int BTN_MODE = PA11;
const int BTN_ACTION = PA12;
const int BTN_CALIBRATE = PB1;
const int BUZZER = PA10;
// const int BUZZER = PB15;
const int STATUS_LED = PC13;  // LED tích hợp trên mạch

// Biến cho Thuật toán PID Dò Line==================================================
// float Kp = 0.41;
// float Ki = 0.0;
// float Kd = 168.0;

// float Kp = 0.7;
// float Ki = 0.0;
// float Kd = 290.0;

// float Kp = 0.35;
// float Ki = 0.0;
// float Kd = 110.0;

// float Kp = 0.45;
float Kp = 0.8;
float Ki = 0.0;
float Kd = 140.0;

// float Kp = 20.0;
// float Ki = 0.0;
// float Kd = 800.0;


int P = 0, I = 0, D = 0;
int previousError = 0;



unsigned long crossroadStartTime = 0;  // Biến lưu thời gian để lọc nhiễu ngã 3

// Tốc độ chạy thẳng mặc định (Từ 0 đến 255) - Mới test nên để chậm
const int BASE_SPEED = 160;
bool isCrossroadDetected = false;  // Cờ báo hiệu khi xe gặp vạch cắt ngang

// Hệ số PID bám tường ===============================================================
float kp_maze = 0.2;
float kd_maze = 0.0;
int last_mazeError = 0;


// mảng toàn cục để lưu giá trị 4 mắt IR
int mazeValues[4];

bool isAutoLeft = true;

// --- GÓC MỤC TIÊU VÀ ĐỘ LỆCH CHO RẼ (DÙNG ĐỂ HIỆU CHUẨN) ---
float targetAngleLeft = 82.0;   // Góc mục tiêu cho rẽ trái
float targetAngleRight = 82.0;  // Góc mục tiêu cho rẽ phải
float angleOffsetLeft = 13.0;    // Độ lệch trừ đi khi rẽ trái (hiệu chuẩn)
float angleOffsetRight = 17.0;   // Độ lệch trừ đi khi rẽ phải (hiệu chuẩn)

// Khai báo giả lập I2C trên 2 chân PB9 (SDA) và PB8 (SCL)
SoftWire sw(PB9, PB8);

// Tăng buffer lên 16 byte để đủ chỗ lưu dữ liệu đọc từ MPU6050
char txBuf[16];
char rxBuf[16];

const int MAZE_STOP_THRESHOLD = 60;  // Dí sát tường, phải phanh gấp (ngưỡng cũ)
const int MAZE_SLOW_THRESHOLD = 10;  // Bắt đầu thấy tường lờ mờ ở xa, phải giảm tốc (MỚI)

// --- CÁC BIẾN CHO TURN CHAINING (CHUỖI RẼ) ---
int currentTurnDelay = 60;         // Biến delay sẽ thay đổi linh hoạt
const int NORMAL_TURN_DELAY = 60;  // Mức delay chuẩn khi vào ngã tư mới
const int STOP_TURN_DELAY = 200;   // Mức delay chuẩn khi vào ngã tư mới
const int CHAIN_TURN_DELAY = 50;   // Mức delay khi rẽ liên tiếp (Ngã tư chữ U, Zig-zag)

// --- HỆ SỐ CHUẨN HÓA CẢM BIẾN IR (Quy đổi về 100) ---
// --- KHỐI 1: CẬP NHẬT BIẾN HIỆU CHUẨN ---
float LEFT_SCALE = 100.0 / 250.0;
float RIGHT_SCALE = 100.0 / 209.0;
float FRONT_LEFT_SCALE = 100.0 / 750.0;
float FRONT_RIGHT_SCALE = 100.0 / 750.0;

// Các biến lưu giá trị Raw tại tâm để tính Scale
int rawL_Center = 0;
int rawR_Center = 0;
int rawFL_Center = 0;
int rawFR_Center = 0;

float gyroRateZ = 0.0;  // Lưu tốc độ góc xoay hiện tại

// Các biến lưu giá trị sau khi đã xử lý
int mazeValL, mazeValR, mazeValFL, mazeValFR;
int mazeError = 0;  // Sai số PID
bool hasLeftWall = false, hasRightWall = false, hasFrontWall = false;
// Ngưỡng nhìn xa (Phát hiện từ xa để cua vòng cung hoặc thoát mê cung)
const int MAZE_FAR_DIA_THRESHOLD = 3;
const int MAZE_FAR_FRONT_THRESHOLD = 4;

// Các biến cờ (Flag) cho ngưỡng nhìn xa
bool hasLeftWallFar = false;
bool hasRightWallFar = false;
bool hasFrontWallFar = false;

// Beep debug không blocking
const int DBG_BEEP_ON_MS = 105;
const int DBG_BEEP_OFF_MS = 115;

bool dbgBeepActive = false;
bool dbgBeepState = false;
int dbgBeepRemain = 0;
unsigned long dbgBeepLastTime = 0;

void startDebugBeep(int times) {
  if (isDebug) return;

  dbgBeepActive = true;
  dbgBeepState = true;
  dbgBeepRemain = times * 2;  // HIGH + LOW tính là 2 pha
  dbgBeepLastTime = millis();

  digitalWrite(BUZZER, HIGH);
}

void updateDebugBeep() {
  if (!dbgBeepActive) return;

  unsigned long now = millis();
  int interval = dbgBeepState ? DBG_BEEP_ON_MS : DBG_BEEP_OFF_MS;

  if (now - dbgBeepLastTime >= interval) {
    dbgBeepLastTime = now;
    dbgBeepState = !dbgBeepState;
    dbgBeepRemain--;

    if (dbgBeepRemain <= 0) {
      dbgBeepActive = false;
      dbgBeepState = false;
      digitalWrite(BUZZER, LOW);
    } else {
      digitalWrite(BUZZER, dbgBeepState ? HIGH : LOW);
    }
  }
}

void delayWithDebugBeep(unsigned long ms) {
  unsigned long start = millis();

  while (millis() - start < ms) {
    updateDebugBeep();
    delay(1);
  }
}


// KHỐI 2: MÁY TRẠNG THÁI (STATE MACHINE)

enum SystemState {
  STATE_WAIT_LINE,   // Chờ xuất phát dò line
  STATE_RUN_LINE,    // Đang chạy dò line
  STATE_TRANSITION,  // Xe qua ngã 3, phanh lại, chuyển chế độ
  STATE_WAIT_MAZE,   // Chờ xuất phát giải mê cung (Camera kích hoạt)
  STATE_RUN_MAZE,    // Đang chạy giải mê cung
  STATE_CALIBRATE    // Chế độ học màu môi trường
};
SystemState currentState = STATE_WAIT_LINE;  // Trạng thái mặc định ban đầu

// Biến cho MPU6050
const int MPU_ADDR = 0x68;  // Địa chỉ I2C mặc định của MPU6050
float gyroZ_offset = 0;     // Điểm mù (sai số tĩnh) của Gyro
float currentYaw = 0.0;     // Góc xoay hiện tại của xe (Độ)
unsigned long lastTimeMPU = 0;


// KHỐI 3: HÀM KHỞI TẠO (SETUP)===========================

void setup() {
  delay(200);

  if (isDebug) {
    Serial.begin(115200);  // Mở cổng Serial để debug lên máy tính
  }
  setupMPU();

  // Setup I/O Động cơ
  pinMode(PWMA, OUTPUT);
  if (!isDebug) { pinMode(PWMB, OUTPUT); }
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // Setup I/O Mê cung (LED phát)
  pinMode(TX_DIAGONAL, OUTPUT);
  pinMode(TX_FRONT, OUTPUT);
  digitalWrite(TX_DIAGONAL, LOW);  // Đảm bảo LED tắt lúc mới bật máy
  digitalWrite(TX_FRONT, LOW);

  // Setup I/O Giao diện & Camera
  pinMode(BTN_MODE, INPUT_PULLUP);
  pinMode(BTN_ACTION, INPUT_PULLUP);
  pinMode(BTN_CALIBRATE, INPUT_PULLUP);
  pinMode(CAMERA_START, INPUT_PULLDOWN);  // Kéo xuống chờ Camera kích HIGH
  if (!isDebug) {
    pinMode(BUZZER, OUTPUT);
  }
  pinMode(STATUS_LED, OUTPUT);

  // Setup I/O MPU6050
  pinMode(MPU_INT, INPUT);


  // Khởi tạo xong, kêu 1 tiếng bíp
  digitalWrite(BUZZER, HIGH);
  delay(100);
  digitalWrite(BUZZER, LOW);
  // Serial.println("Khoi tao he thong thanh cong! Cho lenh...");
}


// KHỐI 4: VÒNG LẶP CHÍNH (LOOP) =======================================

void loop() {

  updateDebugBeep();

  static unsigned long btnModeHoldStart = 0;
  static bool btnModeHoldFired = false;
  // --- ĐỌC NÚT NHẤN (CHỐNG DỘI) ---
  static unsigned long lastBtnTime = 0;
  bool btnMode = digitalRead(BTN_MODE);
  bool btnAction = digitalRead(BTN_ACTION);
  bool btnCalib = digitalRead(BTN_CALIBRATE);

  // *** NẤN MODE: CÓ THỂ THOÁT TỪ RUN_MAZE VỀ WAIT_LINE ***
  if (btnMode == LOW && millis() - lastBtnTime > 250) {
    if (btnModeHoldStart == 0) {
      btnModeHoldStart = millis();
      btnModeHoldFired = false;
    }
    // Giữ 800ms -> đổi thuật toán
    if (!btnModeHoldFired && millis() - btnModeHoldStart >= 800) {
      btnModeHoldFired = true;
      isAutoLeft = !isAutoLeft;
      setMotorSpeed(0, 0);
      beep(isAutoLeft ? 2 : 3);
      lastBtnTime = millis();
    }
  } else if (btnMode == HIGH && btnModeHoldStart > 0) {
    // Nhả tay MODE
    if (!btnModeHoldFired && millis() - lastBtnTime > 250) {
      // Nhấn nhanh -> ĐỔI STATE
      setMotorSpeed(0, 0);
      if (currentState == STATE_WAIT_LINE) currentState = STATE_WAIT_MAZE;
      else if (currentState == STATE_WAIT_MAZE) currentState = STATE_WAIT_LINE;
      else if (currentState == STATE_RUN_MAZE) currentState = STATE_WAIT_LINE;  // *** THOÁT MÊ CUNG ***
      else if (currentState == STATE_RUN_LINE) currentState = STATE_WAIT_LINE;
      beep(1);
      lastBtnTime = millis();
    }
    btnModeHoldStart = 0;
  }

  // 2. LOGIC Ở TRẠNG THÁI CHỜ LINE
  if (currentState == STATE_WAIT_LINE) {
    if (btnCalib == LOW && millis() - lastBtnTime > 250) {
      calibrateLineSensors();
      currentState = STATE_RUN_LINE;
      lastBtnTime = millis();
    } else if (btnAction == LOW && millis() - lastBtnTime > 250) {
      currentState = STATE_RUN_LINE;
      beep(1);
      lastBtnTime = millis();
    }
  }
  // 3. LOGIC Ở TRẠNG THÁI CHỜ MÊ CUNG
  else if (currentState == STATE_WAIT_MAZE) {
    if (btnCalib == LOW && millis() - lastBtnTime > 250) {
      calibrateMazeSensors();
      lastBtnTime = millis();
    } else if (btnAction == LOW && millis() - lastBtnTime > 250) {
      currentState = STATE_RUN_MAZE;
      beep(1);
      lastBtnTime = millis();
    }
  }

  // --- MÁY TRẠNG THÁI ---
  switch (currentState) {
    case STATE_WAIT_LINE:
      setMotorSpeed(0, 0);
      digitalWrite(STATUS_LED, (millis() / 500) % 2);
      break;
    case STATE_WAIT_MAZE:
      setMotorSpeed(0, 0);
      digitalWrite(STATUS_LED, (millis() / 200) % 2);
      break;

    case STATE_RUN_LINE:
      runLineFollowerPID();
      if (isCrossroadDetected) currentState = STATE_TRANSITION;
      break;

    case STATE_RUN_MAZE:
      // THAY ĐỔI: Gọi hàm giải mê cung tổng hợp thay vì chỉ gọi bám tường
      // solveMazeLogic(100);
      // testMaze();
      if (isDebug) {
        // debugRawIR();
        testMaze();
      } else {
        solveMazeLogic(150);
        // runWallFollower(160);
        // testAlignContinuous();
        // testTurns();
      }
      break;

    case STATE_TRANSITION:
      setMotorSpeed(0, 0);
      beep(2);
      currentState = STATE_RUN_MAZE;
      break;
  }
}


// KHỐI 5: CÁC HÀM XỬ LÝ CON ===============================================================================
void debugRawIR() {
  // readAndProcessMazeSensors();
  // --- NHỊP 1: CHỈ QUÉT BÊN HÔNG ---
  digitalWrite(TX_FRONT, LOW);      // Đảm bảo mắt trước tắt hoàn toàn
  digitalWrite(TX_DIAGONAL, HIGH);  // Bật mắt hông
  delayMicroseconds(500);           // Đợi ánh sáng phản xạ

  int rawL = analogRead(MAZE_RX_PINS[0]);
  int rawR = analogRead(MAZE_RX_PINS[3]);

  digitalWrite(TX_DIAGONAL, LOW);  // Tắt mắt hông ngay
  delayMicroseconds(500);          // Chờ cảm biến nguội lại, triệt tiêu nhiễu

  // --- NHỊP 2: CHỈ QUÉT PHÍA TRƯỚC ---
  digitalWrite(TX_FRONT, HIGH);  // Bật mắt trước
  delayMicroseconds(500);

  int rawFL = analogRead(MAZE_RX_PINS[1]);
  int rawFR = analogRead(MAZE_RX_PINS[2]);

  digitalWrite(TX_FRONT, LOW);  // Tắt mắt trước

  // --- IN KẾT QUẢ ---
  Serial.print("TEST NHIP -> TRAI: ");
  Serial.print(rawL);
  Serial.print(" \t| TRUOC-TRAI: ");
  Serial.print(rawFL);
  Serial.print(" \t| TRUOC-PHAI: ");
  Serial.print(rawFR);
  Serial.print(" \t| PHAI: ");
  Serial.println(rawR);

  delay(100);
}
// ---------------------------------------------------------
// HÀM ÉP GÓC VUÔNG VỚI TƯỜNG TRƯỚC (SQUARING UP)
// ---------------------------------------------------------

void alignFrontWall() {
  unsigned long alignStart = millis();

  int targetFront = 100;  // Khoảng cách lý tưởng ép sát tường

  // --- HỆ SỐ PID CĂN TƯỜNG (Cần tinh chỉnh) ---
  float kp_align = 4.5;
  float kd_align = 8.0;
  float ki_align = 0.0;  // KHÂU I: Bù trừ lực ma sát nếu bánh xe bị yếu (Bắt đầu với 0)

  int lastErrFL = 0, lastErrFR = 0;
  long sumErrFL = 0, sumErrFR = 0;

  // THAY ĐỔI LỚN: Không thoát vòng lặp sớm!
  // Ép xe chạy thuật toán liên tục trong 350ms (Settling Time) để nó giằng co và khóa chặt vị trí.
  while (millis() - alignStart < 350) {
    updateDebugBeep();
    readAndProcessMazeSensors();

    // 1. Tính Khâu P (Sai số hiện tại)
    int errFL = targetFront - mazeValFL;
    int errFR = targetFront - mazeValFR;

    // 2. Tính Khâu I (Cộng dồn sai số) - Có giới hạn chống Windup
    sumErrFL += errFL;
    sumErrFR += errFR;
    sumErrFL = constrain(sumErrFL, -500, 500);
    sumErrFR = constrain(sumErrFR, -500, 500);

    // 3. Tính Khâu D (Vận tốc thay đổi của sai số)
    int dFL = errFL - lastErrFL;
    int dFR = errFR - lastErrFR;
    lastErrFL = errFL;
    lastErrFR = errFR;

    // 4. Lắp ghép phương trình PID cho từng bánh
    int speedL = (errFL * kp_align) + (sumErrFL * ki_align) + (dFL * kd_align);
    int speedR = (errFR * kp_align) + (sumErrFR * ki_align) + (dFR * kd_align);

    // Giới hạn PWM để động cơ không bị giật quá mạnh (Max 60 hoặc 70)
    speedL = constrain(speedL, -130, 130);
    speedR = constrain(speedR, -130, 130);

    setMotorSpeed(speedL, speedR);
  }

  // Khóa cứng bánh xe ngay sau khi hết thời gian ép góc
  setMotorSpeed(0, 0);
  delay(100);
}

// ---------------------------------------------------------
// HÀM TEST: ÉP GÓC VUÔNG LIÊN TỤC ĐỂ TUNE PID
// ---------------------------------------------------------
void testAlignContinuous() {
  readAndProcessMazeSensors();

  // Nếu không có tường trước mặt -> Đứng im an toàn
  if (!hasFrontWall) {
    setMotorSpeed(0, 0);
    return;
  }

  int targetFront = 80;

  // --- HỆ SỐ ĐỂ BẠN THAY ĐỔI VÀ TEST Ở ĐÂY ---
  float kp_align = 4.5;
  float kd_align = 8.0;
  float ki_align = 0.0;

  // Dùng biến static để lưu giá trị qua các vòng lặp
  static int lastErrFL = 0, lastErrFR = 0;
  static long sumErrFL = 0, sumErrFR = 0;

  int errFL = targetFront - mazeValFL;
  int errFR = targetFront - mazeValFR;

  sumErrFL += errFL;
  sumErrFR += errFR;
  sumErrFL = constrain(sumErrFL, -500, 500);
  sumErrFR = constrain(sumErrFR, -500, 500);

  int dFL = errFL - lastErrFL;
  int dFR = errFR - lastErrFR;
  lastErrFL = errFL;
  lastErrFR = errFR;

  int speedL = (errFL * kp_align) + (sumErrFL * ki_align) + (dFL * kd_align);
  int speedR = (errFR * kp_align) + (sumErrFR * ki_align) + (dFR * kd_align);

  speedL = constrain(speedL, -150, 150);
  speedR = constrain(speedR, -150, 150);

  setMotorSpeed(speedL, speedR);

  // Mở comment đoạn dưới đây nếu bạn muốn xem Log trên màn hình
  /*
  Serial.print("ERR FL: "); Serial.print(errFL);
  Serial.print(" \t| ERR FR: "); Serial.print(errFR);
  Serial.print(" \t|| SPD L: "); Serial.print(speedL);
  Serial.print(" \t| SPD R: "); Serial.println(speedR);
  delay(50); // Trễ một chút để dễ nhìn
  */
}
// ---------------------------------------------------------
// CÁC HÀM RẼ CHÍNH XÁC BẰNG MPU6050
// ---------------------------------------------------------
// =========================================================
// RẼ TRÁI 90 ĐỘ (VÒNG CUNG HOẶC TẠI CHỖ TÙY ĐỊA HÌNH)
// =========================================================
void turnLeft90() {
  int TURN_BASE_SPEED = 120;
  float kp_turn = 8.0;
  float kd_turn = 0.5;

  readAndProcessMazeSensors();

  if (hasFrontWallFar) {
    startDebugBeep(1);
    setMotorSpeed(100, 100);
    delay(100);
    alignFrontWall();


    // ==========================================
    // 1. CHỜ THĂNG BẰNG VÀ XẢ NHIỄU GYRO
    // ==========================================
    setMotorSpeed(0, 0);
    delay(100);  // Chờ triệt tiêu động năng rung lắc
    for (int i = 0; i < 5; i++) {
      updateYaw();
      delay(2);
    }
    currentYaw = 0;

    // ==========================================
    // 2. THÊM KHÂU I VÀO PID RẼ (VÀ DỜI TÂM XOAY)
    // ==========================================
    float error = targetAngleLeft - abs(currentYaw);
    float sumError = 0;
    float ki_turn = 0.05;

    // --- BIẾN TUNE ĐỂ XE KHÔNG BỊ LÙI KHI RẼ CHỮ L ---
    // innerRatio: Bánh bên rẽ (Trái). Để < 1.0 để lùi chậm lại, hoặc 0.0 để đứng im làm trụ.
    // outerRatio: Bánh còn lại (Phải).
    float innerRatio = 0.5;
    float outerRatio = 1.0;

    while (error > 2.0) {
      updateDebugBeep();
      updateYaw();
      error = targetAngleLeft - abs(currentYaw);

      sumError += error;
      sumError = constrain(sumError, -200, 200);

      float turnPID = (kp_turn * error) + (ki_turn * sumError) - (kd_turn * abs(gyroRateZ));

      int MIN_PWM = 65;
      if (turnPID < MIN_PWM) turnPID = MIN_PWM;

      turnPID = constrain(turnPID, -120, 120);

      // Áp dụng tỉ lệ để dời tâm xoay lên trước
      int leftMotor = -turnPID * innerRatio;
      int rightMotor = turnPID * outerRatio;

      setMotorSpeed(leftMotor, rightMotor);
      delay(1);
    }
    readAndProcessMazeSensors();
    // if (isAutoLeft ? !hasLeftWall : !hasRightWall) {
    //   currentTurnDelay = STOP_TURN_DELAY;
    // }
    // else
    //   currentTurnDelay = NORMAL_TURN_DELAY;
    bool isFollowingWall = isAutoLeft ? hasLeftWall : hasRightWall;

    if (isFollowingWall) {
      // Có tường -> Đi thẳng bám tường -> Lần rẽ sau là ngã tư bình thường
      currentTurnDelay = NORMAL_TURN_DELAY;
    } else {
      // Trống tường -> Phải rẽ tiếp! Nhưng vì đang đứng yên nên cần thời gian bò dài hơn
      currentTurnDelay = STOP_TURN_DELAY;
    }



  } else {
    targetAngleLeft -= angleOffsetLeft;
    // targetAngleLeft = angleOffsetLeft;
    startDebugBeep(2);
    // ==========================================
    // NHÁNH 2: NGÃ TƯ MỞ (CUA VÒNG CUNG - ARC TURN)
    // ==========================================
    setMotorSpeed(100, 100);
    // delay(currentTurnDelay);
    delayWithDebugBeep(currentTurnDelay);

    readAndProcessMazeSensors();
    if (!hasLeftWall && !hasRightWall && !hasFrontWallFar) {
      setMotorSpeed(100, 100);
      delay(250);
      setMotorSpeed(0, 0);
      currentState = STATE_WAIT_MAZE;
      beep(4);
      targetAngleLeft += angleOffsetLeft;  // Reset góc mục tiêu trước khi return
      return;
    }

    for (int i = 0; i < 8; i++) {
      updateYaw();
      delay(1);
    }
    currentYaw = 0;
    lastTimeMPU = millis();

    float error = targetAngleLeft - abs(currentYaw);
    float sumErrorArc = 0;
    float ki_arc = 0.08;

    while (error > 2.0) {
      updateDebugBeep();
      updateYaw();
      error = targetAngleLeft - abs(currentYaw);

      sumErrorArc += error;
      sumErrorArc = constrain(sumErrorArc, -150, 150);

      float turnPID = (kp_turn * error) + (ki_arc * sumErrorArc) - (kd_turn * abs(gyroRateZ));

      if (turnPID < 35) turnPID = 35;
      turnPID = constrain(turnPID, -120, 120);

      int leftMotor = TURN_BASE_SPEED - turnPID;
      int rightMotor = TURN_BASE_SPEED + turnPID;

      setMotorSpeed(leftMotor, rightMotor);
      delay(1);
    }

    // --- KIỂM TRA CẢM BIẾN SAU KHI QUAY XONG ---
    setMotorSpeed(0, 0);
    delay(50);
    readAndProcessMazeSensors();

    bool isFollowingWall = isAutoLeft ? hasLeftWall : hasRightWall;

    if (isFollowingWall) {
      currentTurnDelay = NORMAL_TURN_DELAY;
    } else {
      currentTurnDelay = CHAIN_TURN_DELAY;
    }
    targetAngleLeft += angleOffsetLeft;  // Reset góc mục tiêu sau khi xong rẽ
  }

  setMotorSpeed(100, -100);
  delay(40);
  setMotorSpeed(0, 0);
  delay(50);
  last_mazeError = 0;
}

// =========================================================
// RẼ PHẢI 90 ĐỘ
// =========================================================
void turnRight90() {
  int TURN_BASE_SPEED = 120;
  float kp_turn = 8.0;
  float kd_turn = 0.5;

  readAndProcessMazeSensors();

  if (hasFrontWallFar) {
    startDebugBeep(1);

    setMotorSpeed(100, 100);
    delay(100);

    alignFrontWall();

    // ==========================================
    // 1. CHỜ THĂNG BẰNG VÀ XẢ NHIỄU GYRO
    // ==========================================
    setMotorSpeed(0, 0);
    delay(100);
    for (int i = 0; i < 5; i++) {
      updateYaw();
      delay(2);
    }
    currentYaw = 0;

    // ==========================================
    // 2. THÊM KHÂU I VÀO PID RẼ (VÀ DỜI TÂM XOAY)
    // ==========================================
    float error = targetAngleRight - abs(currentYaw);
    float sumError = 0;
    float ki_turn = 0.05;

    // --- BIẾN TUNE ĐỂ XE KHÔNG BỊ LÙI KHI RẼ CHỮ L ---
    // innerRatio: Bánh bên rẽ (Phải).
    // outerRatio: Bánh còn lại (Trái).
    float innerRatio = 0.5;
    float outerRatio = 1.0;

    while (error > 2.0) {
      updateDebugBeep();
      updateYaw();
      error = targetAngleRight - abs(currentYaw);

      sumError += error;
      sumError = constrain(sumError, -200, 200);

      float turnPID = (kp_turn * error) + (ki_turn * sumError) - (kd_turn * abs(gyroRateZ));

      int MIN_PWM = 65;
      if (turnPID < MIN_PWM) turnPID = MIN_PWM;

      turnPID = constrain(turnPID, -120, 120);

      // RẼ PHẢI: Trái là bánh ngoài (+), Phải là bánh trong (-)
      int leftMotor = turnPID * outerRatio;
      int rightMotor = -turnPID * innerRatio;

      setMotorSpeed(leftMotor, rightMotor);
      delay(1);
    }

    readAndProcessMazeSensors();
    // if (isAutoLeft ? !hasLeftWall : !hasRightWall) {
    //   currentTurnDelay = STOP_TURN_DELAY;
    // } else
    //   currentTurnDelay = NORMAL_TURN_DELAY;

    bool isFollowingWall = isAutoLeft ? hasLeftWall : hasRightWall;

    if (isFollowingWall) {
      // Có tường -> Đi thẳng bám tường -> Lần rẽ sau là ngã tư bình thường
      currentTurnDelay = NORMAL_TURN_DELAY;
    } else {
      // Trống tường -> Phải rẽ tiếp! Nhưng vì đang đứng yên nên cần thời gian bò dài hơn
      currentTurnDelay = STOP_TURN_DELAY;
    }



  } else {
    targetAngleRight -= angleOffsetRight;
    // targetAngleRight = angleOffsetRight;
    startDebugBeep(2);
    // ==========================================
    // NHÁNH 2: NGÃ TƯ MỞ (CUA VÒNG CUNG - ARC TURN)
    // ==========================================
    setMotorSpeed(100, 100);
    // delay(currentTurnDelay);
    delayWithDebugBeep(currentTurnDelay);
    readAndProcessMazeSensors();
    if (!hasLeftWall && !hasRightWall && !hasFrontWallFar) {
      setMotorSpeed(100, 100);
      delay(250);
      setMotorSpeed(0, 0);
      currentState = STATE_WAIT_MAZE;
      beep(4);
      targetAngleRight += angleOffsetRight;  // Reset góc mục tiêu trước khi return
      return;
    }

    for (int i = 0; i < 8; i++) {
      updateYaw();
      delay(1);
    }

    currentYaw = 0;
    lastTimeMPU = millis();

    float error = targetAngleRight - abs(currentYaw);
    float sumErrorArc = 0;
    float ki_arc = 0.08;

    while (error > 2.0) {
      updateDebugBeep();
      updateYaw();
      error = targetAngleRight - abs(currentYaw);

      sumErrorArc += error;
      sumErrorArc = constrain(sumErrorArc, -150, 150);

      float turnPID = (kp_turn * error) + (ki_arc * sumErrorArc) - (kd_turn * abs(gyroRateZ));

      if (turnPID < 35) turnPID = 35;
      turnPID = constrain(turnPID, -120, 120);

      // RẼ PHẢI VÒNG CUNG: Trái nhanh (+), Phải chậm (-)
      int leftMotor = TURN_BASE_SPEED + turnPID;
      int rightMotor = TURN_BASE_SPEED - turnPID;

      setMotorSpeed(leftMotor, rightMotor);
      delay(1);
    }

    // --- KIỂM TRA CẢM BIẾN SAU KHI QUAY XONG ---
    setMotorSpeed(0, 0);
    delay(50);
    readAndProcessMazeSensors();

    bool isFollowingWall = isAutoLeft ? hasLeftWall : hasRightWall;

    if (isFollowingWall) {
      currentTurnDelay = NORMAL_TURN_DELAY;
    } else {
      currentTurnDelay = CHAIN_TURN_DELAY;
    }
    targetAngleRight += angleOffsetRight;  // Reset góc mục tiêu sau khi xong rẽ
  }

  setMotorSpeed(-100, 100);  // Phanh hãm của rẽ phải
  delay(40);
  setMotorSpeed(0, 0);
  delay(50);
  last_mazeError = 0;
}
// ---------------------------------------------------------
// HÀM QUAY ĐẦU CHỐNG KẸT GÓC (TEARDROP U-TURN)
// ---------------------------------------------------------
void turnAround180() {
  // 1. Phanh triệt tiêu quán tính tiến
  // setMotorSpeed(-100, -100); delay(40);
  setMotorSpeed(0, 0);
  delay(100);

  // 2. Ép góc vuông với vách trước (Rất quan trọng để lấy tư thế chuẩn)
  if (hasFrontWall) {
    alignFrontWall();
  }

  // 3. Đọc cảm biến để tìm xem bên nào rộng hơn
  readAndProcessMazeSensors();

  // --- CÁC THÔNG SỐ TUNE CHO U-TURN ---
  float targetYawLeft = 125.0;   // Góc cần xoay khi quay trái (Do bạn đo đạc)
  float targetYawRight = 125.0;  // Góc cần xoay khi quay phải (Cần tune lại)

  int fastSpd = 180;  // Tốc độ bánh quay nhanh
  int slowSpd = 0;    // Tốc độ bánh quay chậm (Khoảng 30-50 là tối ưu)

  // 4. BẮT ĐẦU THỰC THI XOAY 2 PHA
  currentYaw = 0;
  lastTimeMPU = millis();

  // So sánh giá trị Analog: Giá trị nhỏ hơn nghĩa là khoảng cách xa hơn (Rộng hơn)
  if (mazeValL < mazeValR) {
    // ==========================================
    // KHÔNG GIAN BÊN TRÁI RỘNG HƠN -> QUAY TRÁI
    // ==========================================

    // PHA 1: Trái (Nhanh), Phải (Chậm) -> Đuôi xe văng mạnh sang Trái
    setMotorSpeed(-fastSpd, slowSpd);
    while (abs(currentYaw) < (targetYawLeft / 2.0)) {
      updateYaw();
    }

    // PHA 2: Trái (Chậm), Phải (Nhanh) -> Mũi xe quặp nhanh vào trong
    setMotorSpeed(-slowSpd, fastSpd);
    while (abs(currentYaw) < targetYawLeft) {
      updateYaw();
    }

    // Phanh chống trôi (Đánh ngược lực)
    setMotorSpeed(100, -100);
    delay(40);
  } else {
    // ==========================================
    // KHÔNG GIAN BÊN PHẢI RỘNG HƠN -> QUAY PHẢI
    // ==========================================

    // PHA 1: Phải (Nhanh), Trái (Chậm) -> Đuôi xe văng mạnh sang Phải
    setMotorSpeed(slowSpd, -fastSpd);
    while (abs(currentYaw) < (targetYawRight / 2.0)) {
      updateYaw();
    }

    // PHA 2: Phải (Chậm), Trái (Nhanh) -> Mũi xe quặp nhanh vào trong
    setMotorSpeed(fastSpd, -slowSpd);
    while (abs(currentYaw) < targetYawRight) {
      updateYaw();
    }

    // Phanh chống trôi
    setMotorSpeed(-100, 100);
    delay(40);
  }

  // 5. Kết thúc, trả lại thăng bằng
  setMotorSpeed(0, 0);
  delay(100);
  // last_mazeError = 0;

  // --- LOGIC CẬP NHẬT DELAY (TURN CHAINING) ---
  readAndProcessMazeSensors();

  setMotorSpeed(-130, -130);
  delay(200);

  bool isFollowingWall = isAutoLeft ? hasLeftWall : hasRightWall;

  if (isFollowingWall) {
    currentTurnDelay = CHAIN_TURN_DELAY;
  } else {
    currentTurnDelay = NORMAL_TURN_DELAY;
  }

  last_mazeError = 0;
}
// ---------------------------------------------------------
// HÀM TEST: TƯƠNG TÁC RẼ BẰNG TAY (DÙNG MPU6050)
// ---------------------------------------------------------
void testTurns() {
  // 1. Đọc cảm biến liên tục
  readAndProcessMazeSensors();

  // 2. LOGIC KÍCH HOẠT (Có tường đâu rẽ đó)
  if (!hasFrontWall) {
    // Không có tường trước -> Đi thẳng tìm tường
    // runWallFollower(160);
  } else if (hasFrontWall) {
    // Có tường trước -> Dừng xe rồi quay 180
    setMotorSpeed(0, 0);
    beep(1);
    turnAround180();
    delay(100);
  } else if (hasLeftWall) {
    // Serial.println("=> KICH HOAT: CO TUONG TRAI -> RE TRAI 90 DO");
    beep(1);
    turnLeft90();
    delay(1000);
  } else if (hasRightWall) {
    // Serial.println("=> KICH HOAT: CO TUONG PHAI -> RE PHAI 90 DO");
    beep(1);
    turnRight90();
    delay(1000);
  }
}

void calibrateMazeSensors() {
  setMotorSpeed(0, 0);
  beep(1);
  digitalWrite(STATUS_LED, LOW);  // Bật LED báo hiệu đang học

  // Chờ 1 giây để người dùng buông tay sau khi bấm nút
  delay(1000);

  // 1. Đọc giá trị tối (Dark)
  int dL = analogRead(MAZE_RX_PINS[0]);
  int dFL = analogRead(MAZE_RX_PINS[1]);
  int dFR = analogRead(MAZE_RX_PINS[2]);
  int dR = analogRead(MAZE_RX_PINS[3]);

  // 2. Bật LED và đọc giá trị sáng (Lit)
  digitalWrite(TX_DIAGONAL, HIGH);
  digitalWrite(TX_FRONT, HIGH);
  delayMicroseconds(500);

  int lL = analogRead(MAZE_RX_PINS[0]);
  int lFL = analogRead(MAZE_RX_PINS[1]);
  int lFR = analogRead(MAZE_RX_PINS[2]);
  int lR = analogRead(MAZE_RX_PINS[3]);

  digitalWrite(TX_DIAGONAL, LOW);
  digitalWrite(TX_FRONT, LOW);

  // 3. Tính toán giá trị Raw thực tế tại tâm
  rawL_Center = max(1, lL - dL);
  rawFL_Center = max(1, lFL - dFL);
  rawFR_Center = max(1, lFR - dFR);
  rawR_Center = max(1, lR - dR);

  // 4. Cập nhật hệ số Scale (Ép về chuẩn 100)
  LEFT_SCALE = 100.0 / (float)rawL_Center;
  RIGHT_SCALE = 100.0 / (float)rawR_Center;
  FRONT_LEFT_SCALE = 100.0 / (float)rawFL_Center;
  FRONT_RIGHT_SCALE = 100.0 / (float)rawFR_Center;

  digitalWrite(STATUS_LED, HIGH);  // Tắt LED báo hiệu xong
  beep(2);
}

void readAndProcessMazeSensors() {
  // =========================================================
  // 1. CHU KỲ ĐỌC CỤM TRƯỚC (FRONT SENSORS)
  // =========================================================
  // Đọc mức sáng môi trường (Dark) của cụm trước
  int darkFL = analogRead(MAZE_RX_PINS[1]);
  int darkFR = analogRead(MAZE_RX_PINS[2]);

  // Bật LED phát chùm tia phía trước
  digitalWrite(TX_FRONT, HIGH);

  // Chờ phototransistor phản ứng (200-300us thường là điểm ngọt)
  delayMicroseconds(250);

  // Đọc mức sáng dội về (Lit)
  int litFL = analogRead(MAZE_RX_PINS[1]);
  int litFR = analogRead(MAZE_RX_PINS[2]);

  // Tắt ngay LED trước để tránh nhiễu chéo sang cụm hông
  digitalWrite(TX_FRONT, LOW);


  // =========================================================
  // 2. CHU KỲ ĐỌC CỤM HÔNG (DIAGONAL / SIDE SENSORS)
  // =========================================================
  // Đọc mức sáng môi trường (Dark) của cụm hông
  int darkL = analogRead(MAZE_RX_PINS[0]);
  int darkR = analogRead(MAZE_RX_PINS[3]);

  // Bật LED phát chùm tia hai bên hông
  digitalWrite(TX_DIAGONAL, HIGH);

  // Chờ dội sáng
  delayMicroseconds(250);

  // Đọc mức sáng dội về (Lit)
  int litL = analogRead(MAZE_RX_PINS[0]);
  int litR = analogRead(MAZE_RX_PINS[3]);

  // Tắt LED hông
  digitalWrite(TX_DIAGONAL, LOW);


  // =========================================================
  // 3. KHỬ NHIỄU QUANG & CHUẨN HÓA THEO HỆ SỐ TỈ LỆ
  // =========================================================
  // max(1, ...) để tránh số âm nếu nhiễu môi trường đột ngột tăng
  mazeValL = max(1, litL - darkL) * LEFT_SCALE;
  mazeValR = max(1, litR - darkR) * RIGHT_SCALE;
  mazeValFL = max(1, litFL - darkFL) * FRONT_LEFT_SCALE;
  mazeValFR = max(1, litFR - darkFR) * FRONT_RIGHT_SCALE;


  // =========================================================
  // 4. CẬP NHẬT TRẠNG THÁI TƯỜNG (FLAGS)
  // =========================================================
  hasLeftWall = (mazeValL > 30);
  hasRightWall = (mazeValR > 30);
  hasFrontWall = (mazeValFL > 30) && (mazeValFR > 30);

  hasLeftWallFar = (mazeValL > MAZE_FAR_DIA_THRESHOLD);
  hasRightWallFar = (mazeValR > MAZE_FAR_DIA_THRESHOLD);
  // Góc trước dùng HOẶC (||) để bắt ngã rẽ hoặc vật cản chéo sớm
  hasFrontWallFar = (mazeValFL > MAZE_FAR_FRONT_THRESHOLD) || (mazeValFR > MAZE_FAR_FRONT_THRESHOLD);


  // =========================================================
  // 5. TÍNH CROSS TRACK ERROR (Sai số bám đường)
  // =========================================================
  if (hasLeftWall && hasRightWall) {
    mazeError = mazeValL - mazeValR;
  } else if (hasLeftWall && !hasRightWall) {
    // 100 ở đây là giá trị mục tiêu khi chỉ có một tường
    mazeError = (mazeValL - 100) * 2;
  } else if (!hasLeftWall && hasRightWall) {
    mazeError = (100 - mazeValR) * 2;
  } else {
    mazeError = 0;
  }
}

// ---------------------------------------------------------
// HÀM PID ĐI THẲNG (Đã dọn dẹp tối ưu)
// ---------------------------------------------------------
void runWallFollower(int baseSpeed) {
  readAndProcessMazeSensors();  // ← THÊM: Đọc và cập nhật cảm biến

  int p = mazeError;
  int d = mazeError - last_mazeError;
  int pidValue = (kp_maze * p) + (kd_maze * d);
  last_mazeError = mazeError;

  if (pidValue > baseSpeed) pidValue = baseSpeed;
  if (pidValue < -baseSpeed) pidValue = -baseSpeed;

  setMotorSpeed(baseSpeed + pidValue, baseSpeed - pidValue);
}
// void runWallFollower(int baseSpeed) {
//   readAndProcessMazeSensors();  // Hàm này giữ nguyên cấu trúc Khử nhiễu

//   // 1. TÍNH TOÁN SAI SỐ PID (Cross Track Error)
//   int p = mazeError;
//   int d = mazeError - last_mazeError;
//   int pidValue = (kp_maze * p) + (kd_maze * d);
//   last_mazeError = mazeError;

//   // 2. LOGIC "BẢN NĂNG SINH TỒN" MỚI: PHANH TỶ LỆ (Proportional Slowing)
//   int currentF = max(mazeValFL, mazeValFR);  // Lấy giá trị mắt trước cao nhất
//   int targetSpeed = baseSpeed;               // Tốc độ nền mong muốn

//   // Chặn 1: Đụng ngưỡng phanh cứng (gần lắm rồi)
//   if (currentF >= MAZE_STOP_THRESHOLD) {
//     setMotorSpeed(-170, -170);
//     delay(100);
//     setMotorSpeed(0, 0);
//     currentState = STATE_WAIT_MAZE;  // Trả về trạng thái chờ
//     beep(2);
//     return;  // Thoát ngay, không chạy PID
//   }
//   // Chặn 2: Đụng ngưỡng bắt đầu thấy tường ở xa (MỚI)
//   else if (currentF > MAZE_SLOW_THRESHOLD) {
//     // Chúng ta sẽ giảm tốc độ nền `targetSpeed` tỷ lệ thuận với khoảng cách gần tường
//     // Công thức: Khi F càng tiến về MAZE_STOP_THRESHOLD, targetSpeed càng tiến về 10
//     targetSpeed = map(currentF, MAZE_SLOW_THRESHOLD, MAZE_STOP_THRESHOLD, baseSpeed, 10);
//   }

//   // 3. TÍNH TỐC ĐỘ 2 BÁNH DỰA TRÊN TỐC ĐỘ NỀN MỚI
//   // Giới hạn PID để xe không bẻ lái quá gắt dựa trên tốc độ hiện tại
//   if (pidValue > targetSpeed) pidValue = targetSpeed;
//   if (pidValue < -targetSpeed) pidValue = -targetSpeed;

//   int speedLeft = targetSpeed + pidValue;
//   int speedRight = targetSpeed - pidValue;

//   setMotorSpeed(speedLeft, speedRight);
// }

// ---------------------------------------------------------
// NÃO BỘ TỔNG CHỈ HUY MÊ CUNG
// ---------------------------------------------------------
void solveMazeLogic(int baseSpeed) {
  // 1. Cập nhật dữ liệu cảm biến mới nhất
  readAndProcessMazeSensors();

  // =========================================================
  // ĐIỀU KIỆN 1: THOÁT MÊ CUNG (Dùng Ngưỡng Nhìn Xa)
  // Chỉ khi cả 3 mặt đều trống rỗng hoang vu, không có tường ở xa
  // =========================================================
  if (!hasLeftWallFar && !hasRightWallFar && !hasFrontWallFar) {
    setMotorSpeed(baseSpeed, baseSpeed);
    // delay(400); // Lướt thêm một đoạn ngắn để xe lọt thỏm vào ô đích
    setMotorSpeed(0, 0);
    currentTurnDelay = NORMAL_TURN_DELAY;

    currentState = STATE_WAIT_MAZE;  // Khóa Motor, chuyển về trạng thái chờ
    beep(4);                         // Kêu 4 tiếng báo hiệu giải mã thành công!
    return;
  }

  // =========================================================
  // ĐIỀU KIỆN 2: LƯỢT CHẠY AUTO LEFT (Luật bám tay trái)
  // =========================================================
  if (isAutoLeft) {
    if (!hasLeftWall) {
      turnLeft90();  // Ưu tiên 1: Rẽ Trái (Hàm rẽ sẽ tự lo việc delay 0 hay 150)
    } else if (!hasFrontWall) {
      runWallFollower(baseSpeed);  // Ưu tiên 2: Đi thẳng (PID giữ lane)
    } else if (!hasRightWall) {
      turnRight90();  // Ưu tiên 3: Rẽ Phải
    } else {
      turnAround180();  // Ưu tiên 4: Ngõ cụt -> Quay đầu (Teardrop U-Turn)
    }
  }

  // =========================================================
  // ĐIỀU KIỆN 3: LƯỢT CHẠY AUTO RIGHT (Luật bám tay phải)
  // =========================================================
  else {
    if (!hasRightWall) {
      turnRight90();  // Ưu tiên 1: Rẽ Phải
    } else if (!hasFrontWall) {
      runWallFollower(baseSpeed);  // Ưu tiên 2: Đi thẳng
    } else if (!hasLeftWall) {
      turnLeft90();  // Ưu tiên 3: Rẽ Trái
    } else {
      turnAround180();  // Ưu tiên 4: Ngõ cụt -> Quay đầu
    }
  }
}
// void solveMazeLogic(int baseSpeed) {
//   readAndProcessMazeSensors();
//   int delayTimes = 1000;

//   // ĐIỀU KIỆN 1: THOÁT MÊ CUNG
//   // if (!hasLeftWall && !hasRightWall && !hasFrontWall) {
//   //   setMotorSpeed(0, 0);
//   //   currentState = STATE_WAIT_MAZE;
//   //   beep(4);
//   //   return;
//   // }

//   int p = 0;
//   int targetSpeed = baseSpeed;

//   // --- BIẾN TIMER ĐỂ TRÌ HOÃN BẺ LÁI ---
//   static unsigned long lostWallTime = 0;
//   static bool wasFollowingWall = true;

//   // ĐIỀU KIỆN 2: AUTO LEFT (Bám tay trái)
//   if (isAutoLeft) {
//     if (hasLeftWall) {
//       p = (mazeValL - 100) * 2;
//       wasFollowingWall = true;  // Đánh dấu là đang có tường
//     } else {
//       // XE VỪA BẮT ĐẦU MẤT TƯỜNG
//       if (wasFollowingWall == true) {
//         lostWallTime = millis();  // Bắt đầu bấm giờ
//         wasFollowingWall = false;
//       }

//       // THUẬT TOÁN TRÌ HOÃN:
//       if (millis() - lostWallTime < delayTimes) {
//         // Trong 200ms đầu tiên mất tường -> Ráng đi thẳng thêm tí nữa để lọt bánh
//         p = 0;
//       } else {
//         // Sau 200ms -> Bánh đã an toàn -> Đánh lái gắt để ôm cua
//         p = -150;
//       }
//     }

//     if (hasFrontWall) {
//       int maxFront = max(mazeValFL, mazeValFR);
//       p = p + (maxFront * 2);  // Bẻ lái PHẢI gắt để né
//       targetSpeed = map(maxFront, 40, 100, baseSpeed, 30);
//       wasFollowingWall = true;  // Bắt buộc reset cờ này
//     }
//   }

//   // ĐIỀU KIỆN 3: AUTO RIGHT (Bám tay phải)
//   else {
//     if (hasRightWall) {
//       p = (100 - mazeValR) * 2;
//       wasFollowingWall = true;
//     } else {
//       // XE VỪA BẮT ĐẦU MẤT TƯỜNG
//       if (wasFollowingWall == true) {
//         lostWallTime = millis();
//         wasFollowingWall = false;
//       }

//       // THUẬT TOÁN TRÌ HOÃN:
//       if (millis() - lostWallTime < delayTimes) {
//         p = 0;  // Đi thẳng thêm chút
//       } else {
//         p = 150;  // Đánh lái PHẢI gắt
//       }
//     }

//     if (hasFrontWall) {
//       int maxFront = max(mazeValFL, mazeValFR);
//       p = p - (maxFront * 2);  // Bẻ lái TRÁI gắt để né
//       targetSpeed = map(maxFront, 40, 100, baseSpeed, 30);
//       wasFollowingWall = true;
//     }
//   }

//   // --- TÍNH TOÁN PID LIÊN TỤC ---
//   mazeError = p;
//   int d = mazeError - last_mazeError;
//   int pidValue = (kp_maze * mazeError) + (kd_maze * d);
//   last_mazeError = mazeError;

//   if (pidValue > 255) pidValue = 255;
//   if (pidValue < -255) pidValue = -255;

//   int speedLeft = targetSpeed + pidValue;
//   int speedRight = targetSpeed - pidValue;

//   setMotorSpeed(speedLeft, speedRight);
// }


void testMaze() {
  // 1. Đọc và khử nhiễu cảm biến IR
  readAndProcessMazeSensors();

  // // 2. Khởi tạo tốc độ ban đầu
  // int leftSpeed = 0;
  // int rightSpeed = 0;

  // // 3. Logic: Phía trước trống -> cả 2 bánh quay chậm (Tốc độ nền)
  // if (!hasFrontWall) {
  //   leftSpeed += 70;
  //   rightSpeed += 70;
  // }

  // // 4. Logic: Trái trống -> bánh trái quay thêm (nhanh hơn)
  // if (!hasLeftWall) {
  //   leftSpeed += 50;
  // }

  // // 5. Logic: Phải trống -> bánh phải quay thêm (nhanh hơn)
  // if (!hasRightWall) {
  //   rightSpeed += 50;
  // }

  // // Xuất lệnh ra Motor
  // setMotorSpeed(leftSpeed, rightSpeed);

  // --- GỢI Ý DEBUG BẰNG THỊ GIÁC & THÍNH GIÁC ---
  // Sáng đèn STATUS_LED nếu xe thấy tường phía trước (Bị chặn)
  if (hasFrontWall) {
    digitalWrite(STATUS_LED, LOW);  // Mạch STM32 chân PC13 mức LOW là sáng
  } else {
    digitalWrite(STATUS_LED, HIGH);
  }

  // --- GỢI Ý DEBUG BẰNG SERIAL MONITOR ---
  // In ra trạng thái Tường (X là có tường) và Tốc độ Motor tương ứng
  Serial.print("WALL: [L:");
  Serial.print(hasLeftWall ? "X" : " ");
  Serial.print("] [F:");
  Serial.print(hasFrontWall ? "X" : " ");
  Serial.print("] [R:");
  Serial.println(hasRightWall ? "X" : " ");
  // Serial.print("]  ||  MOTOR -> L: "); Serial.print(leftSpeed);
  // Serial.print(" \tR: "); Serial.println(rightSpeed);

  delay(100);  // Trễ để Serial không bị trôi quá nhanh
}
// 1. Hàm khởi tạo và tự động Calib MPU6050
void setupMPU() {
  // 1. Khởi tạo SoftWire
  sw.setTxBuffer(txBuf, sizeof(txBuf));
  sw.setRxBuffer(rxBuf, sizeof(rxBuf));
  sw.setTimeout_ms(100);
  sw.begin();

  // 2. BƯỚC BẢO VỆ: KIỂM TRA SỰ SỐNG CỦA MPU6050
  sw.beginTransmission(MPU_ADDR);
  byte error = sw.endTransmission();

  if (error != 0) {
    // Báo động: Không tìm thấy MPU6050
    while (true) {
      digitalWrite(BUZZER, HIGH);
      delay(500);
      digitalWrite(BUZZER, LOW);
      delay(500);
      digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
    }
  }

  // 3. Đánh thức MPU6050
  sw.beginTransmission(MPU_ADDR);
  sw.write(0x6B);  // Thanh ghi Power Management
  sw.write(0x00);  // Ghi 0 để đánh thức
  sw.endTransmission(true);

  // 4. Calibrate Gyro Z (Tìm sai số khi xe đứng im)
  long totalZ = 0;
  for (int i = 0; i < 500; i++) {
    sw.beginTransmission(MPU_ADDR);
    sw.write(0x47);  // Thanh ghi dữ liệu Gyro Z (High Byte)
    sw.endTransmission(false);

    sw.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2);
    int16_t gz = sw.read() << 8 | sw.read();
    totalZ += gz;
    delay(2);
  }

  gyroZ_offset = (float)totalZ / 500.0;  // Lưu lại sai số
  lastTimeMPU = millis();

  beep(1);  // Kêu báo hiệu Setup MPU thành công!
}

// 2. Hàm đọc và cộng dồn góc xoay (Gọi liên tục trong Loop)
void updateYaw() {
  sw.beginTransmission(MPU_ADDR);
  sw.write(0x47);
  sw.endTransmission(false);

  sw.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2);
  int16_t gz = sw.read() << 8 | sw.read();

  unsigned long currentTime = millis();
  float dt = (currentTime - lastTimeMPU) / 1000.0;  // Đổi ra giây
  lastTimeMPU = currentTime;

  // Trừ đi sai số và chia cho 131.0
  gyroRateZ = (gz - gyroZ_offset) / 131.0;

  // Khử nhiễu rung
  if (abs(gyroRateZ) > 1.0) {
    currentYaw += (gyroRateZ * dt);
  }
}




//=================================================================================================



//LINE TRACKING FUNCTIONS
void calibrateLineSensors() {
  setMotorSpeed(0, 0);
  // Serial.println("Bat dau Calibrate... Hay quet cam bien qua line!");
  digitalWrite(STATUS_LED, LOW);  // Bat LED bao hieu (PC13 LOW la LED sang)
  beep(1);                        // Keu 1 tieng bao hieu bat dau

  unsigned long startTime = millis();
  while (millis() - startTime < 2000) {  //
    for (int i = 0; i < 5; i++) {
      int val = analogRead(LINE_PINS[i]);

      // Cap nhat gia tri lon nhat (Mau Den)
      if (val > sensorMax[i]) sensorMax[i] = val;
      // Cap nhat gia tri nho nhat (Mau Trang)
      if (val < sensorMin[i]) sensorMin[i] = val;
    }

    // Nhan nhay LED de bao hieu dang trong qua trinh hoc
    digitalWrite(STATUS_LED, (millis() / 100) % 2);
  }

  // Tinh toan nguong cho tung mat (Trung binh cong giua Min va Max)
  for (int i = 0; i < 5; i++) {
    sensorThreshold[i] = (sensorMax[i] + sensorMin[i]) / 2;
    // In ket qua ra Serial de kiem tra
    // Serial.print("Sensor "); Serial.print(i);
    // Serial.print(" - Min: "); Serial.print(sensorMin[i]);
    // Serial.print(" | Max: "); Serial.print(sensorMax[i]);
    // Serial.print(" | Threshold: "); Serial.println(sensorThreshold[i]);
  }

  digitalWrite(STATUS_LED, HIGH);  // Tat LED bao hieu xong
  beep(2);                         // Keu 2 tieng bao hieu xong
  // Serial.println("Calibrate Hoan tat!");
}

// Hàm quét 5 mắt cảm biến và tính toán vị trí vạch đen
int readLinePosition() {
  long weightedSum = 0;
  long sum = 0;
  bool onLine = false;
  int blackSensorCount = 0;
  static int lastPosition = 2000;

  for (int i = 0; i < 5; i++) {
    int val = analogRead(LINE_PINS[i]);
    // Giữ nguyên logic đảo lật mà chúng ta đã chốt (1000, 0)
    int normalizedVal = map(val, sensorMin[i], sensorMax[i], 1000, 0);
    normalizedVal = constrain(normalizedVal, 0, 1000);

    if (normalizedVal > 500) {
      onLine = true;
      blackSensorCount++;
      weightedSum += (long)normalizedVal * SENSOR_WEIGHTS[i];
      sum += normalizedVal;
    }
  }


  // BỘ LỌC CHỐNG NHIỄU: Phải thấy vạch đen LIÊN TỤC 25ms

  if (blackSensorCount >= 5) {
    if (crossroadStartTime == 0) {
      crossroadStartTime = millis();  // Bắt đầu bấm giờ
    }
    // Nếu giữ được trạng thái 5 mắt đen liên tục quá 25 mili-giây
    else if (millis() - crossroadStartTime >= 5) {
      isCrossroadDetected = true;
    }
  } else {
    // Chỉ cần xẹt qua rồi mất (cua rộng văng đuôi) -> Reset ngay bộ đếm!
    crossroadStartTime = 0;
    isCrossroadDetected = false;
  }

  if (!onLine) {
    if (lastPosition < 2000) return 0;
    else return 4000;
  }

  lastPosition = weightedSum / sum;
  return lastPosition;
}
void runLineFollowerPID() {
  int position = readLinePosition();

  // Thoát ngay lập tức nếu thấy ngã 3, không xuất lệnh tiến nữa
  if (isCrossroadDetected) {
    return;
  }

  int error = 2000 - position;
  P = error;
  I = I + error;
  D = error - previousError;

  int pidValue = (Kp * P) + (Ki * I) + (Kd * D);
  pidValue = constrain(pidValue, -200, 200);

  previousError = error;

  int leftSpeed = BASE_SPEED + pidValue;   // Cũ là -
  int rightSpeed = BASE_SPEED - pidValue;  // Cũ là +

  setMotorSpeed(leftSpeed, rightSpeed);
}
// Hàm điều khiển cả 2 động cơ cùng lúc
void setMotorSpeed(int leftSpeed, int rightSpeed) {
  // Ràng buộc tốc độ không vượt quá giới hạn phần cứng (-255 đến 255)
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // ĐIỀU KHIỂN BÁNH TRÁI
  if (leftSpeed > 0) {  // Chạy tới
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else if (leftSpeed < 0) {  // Chạy lùi
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else {  // Phanh gấp (Brake)
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);
  }
  analogWrite(PWMA, abs(leftSpeed));  // abs() lấy trị tuyệt đối vì băm xung PWM không nhận số âm

  // ĐIỀU KHIỂN BÁNH PHẢI
  if (rightSpeed > 0) {  // Chạy tới
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else if (rightSpeed < 0) {  // Chạy lùi
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  } else {  // Phanh gấp (Brake)
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
  }
  analogWrite(PWMB, abs(rightSpeed));
}


void beep(int times) {
  for (int i = 0; i < times; i++) {
    digitalWrite(BUZZER, HIGH);
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
    digitalWrite(BUZZER, LOW);
    digitalWrite(LED_BUILTIN, LOW);
    delay(100);
  }
}
