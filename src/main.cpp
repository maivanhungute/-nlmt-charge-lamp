#include <Arduino.h>
#include "calibrate_adc.h"
#include <esp_task_wdt.h>

// Đặt = 1 để in log Serial khi thử nghiệm; đặt = 0 khi lắp chạy thật 24/7
// (tránh Serial bị chặn khi không cắm máy tính, làm chậm vòng loop).
#define DEBUG_LOG 0
#if DEBUG_LOG
  #define LOG_PRINTLN(s) Serial.println(s)
  #define LOG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define LOG_PRINTLN(s) ((void)0)
  #define LOG_PRINTF(...) ((void)0)
#endif

// Tự khởi động lại định kỳ để dọn mọi trạng thái tích lũy khi chạy rất lâu:
// - Mức mềm: sau 3 ngày, chỉ reset khi đang ở trạng thái an toàn (chờ nắng, không sạc, đèn tắt)
// - Mức cứng: sau 14 ngày, reset bất kể trạng thái (millis() tràn ở ~49,7 ngày nên phải nhỏ hơn)
const unsigned long RESTART_SOFT_MS = 3UL * 24UL * 3600UL * 1000UL;
const unsigned long RESTART_HARD_MS = 14UL * 24UL * 3600UL * 1000UL;

// Watchdog: nếu loop() không chạy quá thời gian này thì ESP tự khởi động lại
#define WDT_TIMEOUT_S 8

// Đặt = 1 để chạy chế độ đo chuẩn hóa (ADC + đọc xung Gate đèn);
// Đặt = 0 để chạy chương trình chính thức (Sạc NLMT + Điều khiển đèn).
#define CALIBRATE_MODE 0

// Đặt = 1 để THỬ SẠC trên bàn (chỉ có tác dụng khi CALIBRATE_MODE = 0): đóng Relay, giữ PWM sạc
// ở từng nấc cố định (mỗi nấc 10s) rồi in ra Serial để bạn đo dòng ở mỗi nấc. Không chạy logic sạc/đèn.
// NHỚ đặt lại = 0 khi chạy thật.
#define CHARGE_TEST_MODE 0

// --- CẤU HÌNH CHÂN (Kiểm tra và chỉnh lại theo sơ đồ mạch thực tế của bạn) ---
const int PIN_ADC      = 0; // Chân ADC đọc cầu phân áp tấm pin (GPIO0 - GPIO4 trên ESP32-C3)
const int PIN_RELAY    = 4; // Chân kích Transistor NPN -> đóng/ngắt Relay (tránh GPIO2, GPIO8, GPIO9)
const int PIN_PWM      = 5; // Chân kích tầng đệm NPN/N-MOSFET -> MOSFET kênh P sạc: mức CAO = mở sạc
const int PIN_LAMP_IN  = 6; // Chân đọc tín hiệu Gate cũ từ bo đèn NLMT
const int PIN_LAMP_OUT = 7; // Chân xuất tín hiệu PWM đã xử lý ra Gate MOSFET đèn
const int PIN_STATUS_LED = 10;        // Chân LED báo mức sạc
const bool LED_ACTIVE_HIGH = true;    // true: chân mức cao thì LED sáng; false: mức thấp thì sáng

// --- CẤU HÌNH CẦU PHÂN ÁP ---
// R1 (nối + tấm pin -> chân ADC) và R2 (nối chân ADC -> GND, đã hạ giá trị), kèm tụ 100nF song song R2
// Hệ số lấy theo số đo thực tế: DIVIDER_RATIO = V_VOM_tấm_pin / (ADC_mV / 1000)
// Đo lần 1: tấm pin 21.74V ứng ADC 1975 mV -> 21.74 / 1.975 = 11.008
// Đo lần 2 (vùng làm việc): VOM 16.84V, code hiện 16.72V -> 11.008 x 16.84 / 16.72 = 11.087
const float DIVIDER_RATIO = 11.087;

// --- NGƯỠNG ĐIỆN ÁP TẤM PIN (Volt) ---
const float V_START_CHARGE   = 18.0; // Áp mở Relay (hệ cũ đã đầy/ngắt)
const float V_TARGET_HIGH    = 16.4; // Từ mức này trở lên: dư nắng -> tăng dần PWM sạc
const float V_TARGET_LOW     = 15.7; // Dưới mức này: bắt đầu quá tải -> giảm PWM sạc (vùng giữ: 15.7 - 16.4V)
const float V_EMERGENCY_ZERO = 14.4; // Tụt sâu -> cắt tạm PWM sạc về 0 ngay (chưa ngắt Relay)
const float V_CUTOFF_RELAY   = 14.0; // PWM sạc đã = 0 mà vẫn dưới 14V -> hệ cũ đang sạc -> ngắt Relay
// --- TỐC ĐỘ ĐIỀU TIẾT PWM SẠC (chỉnh ở đây để sạc êm hơn / nhanh hơn) ---
const float V_SOFT_LOW = 15.1;                     // Áp trong khoảng [V_SOFT_LOW, V_TARGET_LOW): sụt nhẹ -> giảm chậm
const int   PWM_STEP_DOWN_SLOW = 1;                // Mỗi 30ms giảm khi sụt nhẹ (15.1V - 15.7V)
const int   PWM_STEP_DOWN_FAST = 3;                // Mỗi 30ms giảm khi sụt sâu (14.4V - 15.1V)

// Tăng PWM theo độ dư áp so với V_TARGET_HIGH: dư ít tăng chậm, dư nhiều tăng nhanh
const int   PWM_STEP_UP = 1;                       // Mỗi lần tăng PWM
const unsigned long RAMP_INTERVAL_SLOW_MS   = 1000; // Dư < 0.5V: tăng 1 đơn vị mỗi 1000ms
const unsigned long RAMP_INTERVAL_MEDIUM_MS = 500;  // Dư 0.5V - 1.0V: mỗi 500ms
const unsigned long RAMP_INTERVAL_FAST_MS   = 250;  // Dư >= 1.0V: mỗi 250ms
const float V_RAMP_MEDIUM_OVER = 0.5;              // Độ dư áp bắt đầu tăng mức vừa
const float V_RAMP_FAST_OVER   = 1.0;              // Độ dư áp bắt đầu tăng mức nhanh
const float V_MAX_VALID      = 28.0; // Đọc ADC vượt mức này là bất thường (lỗi đo) -> về trạng thái an toàn

// --- BẢNG ÁNH XẠ ĐỘ SÁNG ĐÈN (sai số +-5, sẽ cập nhật theo số thực tế bạn đo được) ---
struct LampMapEntry {
  int inTarget;  // Giá trị đọc được từ bo đèn (0..255)
  int outPwm;    // Giá trị bạn muốn ESP32 xuất ra MOSFET đèn (0..255)
};

const LampMapEntry LAMP_MAP[] = {
  // inTarget = giá trị đo thực tế 5 nấc của bo zin; outPwm = mức ESP xuất ra (các nấc cách đều ~53)
  { 254, 225 }, // Nấc 1
  { 203, 170 }, // Nấc 2
  { 152, 117 }, // Nấc 3
  { 102, 63  }, // Nấc 4
  { 51,  10  }, // Nấc 5
  { 0,   0   }  // Tắt đèn
};
const int LAMP_MAP_COUNT = sizeof(LAMP_MAP) / sizeof(LAMP_MAP[0]);
const int LAMP_TOLERANCE = 5;   // Sai số cho phép (+-5)
const int INSTANT_DROP_MIN = 45; // Phải tụt tức thì >= 45 đơn vị mới coi là bấm remote giảm sáng (remote tụt ~51/nấc)

// --- TRẠNG THÁI HỆ THỐNG SẠC ---
enum State {
  WAIT_PANEL,     // Chờ tấm pin >= 18V ổn định
  BUCK_STABILIZE, // Đóng Relay chờ mạch Buck ổn định 10s
  CHARGING,       // Đang sạc & tự động điều tiết PWM theo nắng
  COOLDOWN        // Nghỉ bảo vệ Relay sau khi ngắt
};

State currentState = WAIT_PANEL;
int pwmValue = 0;

unsigned long stateTimer = 0;
unsigned long lastSampleTime = 0;
unsigned long lastRampUpTime = 0;
unsigned long lastLogTime = 0;
unsigned long lowVoltConfirmTimer = 0;

// --- BIẾN ĐỌC & XỬ LÝ XUNG GATE ĐÈN (CHO CHẾ ĐỘ CHÍNH) ---
volatile uint32_t lampRiseUs   = 0;
volatile uint32_t lampHighUs   = 0;
volatile uint32_t lampPeriodUs = 0;
volatile uint32_t lampLastEdge = 0;
volatile bool     lampLevel    = false; // Mức Gate đã ghi nhận lần trước (để loại cạnh ảo)

int acceptedInPwm = 0;
int prevInPwm     = 0;
int lampOutPwm    = 0;
unsigned long lastLampCheckTime = 0;

void IRAM_ATTR lampGateISR() {
  uint32_t now = micros();
  bool level = digitalRead(PIN_LAMP_IN);
  // Chỉ nhận khi mức đổi thật sự. Xung gần 0%/100% có nhịp rất ngắn: nếu ngắt chạy trễ
  // thì đọc ra cùng mức đã ghi nhận -> cạnh ảo/bị gộp, bỏ qua để không đo sai chu kỳ.
  if (level == lampLevel) return;
  lampLevel = level;

  if (level) {
    if (lampRiseUs != 0) {
      lampPeriodUs = now - lampRiseUs;
    }
    lampRiseUs = now;
  } else {
    lampHighUs = now - lampRiseUs;
  }
  lampLastEdge = now;
}

int readLampGatePwm() {
  noInterrupts();
  uint32_t lastEdge = lampLastEdge;
  uint32_t highUs   = lampHighUs;
  uint32_t periodUs = lampPeriodUs;
  interrupts();
  uint32_t now = micros(); // Lấy sau khi đọc để luôn now >= lastEdge

  if (now - lastEdge > 50000) {
    return (digitalRead(PIN_LAMP_IN) == HIGH) ? 255 : 0;
  }
  if (periodUs == 0) return 0;

  int pwm = (int)lroundf(((float)highUs / (float)periodUs) * 255.0f);
  return constrain(pwm, 0, 255);
}

int mapLampPwm(int inPwm) {
  for (int i = 0; i < LAMP_MAP_COUNT; i++) {
    if (abs(inPwm - LAMP_MAP[i].inTarget) <= LAMP_TOLERANCE) {
      return LAMP_MAP[i].outPwm;
    }
  }
  // Nếu không khớp nấc nào trong bảng thì giữ nguyên mức đang xuất
  return lampOutPwm;
}

void updateLampGateControl(unsigned long now) {
  if (now - lastLampCheckTime < 150) return; // Kiểm tra mỗi 150ms
  lastLampCheckTime = now;

  int inPwm = readLampGatePwm();

  // 1. Bo đèn tắt hẳn (<= 5) -> tắt đèn ngay
  if (inPwm <= LAMP_TOLERANCE) {
    acceptedInPwm = 0;
    lampOutPwm = 0;
  }
  // 2. Bo đèn tăng sáng (từ 0 lên hoặc tăng nấc bằng remote) -> cập nhật ngay
  else if (inPwm > acceptedInPwm + LAMP_TOLERANCE) {
    acceptedInPwm = inPwm;
    lampOutPwm = mapLampPwm(inPwm);
  }
  // 3. Bo đèn giảm sáng: chỉ nhận nếu tụt TỨC THÌ >= INSTANT_DROP_MIN trong 150ms (bấm remote)
  //    Nếu tụt nhỏ giọt từ từ (chế độ tự giảm sáng của bo zin) -> BỎ QUA!
  else if (prevInPwm - inPwm >= INSTANT_DROP_MIN) {
    acceptedInPwm = inPwm;
    lampOutPwm = mapLampPwm(inPwm);
  }

  // Ghi log khi tín hiệu Gate từ bo zin đổi từ 4 đơn vị trở lên (để xem dạng hạ sáng)
  if (abs(inPwm - prevInPwm) >= 4) {
    LOG_PRINTF("LAMP: in %3d -> %3d | accepted %3d | out %3d\n", prevInPwm, inPwm, acceptedInPwm, lampOutPwm);
  }

  prevInPwm = inPwm;
  analogWrite(PIN_LAMP_OUT, lampOutPwm);
}

// Đọc điện áp tấm pin (lọc trung bình 20 mẫu chống nhiễu)
float readPanelVoltage() {
  uint32_t sumMv = 0;
  for (int i = 0; i < 20; i++) {
    sumMv += analogReadMilliVolts(PIN_ADC);
    delayMicroseconds(200);
  }
  float adcVolt = (sumMv / 20.0f) / 1000.0f;
  return adcVolt * DIVIDER_RATIO;
}

void setChargePwm(int val) {
  pwmValue = constrain(val, 0, 255);
  // Qua tầng đệm NPN/N-MOSFET kéo G của MOSFET kênh P: logic thuận, cao = mở sạc.
  analogWrite(PIN_PWM, pwmValue);
}

// --- LED BÁO MỨC SẠC (không chặn, chỉ dùng millis) ---
// PWM sạc = 0: tắt | PWM thấp: chớp chậm (~1Hz) | PWM cao: chớp nhanh (~8Hz) | PWM = 255: sáng liên tục
unsigned long lastLedToggle = 0;
bool statusLedOn = false;

void statusLedWrite(bool on) {
  digitalWrite(PIN_STATUS_LED, (on == LED_ACTIVE_HIGH) ? HIGH : LOW);
}

void updateStatusLed(unsigned long now) {
  if (pwmValue <= 0) {
    statusLedOn = false;
    statusLedWrite(false);
    return;
  }
  if (pwmValue >= 255) {
    statusLedOn = true;
    statusLedWrite(true);
    return;
  }
  // Nửa chu kỳ chớp: 500ms (PWM = 1) giảm đều xuống 60ms (PWM = 254)
  unsigned long halfPeriod = 500UL - (unsigned long)(pwmValue - 1) * 440UL / 253UL;
  if (now - lastLedToggle >= halfPeriod) {
    lastLedToggle = now;
    statusLedOn = !statusLedOn;
    statusLedWrite(statusLedOn);
  }
}

const char* stateName(State s) {
  switch (s) {
    case WAIT_PANEL:     return "WAIT_PANEL";
    case BUCK_STABILIZE: return "BUCK_STABILIZE";
    case CHARGING:       return "CHARGING";
    case COOLDOWN:       return "COOLDOWN";
    default:             return "UNKNOWN";
  }
}

#if CHARGE_TEST_MODE
const int TEST_STEPS[] = { 0, 13, 26, 51, 77, 102, 128, 153, 204, 255 }; // ~0%,5%,10%,20%,30%,40%,50%,60%,80%,100%
const int TEST_STEP_COUNT = sizeof(TEST_STEPS) / sizeof(TEST_STEPS[0]);
const unsigned long TEST_STEP_MS = 10000;
unsigned long testStartMs = 0;
unsigned long testStepStartMs = 0;
unsigned long testLastPrintMs = 0;
int testIdx = -1; // -1: đang chờ 5s trước khi đóng relay; TEST_STEP_COUNT: đã xong

void runChargeTestLoop() {
  unsigned long now = millis();

  if (testIdx == -1) {
    if (now - testStartMs >= 5000) {
      digitalWrite(PIN_RELAY, HIGH);
      testIdx = 0;
      testStepStartMs = now;
      setChargePwm(TEST_STEPS[0]);
      Serial.println("TEST: Dong Relay, bat dau cac nac PWM sac");
    }
    return;
  }

  if (testIdx >= TEST_STEP_COUNT) return; // Đã xong, giữ tắt

  if (now - testStepStartMs >= TEST_STEP_MS) {
    testIdx++;
    testStepStartMs = now;
    if (testIdx >= TEST_STEP_COUNT) {
      setChargePwm(0);
      digitalWrite(PIN_RELAY, LOW);
      Serial.println("TEST: XONG. PWM = 0, Relay ngat.");
      return;
    }
    setChargePwm(TEST_STEPS[testIdx]);
  }

  if (now - testLastPrintMs >= 1000) {
    testLastPrintMs = now;
    float vPanel = readPanelVoltage();
    Serial.printf("TEST: nac %d/%d | ChargePWM: %3d (%3d%%) | V_panel: %5.2f V | con %lus\n",
                  testIdx + 1, TEST_STEP_COUNT, pwmValue, pwmValue * 100 / 255, vPanel,
                  (TEST_STEP_MS - (now - testStepStartMs)) / 1000);
  }
}
#endif

void setup() {
#if CALIBRATE_MODE
  runCalibrationSetup(PIN_ADC, PIN_RELAY, PIN_PWM, PIN_LAMP_IN, PIN_LAMP_OUT);
  return;
#endif

  // Đặt relay và PWM sạc về trạng thái tắt trước mọi thứ khác
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);

  pinMode(PIN_STATUS_LED, OUTPUT);
  statusLedWrite(false);

#if DEBUG_LOG || CHARGE_TEST_MODE
  Serial.begin(115200);
#endif

  digitalWrite(PIN_PWM, LOW); // Mức thấp = tắt sạc, đặt trước khi cấu hình PWM
  pinMode(PIN_PWM, OUTPUT);
  analogWriteFrequency(PIN_PWM, 1000);
  setChargePwm(0);

  pinMode(PIN_LAMP_IN, INPUT);
  lampLevel = digitalRead(PIN_LAMP_IN);
  attachInterrupt(digitalPinToInterrupt(PIN_LAMP_IN), lampGateISR, CHANGE);

  pinMode(PIN_LAMP_OUT, OUTPUT);
  analogWriteFrequency(PIN_LAMP_OUT, 1000);
  analogWrite(PIN_LAMP_OUT, 0);

  analogReadResolution(12);

  // Bật watchdog cho tác vụ loop()
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wdtCfg = {
    .timeout_ms = WDT_TIMEOUT_S * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  if (esp_task_wdt_init(&wdtCfg) == ESP_ERR_INVALID_STATE) {
    esp_task_wdt_reconfigure(&wdtCfg); // Đã được khởi tạo sẵn -> chỉ đổi cấu hình
  }
#else
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
#endif
  esp_task_wdt_add(NULL);

#if CHARGE_TEST_MODE
  testStartMs = millis();
#endif
}

void loop() {
#if CALIBRATE_MODE
  runCalibrationLoop(PIN_ADC, PIN_LAMP_OUT, DIVIDER_RATIO);
  return;
#endif

  esp_task_wdt_reset(); // Báo watchdog là chương trình vẫn đang chạy

#if CHARGE_TEST_MODE
  runChargeTestLoop();
  return;
#endif

  unsigned long now = millis();

  // Tự khởi động lại định kỳ (xem RESTART_SOFT_MS / RESTART_HARD_MS)
  bool safeToRestart = (currentState == WAIT_PANEL && pwmValue == 0 && lampOutPwm == 0);
  if ((now >= RESTART_SOFT_MS && safeToRestart) || now >= RESTART_HARD_MS) {
    setChargePwm(0);
    digitalWrite(PIN_RELAY, LOW);
    delay(100);
    esp_restart();
  }

  // Cập nhật điều khiển đèn từ tín hiệu Gate bo zin
  updateLampGateControl(now);

  // Cập nhật LED báo mức sạc (chạy mỗi vòng, không chặn)
  updateStatusLed(now);

  // Đọc áp tấm pin và điều khiển sạc mỗi 30ms
  if (now - lastSampleTime < 30) return;
  lastSampleTime = now;

  float vPanel = readPanelVoltage();

  // Giá trị đo vượt dải hợp lệ -> lỗi đo: tắt sạc, ngắt relay, nghỉ rồi thử lại
  if (vPanel > V_MAX_VALID) {
    setChargePwm(0);
    digitalWrite(PIN_RELAY, LOW);
    if (currentState != COOLDOWN) {
      stateTimer = now;
      currentState = COOLDOWN;
      LOG_PRINTLN("-> Ap doc bat thuong, ve trang thai an toan!");
    }
    return;
  }

  switch (currentState) {
    case WAIT_PANEL:
      setChargePwm(0);
      digitalWrite(PIN_RELAY, LOW);

      if (vPanel >= V_START_CHARGE) {
        if (now - stateTimer >= 5000) {
          digitalWrite(PIN_RELAY, HIGH);
          stateTimer = now;
          lowVoltConfirmTimer = now;
          currentState = BUCK_STABILIZE;
          LOG_PRINTLN("-> Dong Relay, cho 10s on dinh Buck...");
        }
      } else {
        stateTimer = now;
      }
      break;

    case BUCK_STABILIZE:
      setChargePwm(0);
      if (vPanel < V_CUTOFF_RELAY) {
        if (now - lowVoltConfirmTimer >= 300) {
          digitalWrite(PIN_RELAY, LOW);
          stateTimer = now;
          currentState = COOLDOWN;
          LOG_PRINTLN("-> Tut ap khi cho Buck, ngat Relay!");
        }
      } else {
        lowVoltConfirmTimer = now;
      }

      if (now - stateTimer >= 10000) {
        lastRampUpTime = now;
        lowVoltConfirmTimer = now;
        currentState = CHARGING;
        LOG_PRINTLN("-> Bat dau dieu khien PWM sac theo nang...");
      }
      break;

    case CHARGING:
      if (vPanel < V_EMERGENCY_ZERO) {
        setChargePwm(0);
      } else if (vPanel < V_TARGET_LOW) {
        // Giảm theo mức độ sụt áp: sụt nhẹ giảm từ từ, sụt sâu mới giảm nhanh
        setChargePwm(pwmValue - (vPanel < V_SOFT_LOW ? PWM_STEP_DOWN_FAST : PWM_STEP_DOWN_SLOW));
      } else if (vPanel >= V_TARGET_HIGH) {
        float over = vPanel - V_TARGET_HIGH; // Độ dư áp so với ngưỡng tăng
        unsigned long rampInterval = RAMP_INTERVAL_SLOW_MS;
        if (over >= V_RAMP_FAST_OVER)        rampInterval = RAMP_INTERVAL_FAST_MS;
        else if (over >= V_RAMP_MEDIUM_OVER) rampInterval = RAMP_INTERVAL_MEDIUM_MS;

        if (now - lastRampUpTime >= rampInterval) {
          lastRampUpTime = now;
          setChargePwm(pwmValue + PWM_STEP_UP);
        }
      }

      if (pwmValue == 0 && vPanel < V_CUTOFF_RELAY) {
        if (now - lowVoltConfirmTimer >= 1000) {
          digitalWrite(PIN_RELAY, LOW);
          stateTimer = now;
          currentState = COOLDOWN;
          LOG_PRINTLN("-> He cu dang sac / het nang, ngat Relay!");
        }
      } else {
        lowVoltConfirmTimer = now;
      }
      break;

    case COOLDOWN:
      setChargePwm(0);
      digitalWrite(PIN_RELAY, LOW);
      if (now - stateTimer >= 30000) {
        stateTimer = now;
        currentState = WAIT_PANEL;
        LOG_PRINTLN("-> Het nghi, quay lai cho ap 18V...");
      }
      break;
  }

  // In thông số mỗi 500ms để theo dõi qua Serial Monitor
  if (now - lastLogTime >= 500) {
    lastLogTime = now;
    LOG_PRINTF("State: %-14s | V_panel: %5.2f V | ChargePWM: %3d | LampOutPWM: %3d\n",
               stateName(currentState), vPanel, pwmValue, lampOutPwm);
  }
}
