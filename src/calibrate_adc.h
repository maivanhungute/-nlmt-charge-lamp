#pragma once
#include <Arduino.h>

// --- BIẾN ĐỌC XUNG GATE TỪ BO ĐÈN ---
static volatile uint32_t calRiseUs   = 0;
static volatile uint32_t calFallUs   = 0;
static volatile uint32_t calHighUs   = 0;
static volatile uint32_t calPeriodUs = 0;
static volatile uint32_t calLastEdge = 0;
static int calPinIn = -1;

static volatile bool calLevel = false; // Mức Gate đã ghi nhận lần trước (để loại cạnh ảo)

void IRAM_ATTR calGateISR() {
  uint32_t now = micros();
  bool level = digitalRead(calPinIn);
  // Chỉ nhận khi mức đổi thật sự (xung gần 0%/100% có nhịp rất ngắn dễ bị đọc trễ)
  if (level == calLevel) return;
  calLevel = level;

  if (level) {
    if (calRiseUs != 0) {
      calPeriodUs = now - calRiseUs;
    }
    calRiseUs = now;
  } else {
    calHighUs = now - calRiseUs;
    calFallUs = now;
  }
  calLastEdge = now;
}

inline int readCalGatePwm(float &outFreqHz) {
  noInterrupts();
  uint32_t lastEdge = calLastEdge;
  uint32_t highUs   = calHighUs;
  uint32_t periodUs = calPeriodUs;
  interrupts();
  uint32_t now = micros(); // Lấy sau khi đọc để luôn now >= lastEdge

  // Nếu quá 50ms không có cạnh xung -> tín hiệu đang giữ mức tĩnh 0 hoặc 255
  if (now - lastEdge > 50000) {
    outFreqHz = 0.0f;
    return (digitalRead(calPinIn) == HIGH) ? 255 : 0;
  }

  if (periodUs == 0) {
    outFreqHz = 0.0f;
    return 0;
  }

  outFreqHz = 1000000.0f / (float)periodUs;
  int pwm = (int)lroundf(((float)highUs / (float)periodUs) * 255.0f);
  return constrain(pwm, 0, 255);
}

// Chế độ đo chuẩn hóa ADC + đọc xung Gate đèn (giữ Relay sạc TẮT và PWM sạc = 0)
inline void runCalibrationSetup(int pinAdc, int pinRelay, int pinPwmCharge,
                                 int pinLampIn, int pinLampOut) {
  Serial.begin(115200);

  pinMode(pinRelay, OUTPUT);
  digitalWrite(pinRelay, LOW);

  // Qua tầng đệm NPN/N-MOSFET: mức THẤP = tắt sạc
  digitalWrite(pinPwmCharge, LOW);
  pinMode(pinPwmCharge, OUTPUT);

  calPinIn = pinLampIn;
  pinMode(pinLampIn, INPUT);
  calLevel = digitalRead(pinLampIn);
  attachInterrupt(digitalPinToInterrupt(pinLampIn), calGateISR, CHANGE);

  pinMode(pinLampOut, OUTPUT);
  analogWriteFrequency(pinLampOut, 1000);
  analogWrite(pinLampOut, 0);

  analogReadResolution(12);

  delay(1000);
  Serial.println("=== CHE DO CHUAN HOA ADC + DOC XUNG GATE DEN ===");
  Serial.println("1. Do ap tam pin bang VOM -> doi chieu RAW & ADC_mV.");
  Serial.println("2. Bam remote den cac nac sang -> ghi lai gia tri GATE_PWM (0..255).");
}

inline void runCalibrationLoop(int pinAdc, int pinLampOut, float dividerRatio) {
  uint32_t sumRaw = 0;
  uint32_t sumMv  = 0;
  const int SAMPLES = 50;

  for (int i = 0; i < SAMPLES; i++) {
    sumRaw += analogRead(pinAdc);
    sumMv  += analogReadMilliVolts(pinAdc);
    delay(5);
  }

  float avgRaw = sumRaw / (float)SAMPLES;
  float avgMv  = sumMv  / (float)SAMPLES;

  float gateFreq = 0.0f;
  int gatePwm = readCalGatePwm(gateFreq);

  // Cho tín hiệu đi thẳng ra MOSFET đèn trong lúc test để bạn nhìn thấy đèn đổi sáng
  analogWrite(pinLampOut, gatePwm);

  float vPanel = (avgMv / 1000.0f) * dividerRatio; // Áp tấm pin sau khi nhân hệ số cầu chia

  Serial.printf("RAW: %6.1f | ADC_mV: %6.1f mV | V_PANEL: %6.2f V | GATE_PWM: %3d/255 (Freq: %6.1f Hz)\n",
                avgRaw, avgMv, vPanel, gatePwm, gateFreq);

  delay(300);
}
