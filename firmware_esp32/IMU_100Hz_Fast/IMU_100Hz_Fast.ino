// ============================================================================
// IMU_100Hz_Fast.ino — 100 Hz Compact QMI8658 IMU Streamer for ESP32
//
// Outputs 9-field CSV at 100 Hz (10 ms period) over 115200 UART:
//   IMU,seq,t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
//
// Compatible directly with exo_control/brain_py/imu_driver.py!
// Before compiling on Raspberry Pi, flash_esp32.sh copies QMI8658.h /
// QMI8658.cpp / QMI8658reg.h from ~/code/9DOF_Demo_v2/9DOF_Demo/.
// ============================================================================

#include <Wire.h>
#include "QMI8658.h"

#define S_SDA 32
#define S_SCL 33
#define SAMPLE_PERIOD_US 10000UL  // 100 Hz (change to 20000UL for 50 Hz)

static QMI8658 qmi;
static uint32_t seq = 0;
static uint32_t next_us = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(S_SDA, S_SCL);
  Wire.setClock(400000);
  delay(100);

  while (qmi.begin() == 0) {
    Serial.println("# WARN: qmi8658_init fail, retrying...");
    delay(500);
  }
  Serial.println("# OK: IMU_100Hz_Fast ready (100 Hz, 115200)");
  next_us = micros();
}

void loop() {
  uint32_t now_us = micros();
  if ((int32_t)(now_us - next_us) < 0) {
    return;
  }
  next_us += SAMPLE_PERIOD_US;
  if ((int32_t)(now_us - next_us) > (int32_t)(SAMPLE_PERIOD_US * 3)) {
    next_us = now_us + SAMPLE_PERIOD_US;
  }

  float acc[3] = {0.0f, 0.0f, 0.0f};
  float gyro[3] = {0.0f, 0.0f, 0.0f};
  qmi.read_sensor_data(acc, gyro);

  // Convert m/s^2 -> g if QMI8658 driver outputs m/s^2 (typical norm ~9.8)
  float acc_norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  float acc_scale = (acc_norm > 4.0f) ? (1.0f / 9.80665f) : 1.0f;

  // Compact ~68-byte frame easily fits inside 115200 baud @ 100 Hz (<60% bandwidth)
  char buf[128];
  snprintf(
      buf, sizeof(buf),
      "IMU,%lu,%lu,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f",
      (unsigned long)(++seq),
      (unsigned long)millis(),
      acc[0] * acc_scale, acc[1] * acc_scale, acc[2] * acc_scale,
      gyro[0], gyro[1], gyro[2]
  );
  Serial.println(buf);
}
