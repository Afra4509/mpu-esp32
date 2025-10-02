/*
 * ESP32 MPU6050 IMU Firmware with Madgwick Filter
 * 
 * Library yang diperlukan (Install via Arduino Library Manager):
 * 1. Buka Arduino IDE
 * 2. Tools -> Manage Libraries...
 * 3. Cari dan install:
 *    - Adafruit MPU6050 (v2.2.4+)
 *    - Adafruit Unified Sensor (v1.1.9+)
 * 
 * TIDAK PERLU ArduinoJson - kita gunakan manual JSON formatting
 * 
 * Koneksi MPU6050 ke ESP32:
 * VCC -> 3.3V
 * GND -> GND
 * SCL -> GPIO 22 (default I2C)
 * SDA -> GPIO 21 (default I2C)
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ====== KONFIGURASI PARAMETER ======
#define BAUD_RATE 115200
#define SAMPLE_RATE 100          // Hz - update rate
#define BETA 0.1f                // Madgwick filter gain (0.01-0.5, higher = faster but noisier)
#define CALIBRATION_SAMPLES 2000 // Jumlah sample untuk kalibrasi

// ====== VARIABEL GLOBAL ======
Adafruit_MPU6050 mpu;

// Offset kalibrasi
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;
float accelOffsetX = 0, accelOffsetY = 0, accelOffsetZ = 0;

// Quaternion untuk orientasi (w, x, y, z)
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

// Timing
unsigned long lastUpdate = 0;
float sampleFreq = SAMPLE_RATE;
float invSampleFreq = 1.0f / sampleFreq;

// Status
bool calibrated = false;
bool streamData = true;

// ====== MADGWICK FILTER ======
void madgwickUpdate(float gx, float gy, float gz, float ax, float ay, float az) {
  float recipNorm;
  float s0, s1, s2, s3;
  float qDot1, qDot2, qDot3, qDot4;
  float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

  // Rate of change of quaternion from gyroscope
  qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  // Compute feedback only if accelerometer measurement valid
  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    // Normalise accelerometer measurement
    recipNorm = 1.0f / sqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // Auxiliary variables to avoid repeated arithmetic
    _2q0 = 2.0f * q0;
    _2q1 = 2.0f * q1;
    _2q2 = 2.0f * q2;
    _2q3 = 2.0f * q3;
    _4q0 = 4.0f * q0;
    _4q1 = 4.0f * q1;
    _4q2 = 4.0f * q2;
    _8q1 = 8.0f * q1;
    _8q2 = 8.0f * q2;
    q0q0 = q0 * q0;
    q1q1 = q1 * q1;
    q2q2 = q2 * q2;
    q3q3 = q3 * q3;

    // Gradient descent algorithm corrective step
    s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
    
    recipNorm = 1.0f / sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
    s0 *= recipNorm;
    s1 *= recipNorm;
    s2 *= recipNorm;
    s3 *= recipNorm;

    // Apply feedback step
    qDot1 -= BETA * s0;
    qDot2 -= BETA * s1;
    qDot3 -= BETA * s2;
    qDot4 -= BETA * s3;
  }

  // Integrate rate of change of quaternion
  q0 += qDot1 * invSampleFreq;
  q1 += qDot2 * invSampleFreq;
  q2 += qDot3 * invSampleFreq;
  q3 += qDot4 * invSampleFreq;

  // Normalise quaternion
  recipNorm = 1.0f / sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;
}

// ====== KONVERSI QUATERNION KE EULER ANGLES ======
void quaternionToEuler(float &yaw, float &pitch, float &roll) {
  // Yaw (Z-axis rotation)
  float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
  float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
  roll = atan2(sinr_cosp, cosr_cosp) * 180.0f / PI;

  // Pitch (Y-axis rotation)
  float sinp = 2.0f * (q0 * q2 - q3 * q1);
  if (abs(sinp) >= 1)
    pitch = copysign(90.0f, sinp);
  else
    pitch = asin(sinp) * 180.0f / PI;

  // Roll (X-axis rotation)
  float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
  float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
  yaw = atan2(siny_cosp, cosy_cosp) * 180.0f / PI;
}

// ====== KALIBRASI ======
void calibrateSensors() {
  printJSON("status", "calibrating", "progress", 0);
  
  float gxSum = 0, gySum = 0, gzSum = 0;
  float axSum = 0, aySum = 0, azSum = 0;
  
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    gxSum += g.gyro.x;
    gySum += g.gyro.y;
    gzSum += g.gyro.z;
    axSum += a.acceleration.x;
    aySum += a.acceleration.y;
    azSum += a.acceleration.z;
    
    if (i % 200 == 0) {
      int progress = (i * 100) / CALIBRATION_SAMPLES;
      printJSON("status", "calibrating", "progress", progress);
    }
    
    delay(2);
  }
  
  gyroOffsetX = gxSum / CALIBRATION_SAMPLES;
  gyroOffsetY = gySum / CALIBRATION_SAMPLES;
  gyroOffsetZ = gzSum / CALIBRATION_SAMPLES;
  
  accelOffsetX = axSum / CALIBRATION_SAMPLES;
  accelOffsetY = aySum / CALIBRATION_SAMPLES;
  accelOffsetZ = (azSum / CALIBRATION_SAMPLES) - 9.81; // Kompensasi gravitasi
  
  calibrated = true;
  
  Serial.print("{\"status\":\"calibrated\",\"gyro\":[");
  Serial.print(gyroOffsetX, 4);
  Serial.print(",");
  Serial.print(gyroOffsetY, 4);
  Serial.print(",");
  Serial.print(gyroOffsetZ, 4);
  Serial.print("],\"accel\":[");
  Serial.print(accelOffsetX, 4);
  Serial.print(",");
  Serial.print(accelOffsetY, 4);
  Serial.print(",");
  Serial.print(accelOffsetZ, 4);
  Serial.println("]}");
}

// ====== HELPER: PRINT JSON ======
void printJSON(const char* key1, const char* val1) {
  Serial.print("{\"");
  Serial.print(key1);
  Serial.print("\":\"");
  Serial.print(val1);
  Serial.println("\"}");
}

void printJSON(const char* key1, const char* val1, const char* key2, int val2) {
  Serial.print("{\"");
  Serial.print(key1);
  Serial.print("\":\"");
  Serial.print(val1);
  Serial.print("\",\"");
  Serial.print(key2);
  Serial.print("\":");
  Serial.print(val2);
  Serial.println("}");
}

void printJSON(const char* key1, const char* val1, const char* key2, const char* val2) {
  Serial.print("{\"");
  Serial.print(key1);
  Serial.print("\":\"");
  Serial.print(val1);
  Serial.print("\",\"");
  Serial.print(key2);
  Serial.print("\":\"");
  Serial.print(val2);
  Serial.println("\"}");
}

// ====== SETUP ======
void setup() {
  Serial.begin(BAUD_RATE);
  while (!Serial) delay(10);
  
  printJSON("status", "initializing");
  
  // Inisialisasi MPU6050
  if (!mpu.begin()) {
    printJSON("status", "error", "message", "MPU6050 not found");
    while (1) delay(10);
  }
  
  // Konfigurasi MPU6050
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  
  printJSON("status", "ready", "message", "Send 'CAL' to calibrate");
  
  lastUpdate = millis();
}

// ====== LOOP ======
void loop() {
  // Baca perintah dari serial
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    
    if (cmd == "CAL") {
      calibrateSensors();
    } else if (cmd == "START") {
      streamData = true;
      printJSON("status", "streaming");
    } else if (cmd == "STOP") {
      streamData = false;
      printJSON("status", "stopped");
    } else if (cmd == "INFO") {
      Serial.print("{\"status\":\"info\",\"calibrated\":");
      Serial.print(calibrated ? "true" : "false");
      Serial.print(",\"sample_rate\":");
      Serial.print(SAMPLE_RATE);
      Serial.print(",\"beta\":");
      Serial.print(BETA, 3);
      Serial.println("}");
    }
  }
  
  // Update filter dengan sample rate yang konsisten
  unsigned long now = millis();
  if (now - lastUpdate >= (1000 / SAMPLE_RATE)) {
    lastUpdate = now;
    
    // Baca sensor
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    // Aplikasikan kalibrasi
    float gx = g.gyro.x - gyroOffsetX;
    float gy = g.gyro.y - gyroOffsetY;
    float gz = g.gyro.z - gyroOffsetZ;
    float ax = a.acceleration.x - accelOffsetX;
    float ay = a.acceleration.y - accelOffsetY;
    float az = a.acceleration.z - accelOffsetZ;
    
    // Update Madgwick filter
    madgwickUpdate(gx, gy, gz, ax, ay, az);
    
    // Kirim data jika streaming aktif
    if (streamData && calibrated) {
      float yaw, pitch, roll;
      quaternionToEuler(yaw, pitch, roll);
      
      // Format JSON manual (tanpa library)
      Serial.print("{\"yaw\":");
      Serial.print(yaw, 2);
      Serial.print(",\"pitch\":");
      Serial.print(pitch, 2);
      Serial.print(",\"roll\":");
      Serial.print(roll, 2);
      Serial.print(",\"q\":[");
      Serial.print(q0, 4);
      Serial.print(",");
      Serial.print(q1, 4);
      Serial.print(",");
      Serial.print(q2, 4);
      Serial.print(",");
      Serial.print(q3, 4);
      Serial.print("],\"temp\":");
      Serial.print(temp.temperature, 1);
      Serial.println("}");
    }
  }
}
