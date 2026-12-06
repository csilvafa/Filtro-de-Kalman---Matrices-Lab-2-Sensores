#include <Wire.h>
#include <math.h>

// Pines I2C ESP32-C3 SuperMini y direcciones verificadas
#define SDA_PIN 8
#define SCL_PIN 9
#define BMI160_ADDR 0x69
#define QMC5883L_ADDR 0x0D

// Frecuencia de muestreo: 50 Hz -> dt = 0.02 s (20,000 us)
const float DT = 0.02f;
const unsigned long DT_US = 20000;
unsigned long last_us = 0;

// -------------------------------------------------------------------------
// 1. CALIBRACIÓN DEL MAGNETÓMETRO (Hard-Iron: m0 = (max + min) / 2)
// Reemplaza estos ceros por los offsets de tu grabación 3D cuando los tengas
// -------------------------------------------------------------------------
const float MAG_OFFSET_X = 0.0f;
const float MAG_OFFSET_Y = 0.0f;
const float MAG_OFFSET_Z = 0.0f;

// Sesgo (bias) del giroscopio (se calcula automáticamente al arrancar)
float gyro_bias_x = 0.0f;
float gyro_bias_y = 0.0f;
float gyro_bias_z = 0.0f;

// -------------------------------------------------------------------------
// 2. MATRICES DEL FILTRO DE KALMAN (en grados y grados^2)
// F = I, G = dt * I, H = I
// -------------------------------------------------------------------------
// Factor de sintonización para Q (1.0 = valor teórico exacto; sube a 10-50 si hay retardo en giros rápidos)
const float Q_SCALE = 1.0f;

const float Q_roll  = 1.20e-6f * Q_SCALE;
const float Q_pitch = 1.00e-6f * Q_SCALE;
const float Q_yaw   = 8.62e-7f * Q_SCALE;

const float R_roll  = 0.003639f;
const float R_pitch = 0.004179f;
const float R_yaw   = 0.341164f;

// Vector de estado x = [roll, pitch, yaw]^T (en grados) y covarianza P
float x_roll = 0.0f, x_pitch = 0.0f, x_yaw = 0.0f;
float P_roll = 1.0f, P_pitch = 1.0f, P_yaw = 1.0f;

// Envuelve ángulos al rango [-180, 180] grados para evitar saltos en Yaw
float wrapAngle180(float angle) {
  while (angle > 180.0f) angle -= 360.0f;
  while (angle < -180.0f) angle += 360.0f;
  return angle;
}

void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void initSensors() {
  // Inicializar BMI160 (0x69)
  writeReg(BMI160_ADDR, 0x7E, 0x11); // Acelerómetro en modo normal
  delay(10);
  writeReg(BMI160_ADDR, 0x7E, 0x15); // Giroscopio en modo normal
  delay(80);
  writeReg(BMI160_ADDR, 0x41, 0x03); // Rango acc: +-2g (16384 LSB/g)
  writeReg(BMI160_ADDR, 0x43, 0x03); // Rango gyro: +-250 dps (131.2 LSB/dps)

  // Inicializar clon QMC5883L (0x0D)
  writeReg(QMC5883L_ADDR, 0x0B, 0x01); // Periodo SET/RESET
  delay(10);
  writeReg(QMC5883L_ADDR, 0x09, 0x1D); // Modo continuo, 200Hz, +-8G (30 LSB/uT), OSR 512
  delay(10);
}

void readRawSensors(float &ax, float &ay, float &az,
                    float &gx, float &gy, float &gz,
                    float &mx, float &my, float &mz) {
  // Leer 12 bytes desde BMI160 (0x0C..0x17: Gyro XYZ + Acc XYZ)
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(0x0C);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)BMI160_ADDR, (uint8_t)12);

  int16_t raw_gx = Wire.read() | (Wire.read() << 8);
  int16_t raw_gy = Wire.read() | (Wire.read() << 8);
  int16_t raw_gz = Wire.read() | (Wire.read() << 8);
  int16_t raw_ax = Wire.read() | (Wire.read() << 8);
  int16_t raw_ay = Wire.read() | (Wire.read() << 8);
  int16_t raw_az = Wire.read() | (Wire.read() << 8);

  gx = raw_gx / 131.2f;
  gy = raw_gy / 131.2f;
  gz = raw_gz / 131.2f;
  ax = raw_ax / 16384.0f;
  ay = raw_ay / 16384.0f;
  az = raw_az / 16384.0f;

  // Leer 6 bytes desde QMC5883L (0x00..0x05: Mag XYZ)
  Wire.beginTransmission(QMC5883L_ADDR);
  Wire.write(0x00);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)QMC5883L_ADDR, (uint8_t)6);

  int16_t raw_mx = Wire.read() | (Wire.read() << 8);
  int16_t raw_my = Wire.read() | (Wire.read() << 8);
  int16_t raw_mz = Wire.read() | (Wire.read() << 8);

  // Conversión a microteslas (uT) y resta de offset hard-iron
  mx = (raw_mx / 30.0f) - MAG_OFFSET_X;
  my = (raw_my / 30.0f) - MAG_OFFSET_Y;
  mz = (raw_mz / 30.0f) - MAG_OFFSET_Z;
}

void computeObservedAngles(float ax, float ay, float az,
                           float mx, float my, float mz,
                           float &roll_obs, float &pitch_obs, float &yaw_obs) {
  float phi_rad = atan2f(ay, az);
  float theta_rad = atan2f(-ax, sqrtf(ay * ay + az * az));

  // Compensación de inclinación (tilt-compensation) para el magnetómetro
  float mx_h = mx * cosf(theta_rad)
             + my * sinf(phi_rad) * sinf(theta_rad)
             + mz * cosf(phi_rad) * sinf(theta_rad);
  float my_h = my * cosf(phi_rad) - mz * sinf(phi_rad);
  float psi_rad = atan2f(-my_h, mx_h);

  const float RAD2DEG = 180.0f / PI;
  roll_obs  = phi_rad * RAD2DEG;
  pitch_obs = theta_rad * RAD2DEG;
  yaw_obs   = psi_rad * RAD2DEG;
}

void calibrateGyroBias() {
  const int N = 150; // 3 segundos a 50 Hz
  float sum_x = 0.0f, sum_y = 0.0f, sum_z = 0.0f;
  float ax, ay, az, gx, gy, gz, mx, my, mz;

  Serial.println("# Calibrando bias del giroscopio (no mover la protoboard)...");
  for (int i = 0; i < N; i++) {
    readRawSensors(ax, ay, az, gx, gy, gz, mx, my, mz);
    sum_x += gx;
    sum_y += gy;
    sum_z += gz;
    delay(20);
  }
  gyro_bias_x = sum_x / N;
  gyro_bias_y = sum_y / N;
  gyro_bias_z = sum_z / N;

  // Inicializar el estado x0 con la orientación inicial observada
  readRawSensors(ax, ay, az, gx, gy, gz, mx, my, mz);
  computeObservedAngles(ax, ay, az, mx, my, mz, x_roll, x_pitch, x_yaw);
  Serial.println("# Calibracion lista.");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  initSensors();
  calibrateGyroBias();

  // Encabezado CSV: ángulos observados (crudos) vs ángulos filtrados (Kalman)
  Serial.println("t_s,roll_obs,pitch_obs,yaw_obs,roll_kf,pitch_kf,yaw_kf");
  last_us = micros();
}

void loop() {
  unsigned long now_us = micros();
  if (now_us - last_us < DT_US) return;
  last_us += DT_US;

  float ax, ay, az, gx, gy, gz, mx, my, mz;
  readRawSensors(ax, ay, az, gx, gy, gz, mx, my, mz);

  // Restar sesgo estático del giroscopio (entrada u_k en deg/s)
  float u_roll  = gx - gyro_bias_x;
  float u_pitch = gy - gyro_bias_y;
  float u_yaw   = gz - gyro_bias_z;

  // Vector de observación z_k desde acelerómetro + magnetómetro (en grados)
  float z_roll, z_pitch, z_yaw;
  computeObservedAngles(ax, ay, az, mx, my, mz, z_roll, z_pitch, z_yaw);

  // =========================================================================
  // ETAPA 1: PREDICCIÓN (x_{k|k-1} = F*x + G*u ; P_{k|k-1} = F*P*F^T + Q)
  // =========================================================================
  x_roll  = x_roll  + DT * u_roll;
  x_pitch = x_pitch + DT * u_pitch;
  x_yaw   = wrapAngle180(x_yaw + DT * u_yaw);

  P_roll  = P_roll  + Q_roll;
  P_pitch = P_pitch + Q_pitch;
  P_yaw   = P_yaw   + Q_yaw;

  // =========================================================================
  // ETAPA 2: CORRECCIÓN (K = P*H^T*(H*P*H^T + R)^-1 ; x = x + K*(z - H*x))
  // =========================================================================
  float K_roll  = P_roll  / (P_roll  + R_roll);
  float K_pitch = P_pitch / (P_pitch + R_pitch);
  float K_yaw   = P_yaw   / (P_yaw   + R_yaw);

  x_roll  = x_roll  + K_roll  * (z_roll  - x_roll);
  x_pitch = x_pitch + K_pitch * (z_pitch - x_pitch);
  x_yaw   = wrapAngle180(x_yaw + K_yaw * wrapAngle180(z_yaw - x_yaw));

  P_roll  = (1.0f - K_roll)  * P_roll;
  P_pitch = (1.0f - K_pitch) * P_pitch;
  P_yaw   = (1.0f - K_yaw)   * P_yaw;

  // Enviar salida por Serial a 50 Hz
  float t_s = now_us * 1e-6f;
  Serial.print(t_s, 3);       Serial.print(',');
  Serial.print(z_roll, 2);    Serial.print(',');
  Serial.print(z_pitch, 2);   Serial.print(',');
  Serial.print(z_yaw, 2);     Serial.print(',');
  Serial.print(x_roll, 2);    Serial.print(',');
  Serial.print(x_pitch, 2);   Serial.print(',');
  Serial.println(x_yaw, 2);
}
