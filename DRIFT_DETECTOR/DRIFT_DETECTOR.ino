#include <Wire.h>
#include <SPI.h>
#include <driver/pcnt.h>
#include "esp_timer.h"
#include <ICM20948_WE.h>
#include <ESP32Servo.h>
#include <Adafruit_NeoPixel.h>

// Pines IMU (SPI)
#define SPI_SCK   18
#define SPI_MISO  19
#define SPI_MOSI  23
#define IMU_CS     5

// Encoder MT6701
#define ENC_A     32
#define ENC_B     33
#define ENC_Z     25   // no usado

// Receptor RC y servo
#define PIN_RX     4
#define PIN_SERVO  12

// LED indicador
#define PIN_LED    27

// Constantes físicas y temporales
#define DEG_TO_RAD        0.01745329252f
#define PULSES_PER_REV    4096.0f
#define UPDATE_US         100000
#define WHEEL_RADIUS      0.032f
#define WHEELBASE         0.26f
#define STEER_MIN_RAD     0.05f

// Parámetros de detección de drift
#define DRIFT_RATIO       1.5f
#define MIN_SPEED_FORWARD 0.3f
#define MIN_SPEED_REVERSE 0.15f
#define MIN_YAW_EXPECTED  0.08f
#define HYSTERESIS_FACTOR 1.2f

// Filtros
#define GYRO_FILTER_ALPHA 0.3f
#define MIN_TIME_DRIFT_MS 150

// PCNT
#define MAX_PCNT          32767
#define MIN_PCNT         -32768

// PWM / Servo
#define FACTOR            2.0f
#define US_MIN_SAFE       500
#define US_MAX_SAFE       2500
#define PRINT_INTERVAL_MS 200

// Calibración real de la dirección
#define PWM_CENTER 1291.0f
#define PWM_RIGHT  1094.0f   // +25°
#define PWM_LEFT   1488.0f   // -25°
#define STEER_MAX  25.0f

ICM20948_WE imu(IMU_CS, true);
Servo steeringServo;
Adafruit_NeoPixel led(1, PIN_LED, NEO_GRB + NEO_KHZ800);

uint64_t last_time = 0;

// IMU
float gyro_bias = 0.0f;
float yaw_rate = 0.0f;
float filtered_yaw_rate = 0.0f;

// Encoder
int16_t last_count = 0;
float filtered_rpm = 0.0f;
float wheel_v = 0.0f;

// PWM receptor
volatile unsigned long lastRisingTime = 0;
volatile unsigned long lastPulseWidth = 1500;
volatile bool newPulseAvailable = false;

float steer_angle = 0.0f;
float yaw_expected = 0.0f;

// Estado de drift
bool drift_state = false;
unsigned long drift_start_time = 0;
unsigned long last_drift_change = 0;

// Convierte PWM del receptor a ángulo de dirección en grados
float pwmToSteerDeg(int pwm) {
  if (pwm < PWM_CENTER) {
    return (PWM_CENTER - pwm) * STEER_MAX /
           (PWM_CENTER - PWM_RIGHT);
  } else {
    return -(pwm - PWM_CENTER) * STEER_MAX /
            (PWM_LEFT - PWM_CENTER);
  }
}

// Configuración del contador hardware para el encoder
void setupPCNT() {
  pcnt_config_t cfg = {};
  cfg.pulse_gpio_num = ENC_A;
  cfg.ctrl_gpio_num  = ENC_B;
  cfg.channel        = PCNT_CHANNEL_0;
  cfg.unit           = PCNT_UNIT_0;
  cfg.pos_mode = PCNT_COUNT_INC;
  cfg.neg_mode = PCNT_COUNT_DEC;
  cfg.lctrl_mode = PCNT_MODE_REVERSE;
  cfg.hctrl_mode = PCNT_MODE_KEEP;
  cfg.counter_h_lim = MAX_PCNT;
  cfg.counter_l_lim = MIN_PCNT;

  pcnt_unit_config(&cfg);
  pcnt_set_filter_value(PCNT_UNIT_0, 100);
  pcnt_filter_enable(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
}

// Calcula el delta del encoder teniendo en cuenta overflow
int16_t getDelta(int16_t current) {
  int16_t delta = current - last_count;
  if (delta > 30000) delta -= 65536;
  if (delta < -30000) delta += 65536;
  last_count = current;
  return delta;
}

// Filtro simple para estabilizar RPM
float filterRPM(float rpm) {
  if (rpm < 0) rpm = -rpm;

  if (rpm < 5000) {
    if (abs(rpm - filtered_rpm) > 1000 && filtered_rpm > 10)
      return filtered_rpm;

    filtered_rpm = 0.7f * filtered_rpm + 0.3f * rpm;
  }
  return filtered_rpm;
}

// Calibración del offset del giroscopio
void calibrateGyro() {
  float sum = 0;
  for (int i = 0; i < 120; i++) {
    imu.readSensor();
    xyzFloat g;
    imu.getGyrValues(&g);
    sum += g.z * DEG_TO_RAD;
    delay(5);
  }
  gyro_bias = sum / 120.0f;
}

// ISR para medir ancho de pulso PWM
void IRAM_ATTR rxPinISR() {
  int state = digitalRead(PIN_RX);
  unsigned long t = micros();

  if (state == HIGH) {
    lastRisingTime = t;
  } else if (lastRisingTime != 0) {
    unsigned long width = t - lastRisingTime;
    if (width >= 200 && width <= 3000) {
      lastPulseWidth = width;
      newPulseAvailable = true;
    }
    lastRisingTime = 0;
  }
}

// Limita el PWM a valores seguros
unsigned long safeClampMicroseconds(long us) {
  if (us < US_MIN_SAFE) return US_MIN_SAFE;
  if (us > US_MAX_SAFE) return US_MAX_SAFE;
  return (unsigned long)us;
}

void setup() {
  Serial.begin(115200);
  delay(100);

  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
  imu.init();
  imu.setGyrRange(ICM20948_GYRO_RANGE_500);
  imu.setGyrDLPF(ICM20948_DLPF_3);
  calibrateGyro();

  setupPCNT();
  pcnt_get_counter_value(PCNT_UNIT_0, &last_count);
  last_time = esp_timer_get_time();

  pinMode(PIN_RX, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_RX), rxPinISR, CHANGE);

  steeringServo.setPeriodHertz(50);
  steeringServo.attach(PIN_SERVO);
  steeringServo.writeMicroseconds(1500);

  led.begin();
  led.show();

  Serial.println("yaw_rate | wheel_v | steer_deg | yaw_exp | DRIFT | pwmRx");
}

void loop() {
  static unsigned long lastPrint = 0;
  static unsigned long localPulse = 1500;

  uint64_t now = esp_timer_get_time();
  if (now - last_time < UPDATE_US) return;

  float dt = (now - last_time) * 1e-6f;
  last_time = now;

  imu.readSensor();
  xyzFloat g;
  imu.getGyrValues(&g);
  yaw_rate = (g.z * DEG_TO_RAD) - gyro_bias;

  filtered_yaw_rate =
    GYRO_FILTER_ALPHA * yaw_rate +
    (1.0f - GYRO_FILTER_ALPHA) * filtered_yaw_rate;

  int16_t count;
  pcnt_get_counter_value(PCNT_UNIT_0, &count);
  int16_t delta = getDelta(count);
  float revs = delta / PULSES_PER_REV;
  float rpm = filterRPM((revs / dt) * 60.0f);
  wheel_v = (rpm / 60.0f) * 2.0f * PI * WHEEL_RADIUS;

  if (newPulseAvailable) {
    noInterrupts();
    localPulse = lastPulseWidth;
    newPulseAvailable = false;
    interrupts();
  }

  float outF = 1500.0f + FACTOR * ((float)localPulse - 1500.0f);
  steeringServo.writeMicroseconds(
    safeClampMicroseconds((long)outF)
  );

  steer_angle = pwmToSteerDeg((int)localPulse);

  yaw_expected = 0.0f;
  if (fabs(steer_angle * DEG_TO_RAD) > STEER_MIN_RAD &&
      fabs(wheel_v) > 0.05f) {
    yaw_expected = (wheel_v / WHEELBASE) *
                   tan(steer_angle * DEG_TO_RAD);
  }

  bool raw_drift_detected = false;

  bool is_forward = wheel_v > MIN_SPEED_FORWARD;
  bool is_reverse = wheel_v < -MIN_SPEED_REVERSE;
  bool valid_yaw  = fabs(yaw_expected) > MIN_YAW_EXPECTED;

  if ((is_forward || is_reverse) && valid_yaw) {
    float threshold = DRIFT_RATIO * fabs(yaw_expected);
    float activate_th   = threshold;
    float deactivate_th = threshold / HYSTERESIS_FACTOR;

    if (!drift_state)
      raw_drift_detected = fabs(filtered_yaw_rate) > activate_th;
    else
      raw_drift_detected = fabs(filtered_yaw_rate) > deactivate_th;
  }

  unsigned long now_ms = millis();

  if (raw_drift_detected && !drift_state) {
    if (drift_start_time == 0)
      drift_start_time = now_ms;
    else if (now_ms - drift_start_time >= MIN_TIME_DRIFT_MS) {
      drift_state = true;
      last_drift_change = now_ms;
    }
  } else if (!raw_drift_detected && drift_state) {
    if (now_ms - last_drift_change >= MIN_TIME_DRIFT_MS) {
      drift_state = false;
      drift_start_time = 0;
    }
  } else if (raw_drift_detected && drift_state) {
    last_drift_change = now_ms;
  }

  if (is_reverse && !is_forward) {
    if (drift_state && now_ms - last_drift_change > 1000) {
      drift_state = false;
      drift_start_time = 0;
    }
  }

  led.setPixelColor(0,
    drift_state ? led.Color(255,0,0) : led.Color(0,0,0));
  led.show();

  if (millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();
    Serial.print(filtered_yaw_rate, 3); Serial.print(" | ");
    Serial.print(wheel_v, 3);           Serial.print(" | ");
    Serial.print(steer_angle, 2);       Serial.print(" | ");
    Serial.print(yaw_expected, 3);      Serial.print(" | ");
    Serial.print(drift_state ? "ON" : "OFF");
    Serial.print(" | ");
    Serial.println(localPulse);
  }
}
