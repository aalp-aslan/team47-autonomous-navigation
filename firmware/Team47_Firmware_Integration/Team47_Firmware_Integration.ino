#include <Arduino.h>
#include <Adafruit_VL53L0X.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <cstdio>
#include <esp_timer.h>

// Motor pinleri
const int IN1 = 25;
const int IN2 = 26;
const int IN3 = 27;
const int IN4 = 14;

const int RIGHT_MOTOR_SPEED = 200;
const int LEFT_MOTOR_SPEED = 200;
const int PWM_FREQ = 8000;
const int PWM_RESOLUTION = 8;

// Encoder pinleri
const int LEFT_ENCODER_PIN = 33;
const int RIGHT_ENCODER_PIN = 32;
constexpr uint32_t ENCODER_SAMPLE_INTERVAL_US = 250;
constexpr uint8_t ENCODER_STABLE_SAMPLES = 5;

struct EncoderInput {
  bool stableHigh = true;
  uint8_t differingSamples = 0;

  // Accept a level change only after consecutive matching samples.
  // Count the transition to LOW, once per opening in the encoder disc.
  bool sample(bool high) {
    if (high == stableHigh) {
      differingSamples = 0;
      return false;
    }
    if (++differingSamples < ENCODER_STABLE_SAMPLES) {
      return false;
    }
    stableHigh = high;
    differingSamples = 0;
    return !high;
  }
};

EncoderInput leftEncoderInput;
EncoderInput rightEncoderInput;
esp_timer_handle_t encoderSamplingTimer = nullptr;
portMUX_TYPE encoderCountsMutex = portMUX_INITIALIZER_UNLOCKED;

// MPU6050 ve CJMCU-530 (VL53L0X), ortak I2C hatti.
constexpr int SENSOR_SDA_PIN = 21;
constexpr int SENSOR_SCL_PIN = 22;
constexpr uint8_t MPU6050_WHO_AM_I = 0x75;
constexpr uint8_t MPU6050_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU6050_CONFIG = 0x1A;
constexpr uint8_t MPU6050_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU6050_GYRO_ZOUT_H = 0x47;
// MPU6050 duz ve +Z yukari bakacak sekilde takilir. Ters montajda -1.0f kullanin.
constexpr float IMU_YAW_SIGN = 1.0f;
constexpr float GYRO_LSB_PER_DEG_PER_SEC = 131.0f;  // +/-250 deg/s
constexpr uint32_t GYRO_SAMPLE_INTERVAL_US = 10000;
constexpr uint32_t GYRO_MAX_GAP_US = 100000;
constexpr uint32_t TOF_POLL_INTERVAL_MS = 10;
constexpr uint32_t TOF_STALE_MS = 200;

Adafruit_VL53L0X tof;
uint8_t mpuAddress = 0;
bool tofReady = false;
bool yawSampleValid = false;
bool rangeSampleValid = false;
float gyroBias = 0.0f;
float yawDeg = 0.0f;
uint16_t distanceMm = 0;
uint32_t lastGyroPollUs = 0;
uint32_t lastGyroSampleUs = 0;
uint32_t lastTofPollMs = 0;
uint32_t lastRangeSampleMs = 0;

unsigned long leftEncoderPulses = 0;
unsigned long rightEncoderPulses = 0;

unsigned long lastEncoderLogTime = 0;
unsigned long previousLeftPulses = 0;
unsigned long previousRightPulses = 0;

// Wi-Fi bilgileri
const char* ssid = "RobotESP32";
const char* password = "robot1234";

WebServer server(80);

String pendingLogs = "";
String lastLoggedCommand = "";

void addLog(String message) {
  String entry = "[" + String(millis() / 1000) + "s] " + message + "\n";

  pendingLogs += entry;
  Serial.print(entry);
}

void sampleEncoders(void*) {
  const bool leftPulse = leftEncoderInput.sample(digitalRead(LEFT_ENCODER_PIN) == HIGH);
  const bool rightPulse = rightEncoderInput.sample(digitalRead(RIGHT_ENCODER_PIN) == HIGH);
  if (!leftPulse && !rightPulse) {
    return;
  }
  portENTER_CRITICAL(&encoderCountsMutex);
  leftEncoderPulses += leftPulse;
  rightEncoderPulses += rightPulse;
  portEXIT_CRITICAL(&encoderCountsMutex);
}

bool initializeEncoderSampling() {
  pinMode(LEFT_ENCODER_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_PIN, INPUT_PULLUP);
  leftEncoderInput.stableHigh = digitalRead(LEFT_ENCODER_PIN) == HIGH;
  rightEncoderInput.stableHigh = digitalRead(RIGHT_ENCODER_PIN) == HIGH;

  esp_timer_create_args_t timerArgs = {};
  timerArgs.callback = sampleEncoders;
  timerArgs.dispatch_method = ESP_TIMER_TASK;
  timerArgs.name = "encoders";
  timerArgs.skip_unhandled_events = true;
  if (esp_timer_create(&timerArgs, &encoderSamplingTimer) != ESP_OK) {
    return false;
  }
  if (esp_timer_start_periodic(encoderSamplingTimer, ENCODER_SAMPLE_INTERVAL_US) != ESP_OK) {
    esp_timer_delete(encoderSamplingTimer);
    encoderSamplingTimer = nullptr;
    return false;
  }
  return true;
}

unsigned long lastCommandTime = 0;
const unsigned long TIMEOUT = 500;
bool motorControlAvailable = false;
bool manualMotionActive = false;
bool manualDriveLocked = false;
bool stopRequested = false;
const char* stopReason = "idle";

// Web arayüzü
const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Control</title>
<style>
body {
  background: #202124;
  color: white;
  font-family: Arial;
  text-align: center;
  padding-top: 40px;
}
h2 { margin-bottom: 30px; }
button {
  width: 85px;
  height: 75px;
  margin: 5px;
  font-size: 25px;
  border-radius: 12px;
  border: none;
  background: #4285f4;
  color: white;
}
button:active { background: #174ea6; }
</style>
</head>
<body>

<h2>Robot Control</h2>

<div>
  <button data-key="w">W</button>
</div>
<div>
  <button data-key="a">A</button>
  <button data-key="s">S</button>
  <button data-key="d">D</button>
</div>

<p id="status">Ready</p>

<h3>Robot Logs</h3>
<button onclick="clearLogs()">Clear Logs</button>
<button onclick="downloadLogs()">Download TXT</button>
<pre id="logs" style="
  background:#111;
  color:#00ff88;
  padding:15px;
  margin:20px;
  text-align:left;
  height:400px;
  overflow-y:auto;
  border-radius:10px;
  white-space:pre-wrap;
"></pre>

<script>
let currentKey = null;
let timer = null;
let requestQueue = Promise.resolve();

function sendCommand(key, isNewPress = false) {
  requestQueue = requestQueue.then(() => {
    if (key !== 'x' && key !== currentKey) return;
    const url = '/move?dir=' + key + (isNewPress ? '&start=1' : '');
    return fetch(url).then(response => {
      if (!response.ok && currentKey === key) {
        document.getElementById('status').innerText =
          'Stopped: release the control and press it again';
      }
    });
  }).catch(() => {});
}

function startMove(key) {
  if (currentKey === key) return;

  currentKey = key;

  if (timer) clearInterval(timer);

  sendCommand(key, true);

  timer = setInterval(() => {
    if (currentKey === key) sendCommand(key);
  }, 150);

  document.getElementById('status').innerText =
    'Moving: ' + key.toUpperCase();
}

function stopMove() {
  if (currentKey === null) return;

  currentKey = null;

  if (timer) clearInterval(timer);
  timer = null;

  sendCommand('x');

  document.getElementById('status').innerText = 'Stopped';
}

// Klavye kontrolü
document.addEventListener('keydown', (e) => {
  const key = e.key.toLowerCase();

  if (['w', 'a', 's', 'd'].includes(key)) {
    e.preventDefault();
    startMove(key);
  }
});

document.addEventListener('keyup', (e) => {
  const key = e.key.toLowerCase();

  if (key === currentKey) stopMove();
});

// Tarayıcı odağı kaybolursa dur
window.addEventListener('blur', stopMove);

// Ekrandaki butonlar
document.querySelectorAll('button[data-key]').forEach(button => {
  const key = button.dataset.key;

  button.addEventListener('pointerdown', e => {
    e.preventDefault();
    startMove(key);
  });

  button.addEventListener('pointerup', stopMove);
  button.addEventListener('pointerleave', stopMove);
  button.addEventListener('pointercancel', stopMove);
});

const LOG_STORAGE_KEY = 'robot_logs';

// Bilgisayarda kayıtlı eski logları yükle
let savedLogs = localStorage.getItem(LOG_STORAGE_KEY) || '';

const logsElement = document.getElementById('logs');
logsElement.textContent = savedLogs;
logsElement.scrollTop = logsElement.scrollHeight;

// Yeni logları ESP32'den al
async function fetchLogs() {
  try {
    const response = await fetch('/logs');
    if (!response.ok) return;

    const newLogs = await response.text();

    if (newLogs.length > 0) {
      savedLogs += newLogs;

      localStorage.setItem(LOG_STORAGE_KEY, savedLogs);

      logsElement.textContent = savedLogs;
      logsElement.scrollTop = logsElement.scrollHeight;
    }
  } catch (error) {
    console.log('Log bağlantısı bekleniyor...');
  }
}

// Bilgisayardaki logları temizle
async function clearLogs() {
  savedLogs = '';

  localStorage.removeItem(LOG_STORAGE_KEY);
  logsElement.textContent = '';

  await fetch('/clear-logs');
}

// Logları TXT olarak indir
function downloadLogs() {
  const blob = new Blob([savedLogs], {
    type: 'text/plain;charset=utf-8'
  });

  const url = URL.createObjectURL(blob);
  const link = document.createElement('a');

  link.href = url;
  link.download = 'robot_logs.txt';
  link.click();

  URL.revokeObjectURL(url);
}

// Her 500 ms'de yeni kayıtları kontrol et
setInterval(fetchLogs, 500);

// Sayfa açılır açılmaz da kontrol et
fetchLogs();

</script>

</body>
</html>
)rawliteral";

// Motor fonksiyonları

bool setMotorOutputs(int leftIn1, int leftIn2, int rightIn1, int rightIn2) {
  const bool left1Ok = ledcWrite(IN1, leftIn1);
  const bool left2Ok = ledcWrite(IN2, leftIn2);
  const bool right1Ok = ledcWrite(IN3, rightIn1);
  const bool right2Ok = ledcWrite(IN4, rightIn2);
  return left1Ok && left2Ok && right1Ok && right2Ok;
}

bool forward() {
  return setMotorOutputs(0, LEFT_MOTOR_SPEED, 0, RIGHT_MOTOR_SPEED);
}

bool backward() {
  return setMotorOutputs(LEFT_MOTOR_SPEED, 0, RIGHT_MOTOR_SPEED, 0);
}

bool left() {
  return setMotorOutputs(LEFT_MOTOR_SPEED, 0, 0, RIGHT_MOTOR_SPEED);
}

bool right() {
  return setMotorOutputs(0, LEFT_MOTOR_SPEED, RIGHT_MOTOR_SPEED, 0);
}

bool stopMotors() {
  return setMotorOutputs(0, 0, 0, 0);
}

void haltManualDrive(const char* reason) {
  const bool outputsZeroed = stopMotors();
  motorControlAvailable = motorControlAvailable && outputsZeroed;
  manualMotionActive = false;
  stopReason = motorControlAvailable ? reason : "pwm_unavailable";
}

void checkManualTimeout() {
  if (manualMotionActive && millis() - lastCommandTime >= TIMEOUT) {
    haltManualDrive("command_timeout");
    manualDriveLocked = true;
    lastLoggedCommand = "";
    addLog("DUR: Yeni komut zamaninda gelmedi");
  }
}

void readEncoderCounts(unsigned long& leftCount, unsigned long& rightCount) {
  portENTER_CRITICAL(&encoderCountsMutex);
  leftCount = leftEncoderPulses;
  rightCount = rightEncoderPulses;
  portEXIT_CRITICAL(&encoderCountsMutex);
}

bool readMpuRegisters(uint8_t address, uint8_t firstRegister, uint8_t* bytes, size_t length) {
  Wire.beginTransmission(address);
  Wire.write(firstRegister);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, length, true) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    bytes[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool writeMpuRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readGyroZ(uint8_t address, int16_t& gyroZ) {
  uint8_t bytes[2];
  if (!readMpuRegisters(address, MPU6050_GYRO_ZOUT_H, bytes, sizeof(bytes))) {
    return false;
  }
  gyroZ = static_cast<int16_t>((static_cast<uint16_t>(bytes[0]) << 8) | bytes[1]);
  return true;
}

bool initializeMpu6050() {
  for (const uint8_t address : {0x68, 0x69}) {
    uint8_t deviceId = 0;
    if (readMpuRegisters(address, MPU6050_WHO_AM_I, &deviceId, 1) && deviceId == 0x68) {
      mpuAddress = address;
      break;
    }
  }
  if (mpuAddress == 0 ||
      !writeMpuRegister(mpuAddress, MPU6050_PWR_MGMT_1, 0x01) ||
      !writeMpuRegister(mpuAddress, MPU6050_CONFIG, 0x03) ||
      !writeMpuRegister(mpuAddress, MPU6050_GYRO_CONFIG, 0x00)) {
    return false;
  }

  Serial.println("MPU6050 kalibrasyonu: Robotu sabit tutun.");
  delay(100);
  constexpr int calibrationSamples = 100;
  int32_t total = 0;
  for (int i = 0; i < calibrationSamples; ++i) {
    int16_t gyroZ;
    if (!readGyroZ(mpuAddress, gyroZ)) {
      return false;
    }
    total += gyroZ;
    delay(10);
  }
  gyroBias = static_cast<float>(total) / calibrationSamples;
  return true;
}

void initializeSensors() {
  if (!Wire.begin(SENSOR_SDA_PIN, SENSOR_SCL_PIN, 100000)) {
    Serial.println("I2C baslatilamadi.");
    return;
  }
  Wire.setTimeOut(10);

  if (initializeMpu6050()) {
    Serial.printf("MPU6050 hazir (I2C 0x%02X).\n", static_cast<unsigned int>(mpuAddress));
  } else {
    mpuAddress = 0;
    Serial.println("MPU6050 bulunamadi veya kalibrasyon tamamlanamadi.");
  }

  tofReady = tof.begin(0x29, false, &Wire) && tof.startRangeContinuous(50);
  Serial.println(tofReady ? "VL53L0X hazir (I2C 0x29)." : "VL53L0X baslatilamadi.");
}

void updateYaw() {
  const uint32_t nowUs = micros();
  if (mpuAddress == 0 || nowUs - lastGyroPollUs < GYRO_SAMPLE_INTERVAL_US) {
    return;
  }
  lastGyroPollUs = nowUs;
  int16_t gyroZ;
  if (!readGyroZ(mpuAddress, gyroZ)) {
    yawSampleValid = false;
    return;
  }

  const uint32_t elapsedUs = nowUs - lastGyroSampleUs;
  if (yawSampleValid && elapsedUs <= GYRO_MAX_GAP_US) {
    const float rate = IMU_YAW_SIGN * (gyroZ - gyroBias) / GYRO_LSB_PER_DEG_PER_SEC;
    yawDeg += rate * (elapsedUs * 0.000001f);
    if (yawDeg >= 180.0f) {
      yawDeg -= 360.0f;
    } else if (yawDeg < -180.0f) {
      yawDeg += 360.0f;
    }
  }
  lastGyroSampleUs = nowUs;
  yawSampleValid = true;
}

void updateDistance() {
  const uint32_t nowMs = millis();
  if (!tofReady || nowMs - lastTofPollMs < TOF_POLL_INTERVAL_MS) {
    return;
  }
  lastTofPollMs = nowMs;
  if (!tof.isRangeComplete()) {
    return;
  }
  if (tof.Status != VL53L0X_ERROR_NONE) {
    rangeSampleValid = false;
    return;
  }
  const uint16_t reading = tof.readRangeResult();
  rangeSampleValid = reading > 0 && reading != UINT16_MAX && tof.readRangeStatus() == 0;
  if (rangeSampleValid) {
    distanceMm = reading;
    lastRangeSampleMs = nowMs;
  }
}

void handleApiStatus() {
  unsigned long leftCount;
  unsigned long rightCount;
  readEncoderCounts(leftCount, rightCount);

  // The motion state describes the outputs commanded by firmware.
  const char* motorState = "unavailable";
  if (motorControlAvailable) {
    motorState = manualMotionActive ? "moving" : "stopped";
  }
  char yawJson[16] = "null";
  if (yawSampleValid && micros() - lastGyroSampleUs <= GYRO_MAX_GAP_US) {
    std::snprintf(yawJson, sizeof(yawJson), "%.2f", static_cast<double>(yawDeg));
  }
  char distanceJson[8] = "null";
  if (rangeSampleValid && millis() - lastRangeSampleMs <= TOF_STALE_MS) {
    std::snprintf(distanceJson, sizeof(distanceJson), "%u", static_cast<unsigned int>(distanceMm));
  }

  char body[320];
  std::snprintf(body, sizeof(body),
                "{\"mode\":\"manual\",\"hardware_ready\":%s,"
                "\"stop_requested\":%s,\"uptime_ms\":%lu,"
                "\"left_ticks\":%lu,\"right_ticks\":%lu,"
                "\"yaw_deg\":%s,\"distance_mm\":%s,\"servo_angle_deg\":null,"
                "\"motor_state\":\"%s\",\"stop_reason\":\"%s\"}",
                motorControlAvailable ? "true" : "false",
                stopRequested ? "true" : "false",
                millis(), leftCount, rightCount, yawJson, distanceJson, motorState, stopReason);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", body);
}

void handleApiStop() {
  stopRequested = true;
  manualDriveLocked = true;
  lastLoggedCommand = "";
  haltManualDrive("api_stop");
  if (!motorControlAvailable) {
    server.send(503, "application/json",
                "{\"acknowledged\":true,\"motor_control_available\":false,"
                "\"error\":\"pwm_unavailable\"}");
    return;
  }
  addLog("DUR: Masaustu uygulamasi");
  server.send(200, "application/json",
              "{\"acknowledged\":true,\"motor_control_available\":true}");
}

// Gelen Wi-Fi komutunu işle
void handleMove() {
  if (!server.hasArg("dir")) {
    server.send(400, "text/plain", "Missing direction");
    return;
  }

  String command = server.arg("dir");
  command.toLowerCase();

  if (command == "x") {
    haltManualDrive("manual_stop");
    lastLoggedCommand = "";
    server.send(motorControlAvailable ? 200 : 503, "text/plain",
                motorControlAvailable ? "OK" : "Motor control unavailable");
    return;
  }
  if (command != "w" && command != "s" && command != "a" && command != "d") {
    haltManualDrive("invalid_command");
    server.send(400, "text/plain", "Invalid direction");
    return;
  }
  if (!motorControlAvailable) {
    server.send(503, "text/plain", "Motor control unavailable");
    return;
  }
  // Periodic repeats must not resume motion after a stop or command timeout.
  if (manualDriveLocked && server.arg("start") != "1") {
    server.send(409, "text/plain", "A new manual press is required");
    return;
  }
  bool driveOk;
  if (command == "w") {
    driveOk = forward();
  } else if (command == "s") {
    driveOk = backward();
  } else if (command == "a") {
    driveOk = left();
  } else {
    driveOk = right();
  }
  if (!driveOk) {
    motorControlAvailable = false;
    haltManualDrive("pwm_unavailable");
    server.send(503, "text/plain", "Motor control unavailable");
    return;
  }

  lastCommandTime = millis();
  manualMotionActive = true;
  manualDriveLocked = false;
  stopRequested = false;
  stopReason = "none";
  if (command != lastLoggedCommand) {
    String logCommand = command;
    logCommand.toUpperCase();

    addLog("Komut: " + logCommand);
    lastLoggedCommand = command;
  }

  server.send(200, "text/plain", "OK");
}

void setup() {
  Serial.begin(921600);

  for (int pin : {IN1, IN2, IN3, IN4}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  const bool motor1Ready = ledcAttach(IN1, PWM_FREQ, PWM_RESOLUTION);
  const bool motor2Ready = ledcAttach(IN2, PWM_FREQ, PWM_RESOLUTION);
  const bool motor3Ready = ledcAttach(IN3, PWM_FREQ, PWM_RESOLUTION);
  const bool motor4Ready = ledcAttach(IN4, PWM_FREQ, PWM_RESOLUTION);
  motorControlAvailable = motor1Ready && motor2Ready && motor3Ready && motor4Ready;
  haltManualDrive("idle");

  lastEncoderLogTime = millis();
  addLog(initializeEncoderSampling() ? "Encoder filtresi hazir" : "Encoder filtresi baslatilamadi");

  initializeSensors();

  WiFi.softAP(ssid, password);

  ArduinoOTA.setHostname("RobotESP32");
  ArduinoOTA.setPassword("robotota123");

  ArduinoOTA.begin();

  addLog("Robot baslatildi");
  addLog("Wi-Fi hazir: RobotESP32");
  addLog("Sol motor hizi: " + String(LEFT_MOTOR_SPEED));
  addLog("Sag motor hizi: " + String(RIGHT_MOTOR_SPEED));

  Serial.println("Wi-Fi hazir!");
  Serial.print("IP adresi: ");
  Serial.println(WiFi.softAPIP());

  server.on("/", []() {
    server.send_P(200, "text/html", webpage);
  });

  server.on("/move", handleMove);
  server.on("/api/v1/status", HTTP_GET, handleApiStatus);
  server.on("/api/v1/stop", HTTP_POST, handleApiStop);

  server.on("/logs", []() {
    String logs = pendingLogs;
    pendingLogs = "";
    server.send(200, "text/plain", logs);
  });

  server.on("/clear-logs", []() {
    pendingLogs = "";
    server.send(200, "text/plain", "OK");
  });

  server.begin();

  lastCommandTime = millis();

  Serial.println("Robot kontrolu hazir!");
}

void loop() {
  checkManualTimeout();
  ArduinoOTA.handle();
  checkManualTimeout();
  server.handleClient();
  checkManualTimeout();
  updateYaw();
  checkManualTimeout();
  updateDistance();
  checkManualTimeout();

  if (millis() - lastEncoderLogTime >= 1000) {
    unsigned long leftCount;
    unsigned long rightCount;

    readEncoderCounts(leftCount, rightCount);

    unsigned long leftDelta = leftCount - previousLeftPulses;
    unsigned long rightDelta = rightCount - previousRightPulses;

    addLog(
      "Encoder | Sol: " + String(leftDelta) +
      " darbe/s | Sag: " + String(rightDelta) + " darbe/s"
    );

    previousLeftPulses = leftCount;
    previousRightPulses = rightCount;

    lastEncoderLogTime = millis();
  }
}
