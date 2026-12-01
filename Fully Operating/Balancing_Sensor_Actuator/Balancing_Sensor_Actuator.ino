/*
 * ESP32-WROVER #2 : ROBOT BALANCING + event reporter + cek perangkat I2C + LCD + servo + VL53L1X
 *
 *  - Core 1 (loop)  : kontrol balancing (IMU -> PID -> stepper), UART dari/ke #1, servo.
 *  - Core 0 (uiTask): LCD, pemindaian I2C, VL53L1X, logging. Tidak mengganggu kontrol balancing.
 *  - Bus I2C dibagi lewat mutex (IMU, PCF8574, VL53L1X). Saat BALANCING, pemindaian penuh dihentikan.
 *  - #1 menyiarkan WiFi + captive portal (live cam + semua kontrol robot). Perintah dari portal
 *    diteruskan #1 ke sini lewat UART, dan telemetri/parameter dikirim balik ke #1.
 *
 * Protokol UART (baris teks):
 *   dari #1 : E|status|teks  H|...  S|pan|tilt  B|CAL  B|MODE|n  B|DRV|d  B|SET|key|val  B|SAVE  B|RESET  B|REQ
 *   ke #1   : T|state|pitch|pos_cm|cal|mode|imu   P|key=val,key=val,...
 *
 * UART (silang): #2 RX = GPIO 5 <- #1 TX = GPIO 32 ; #2 TX = GPIO 19 -> #1 RX = GPIO 33 ; GND bersama.
 * Library: LovyanGFX, VL53L1X (Pololu), FastIMU, FastAccelStepper.
 *
 * PIN STEPPER (dari kode balancing lama): STEP1=4, DIR1=2, STEP2=13, DIR2=12. EN DRV8825 lewat PCF8574 P0
 * (aktif LOW): driver baru dinyalakan saat BALANCING aktif dan dimatikan di semua kondisi lain.
 * LED bawaan tidak dipakai lagi (GPIO 2 = DIR1); status robot tampil di LCD dan portal.
 */

#include <Wire.h>
#include <LovyanGFX.hpp>
#include <VL53L1X.h>
#include <Preferences.h>
#include <stdarg.h>
#include "FastIMU.h"
#include "FastAccelStepper.h"

// Tipe ini HARUS dideklarasikan sebelum fungsi mana pun, karena Arduino membuat prototipe fungsi otomatis di atas file
enum RobotState { ST_IDLE, ST_CALIBRATING, ST_WAIT_STAND, ST_BALANCING, ST_FALLEN };

// ===================== PIN & PENGATURAN TETAP =====================
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_SDA2 = 25, PIN_SCL2 = 26;            // bus I2C kedua: VL53L1X + PCF8574
const uint32_t I2C2_CLOCK = 400000;                // turunkan ke 100000 jika PCF8574 tidak stabil
const uint8_t PCF_ADDR = 0x20;                      // P0 = EN DRV8825, P1 = LCD CS, P2 = SD CS, P3 = LCD RESET
const int PCF_BIT_DRV_EN = 0, PCF_BIT_LCD_CS = 1, PCF_BIT_SD_CS = 2, PCF_BIT_LCD_RST = 3;

const int STEP1_PIN = 4, DIR1_PIN = 2, STEP2_PIN = 13, DIR2_PIN = 12;
const bool INVERT_MOTOR_1 = false;
const bool INVERT_MOTOR_2 = false;

const int UART_RX = 5, UART_TX = 19;
const uint32_t PEER_TIMEOUT_MS = 4000;              // #1 dianggap hilang jika tidak ada data selama ini

// Servo SG90 (pan/tilt untuk sensor jarak)
const int  SERVO_PAN_PIN = 14, SERVO_TILT_PIN = 32;
const bool SERVO_PAN_INVERT = true, SERVO_TILT_INVERT = true;
const int  SERVO_PAN_MIN = 0, SERVO_PAN_MAX = 180;
const int  SERVO_TILT_MIN = 15, SERVO_TILT_MAX = 110;
const int  SERVO_US_MIN = 500, SERVO_US_MAX = 2400;
const float SERVO_SPEED_DPS = 300.0f;

// Balancing
const uint32_t CALIBRATION_MS   = 3000;
const float    CALIB_MOTION_DPS = 100.0f;
const uint32_t FALL_TIME_MS     = 100;              // miring >= batas jatuh selama ini -> jatuh
const float    START_MAX_RATE   = 40.0f;            // laju sudut maksimal saat start (deg/s)
const uint32_t STAND_HOLD_MS    = 300;
const uint32_t FALLEN_HOLD_MS   = 1500;
const uint32_t STEPPER_ACCEL    = 200000;
const float    MIN_SPEED_HZ     = 15.0f;
const float    HOLD_RELEASE_SPEED = 150.0f;         // di atas kecepatan ini titik acuan posisi ikut bergerak
const float    STEPS_PER_M      = 5093.0f;          // 1600 step/putaran, roda 10 cm
// Putar di tempat
const float TURN_SPEED_HZ = 1200.0f;   // selisih kecepatan roda saat berputar (step/s)
const float TURN_ACCEL_HZ = 6000.0f;   // kenaikan/penurunan selisih (step/s per detik)
const bool  TURN_INVERT   = false;     // ubah ke true jika tombol Kanan malah berputar ke kiri
// Offset otomatis (belajar sudut seimbang saat diam)
const bool  AUTO_OFFSET_ON  = false;
const float AUTO_OFFSET_TAU = 10.0f;    // konstanta waktu belajar (detik); makin besar makin pelan
const float AUTO_OFFSET_MAX = 5.0f;     // batas offset hasil belajar (derajat)
const uint32_t AUTO_OFFSET_DELAY_MS = 3000;   // tunggu setelah mulai balancing
// Hitungan putaran roda dari pulsa step
const bool  USE_STEP_COUNT = true;      // false = pakai integrasi speedCmd seperti sebelumnya
const float STEPS_PER_REV  = 1600.0f;   // step per putaran roda
// Cascaded PID: posisi -> kecepatan -> sudut -> percepatan
const bool  CASCADE_ON   = true;       // false = kembali ke penahan posisi lama (KV + KX)
const float CASC_I_MAX   = 3.0f;       // batas kontribusi integral (derajat)
const float CASC_VSLEW   = 4000.0f;    // kecepatan naik/turun vDes (step/s per detik)

// ===================== LCD (LovyanGFX) =====================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9488 _panel;
  lgfx::Bus_SPI _bus;
public:
  LGFX() {
    {
      auto c = _bus.config();
      c.spi_host = SPI3_HOST;
      c.spi_mode = 0;
      c.freq_write = 40000000;
      c.pin_sclk = 18;
      c.pin_mosi = 23;
      c.pin_miso = -1;
      c.pin_dc = 33;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    {
      auto c = _panel.config();
      c.pin_cs = -1;             // CS lewat PCF8574
      c.pin_rst = -1;            // RESET lewat PCF8574
      c.panel_width = 320;
      c.panel_height = 480;
      c.readable = false;
      c.rgb_order = false;
      c.invert = false;
      _panel.config(c);
    }
    setPanel(&_panel);
  }
};
LGFX tft;

// ===================== PARAMETER BALANCING (bisa diubah dari portal) =====================
volatile float gKP        = 2000.0f;   // step/s^2 per derajat
volatile float gKD        = 250.0f;    // step/s^2 per (deg/s)
volatile float gKV        = 0.0008f;   // derajat per (step/s)
volatile float gKX        = 0.0002f;   // derajat per step (penahan posisi, 0 = mati)
volatile float gLoop      = 5000.0f;   // periode loop (mikrodetik)
volatile float gAlpha     = 0.999f;    // filter komplementer
volatile float gRateLPF   = 0.3f;      // low-pass gyro untuk suku D
volatile float gOffset    = 0.0f;      // offset sudut seimbang (deg)
volatile float gMaxTarget = 3.0f;      // batas sudut target loop kecepatan (deg)
volatile float gMaxSpeed  = 8000.0f;   // kecepatan maks (step/s)
volatile float gStartWin  = 3.0f;      // batas pitch +/- untuk mulai balancing (deg)
volatile float gFall      = 30.0f;     // batas miring jatuh (deg)
volatile float gWalkLean  = 3.5f;      // sudut condong tambahan saat maju/mundur (deg)
volatile float gWalkSpd   = 3000.0f;   // batas kecepatan saat berjalan (step/s)
volatile float gKPos      = 0.15f;     // (step/s) per step posisi
volatile float gKI        = 0.0004f;   // derajat per (step/s) per detik
volatile float gVMax      = 1200.0f;   // batas vDes dari penahan posisi (step/s)
float vDesF = 0.0f;                    // kecepatan yang diinginkan (setelah slew)
float iAng  = 0.0f;                    // suku integral lapisan kecepatan (derajat)

struct Param {
  const char*     key;
  volatile float* ptr;
  float           defv, minv, maxv;
};

Param params[] = {
  {"kp",       &gKP,        2000.0f,  0.0f,    6000.0f},
  {"kd",       &gKD,        250.0f,   0.0f,    400.0f},
  {"kv",       &gKV,        0.0008f,  0.0f,    0.002f},
  {"kx",       &gKX,        0.0002f,  0.0f,    0.001f},
  {"loop",     &gLoop,      5000.0f,  2000.0f, 10000.0f},
  {"alpha",    &gAlpha,     0.999f,   0.90f,   0.999f},
  {"ratelpf",  &gRateLPF,   0.3f,     0.0f,    0.9f},
  {"offset",   &gOffset,    0.0f,     -5.0f,   5.0f},
  {"maxtgt",   &gMaxTarget, 3.0f,     0.0f,    10.0f},
  {"maxspd",   &gMaxSpeed,  8000.0f,  1000.0f, 15000.0f},
  {"startwin", &gStartWin,  3.0f,     1.0f,    15.0f},
  {"fall",     &gFall,      30.0f,    15.0f,   60.0f},
  {"walklean", &gWalkLean,  3.5f,     0.0f,    5.0f},
  {"walkspd",  &gWalkSpd,   3000.0f,  0.0f,    8000.0f},
  {"kpos",     &gKPos,      0.15f,    0.0f,    1.0f},
  {"ki",       &gKI,        0.0004f,  0.0f,    0.003f},
  {"vmax",     &gVMax,      1200.0f,  0.0f,    4000.0f},
};
const int NUM_PARAMS = sizeof(params) / sizeof(params[0]);
Preferences prefs;

// ===================== STATUS #1 (untuk LCD) =====================
const char* statusName(int s) {
  switch (s) {
    case 0:  return "BOOTING BOARD #1";
    case 1:  return "WAITING CONNECTION";
    case 2:  return "CONNECTING";
    case 3:  return "BROADCASTING CAMERA";
    case 4:  return "CONNECTION LOST";
    case 5:  return "CAMERA ERROR";
    case 10: return "WAITING BOARD #1";
    case 11: return "BOARD #1 LOST";
  }
  return "UNKNOWN";
}

uint16_t statusColor(int s) {
  switch (s) {
    case 3:  return TFT_GREEN;
    case 1: case 0: case 10: return TFT_YELLOW;
    case 2:  return TFT_CYAN;
    default: return TFT_RED;
  }
}

// ===================== VARIABEL GLOBAL =====================
// --- I2C mutex ---
SemaphoreHandle_t i2cMux;
struct I2CGuard {
  I2CGuard()  { xSemaphoreTake(i2cMux, portMAX_DELAY); }
  ~I2CGuard() { xSemaphoreGive(i2cMux); }
};

// ===== Prioritas bus I2C: MPU6050 mutlak, VL53L1X kedua, sisanya terakhir =====
const bool LIDAR_CFG_WAIT_NOT_BALANCING = true;   // konfigurasi sensor lidar ditunda selama BALANCING
volatile uint32_t imuLastUs = 0;                  // akhir pembacaan IMU terakhir (micros)
volatile uint32_t imuPeriodUs = 5000;             // periode loop IMU (micros)
volatile uint32_t imuMaxUs = 0;                   // pembacaan IMU terlama sejak laporan terakhir (termasuk menunggu bus)

// Untuk task prioritas rendah: tunggu celah di antara dua pembacaan IMU, baru ambil bus.
struct I2CLowGuard {
  I2CLowGuard(uint32_t needUs = 1500) {
    uint32_t t0 = millis();
    for (;;) {
      uint32_t since = micros() - imuLastUs;
      bool imuIdle = since > 100000UL;                                      // IMU tidak sedang dibaca
      bool room = since + needUs + 800 < imuPeriodUs;                       // cukup waktu sebelum IMU berikutnya
      if (imuIdle || room) break;
      if (millis() - t0 > 20) break;                                        // jangan kelaparan: maksimal tunggu 20 ms
      vTaskDelay(1);
    }
    xSemaphoreTake(i2cMux, portMAX_DELAY);
  }
  ~I2CLowGuard() { xSemaphoreGive(i2cMux); }
};
// Bus I2C kedua (Wire1): VL53L1X dan PCF8574. Tidak berebut dengan IMU.
SemaphoreHandle_t i2c2Mux;
struct I2C2Guard {
  I2C2Guard()  { xSemaphoreTake(i2c2Mux, portMAX_DELAY); }
  ~I2C2Guard() { xSemaphoreGive(i2c2Mux); }
};

// --- UART ---
HardwareSerial &Link = Serial2;
char rxLine[200];
int  rxIdx = 0;
bool peerEver = false, peerOnline = false;
uint32_t lastPeerMs = 0;
int  peerStatus = 10;
int  peerClients = 0, peerStreams = 0, peerHeapKB = 0, peerCamOk = 0;
unsigned peerFps = 0;

// --- I2C / perangkat ---
bool present[128] = {};
bool scanned = false;
volatile bool mpuOn = false, pcfOn = false, vlOn = false;
uint8_t unknownAddr[4];
int  unknownCount = 0;
uint8_t pcfShadow = 0xFF;

// --- VL53L1X ---
VL53L1X vl53;
volatile bool vlOk = false;
volatile int  distMm = -1;
uint32_t lastVlMs = 0;
bool vlInitFailLogged = false;

// --- LCD ---
volatile bool lcdOk = false;
volatile bool dirtyStatus = true, dirtyLog = true, dirtyDev = true;
int  shownStatus = -1;
uint32_t lastDevDraw = 0;

// --- Log ---
const int LOG_LINES = 6;
char logBuf[LOG_LINES][48];
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

// --- IMU & motor ---
MPU6050 IMU;
calData calib = {0};
AccelData accelData;
GyroData  gyroData;
uint8_t imuAddr = 0x68;
volatile bool imuOk = false;
bool imuInitFailLogged = false;
bool motorsOk = false;
// DIAGNOSTIK IMU (hanya mencatat, tidak memengaruhi balancing)
volatile uint32_t dbgTotal = 0, dbgBad = 0, dbgSpike = 0;
volatile float dbgRaw[6] = {0, 0, 0, 0, 0, 0};   // ax ay az gx gy gz dari sampel mencurigakan terakhir
// Penjaga sampel IMU: sampel rusak diganti sampel valid terakhir
volatile uint32_t imuRejected = 0;
AccelData lastGoodAcc;
GyroData  lastGoodGyro;
bool      haveGoodImu = false;
float     lastGoodAccAngle = 0.0f;

FastAccelStepperEngine engine;
FastAccelStepper *stepper1 = NULL;
FastAccelStepper *stepper2 = NULL;

volatile RobotState state = ST_IDLE;
const char* ROBOT_NAMES[] = {"IDLE", "CALIBRATING", "WAIT STAND", "BALANCING", "FALLEN"};

volatile bool reqCalibrate = false;
volatile bool modeOn       = false;
volatile bool calibrated   = false;
volatile int  driveCmd     = 0;       // +1 maju, -1 mundur, 0 berhenti
volatile uint32_t driveStamp = 0;
volatile int  turnCmd      = 0;       // +1 putar kanan, -1 putar kiri, 0 berhenti
volatile uint32_t turnStamp = 0;
float turnNow = 0.0f;                 // selisih kecepatan roda saat ini (step/s)
float holdF = 0.0f;                   // rata-rata suku penahan (untuk belajar offset)
uint32_t balanceStartMs = 0;
int32_t wheelBase1 = 0, wheelBase2 = 0;   // posisi step roda saat balancing dimulai

volatile float angle = 0.0f;          // pitch (deg), + = condong depan
volatile float rate  = 0.0f;          // laju pitch (deg/s)
float accAngle  = 0.0f;
float gyroBiasX = 0.0f;
float speedCmd  = 0.0f;
float posSteps  = 0.0f;
float posRef    = 0.0f;
float rateF     = 0.0f;
volatile float posErr = 0.0f;

double   calGyroSum = 0, calAccSum = 0;
uint32_t calCount = 0, calStartMs = 0;
uint32_t lastLoopUs = 0;
uint32_t standStartMs = 0, fallStartMs = 0, fallenEnterMs = 0;
bool     standTiming = false, fallTiming = false;
uint32_t lastTelem = 0, lastParamsTx = 0;

// ===================== LIDAR180 (2 servo + VL53L1X) =====================
const int LIDAR_IDLE = 0, LIDAR_RADAR = 1, LIDAR_MANUAL = 2;
const char* LIDAR_NAMES[] = {"IDLE", "RADAR", "MANUAL"};

const int      LIDAR_IDLE_PAN = 90, LIDAR_IDLE_TILT = 30;   // posisi awal / MODE IDLE
const int      RADAR_TILT = 90;                             // tilt saat radar
const int      RADAR_PAN_MIN = 0, RADAR_PAN_MAX = 180;      // ujung sapuan (persempit jika servo bergetar di ujung)
const uint32_t RADAR_PREP_MS  = 500;                        // jeda setelah tilt sebelum mulai menyapu
const uint32_t RADAR_SWEEP_MS = 800;                        // waktu satu arah (0->180 atau 180->0)
const uint32_t RADAR_LAG_MS   = 40;                         // kompensasi servo tertinggal; atur sampai sapuan maju dan mundur sejajar
const int      RADAR_ROI_DEFAULT = 4, MANUAL_ROI_DEFAULT = 16;
const int      RADAR_MAX_MM = 500;                          // titik radar lebih jauh dari ini dianggap tanpa pantulan

// Pengaturan sensor
const bool     RADAR_USE_MEDIUM = false;                    // false = Short (maks sekitar 1,3 m, cepat); true = Medium (lebih jauh, butuh budget >= 33 ms)
const uint32_t RADAR_BUDGET_US  = 20000, RADAR_PERIOD_MS = 20;    // sekitar 50 Hz
const uint32_t NORMAL_BUDGET_US = 50000, NORMAL_PERIOD_MS = 50;   // MANUAL: sekitar 20 Hz, mode Long

volatile int      lidarMode = LIDAR_IDLE;
volatile int      lidarRoi  = MANUAL_ROI_DEFAULT;
volatile bool     radarSweeping = false;
volatile uint32_t radarT0 = 0;            // waktu mulai sapuan (ms)
volatile uint32_t vlCfgReq = 1;           // dinaikkan tiap ada permintaan konfigurasi sensor
uint32_t          vlCfgDone = 0;
volatile bool     vlRanging = false;
volatile uint32_t vlCount = 0, vlHz = 0;
uint32_t          lastLidTx = 0;

// Ring buffer titik radar (core 0 menulis, core 1 mengirim ke #1)
const int RAD_N = 128;
struct RadPt { int16_t a; int16_t d; };
RadPt radBuf[RAD_N];
uint32_t radHead = 0, radTail = 0;

// --- Servo ---
int   panTarget = LIDAR_IDLE_PAN, tiltTarget = LIDAR_IDLE_TILT;
float panNow = LIDAR_IDLE_PAN, tiltNow = LIDAR_IDLE_TILT;
uint32_t lastServoStep = 0, lastServoCmd = 0;
bool servoLogPending = false;

// ===================== LOG =====================
struct LogMsg { uint32_t t; char msg[80]; };
QueueHandle_t logQ = NULL;

void addLog(const char *fmt, ...) {        // aman dipanggil dari core mana pun, tidak memblokir
  LogMsg m;
  m.t = millis();
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(m.msg, sizeof(m.msg), fmt, ap);
  va_end(ap);
  if (logQ) xQueueSend(logQ, &m, 0);       // antrean penuh: pesan dibuang, tidak menunggu
}

void logProcess(uint32_t t, const char *msg) {   // dijalankan core 1
  uint32_t s = t / 1000;
  char line[48];
  snprintf(line, sizeof(line), "[%02u:%02u] %.32s", (unsigned)((s / 60) % 100), (unsigned)(s % 60), msg);
  Serial.printf("[%02u:%02u:%02u.%03u] EVENT  %s\n",
                (unsigned)(s / 3600 % 100), (unsigned)(s / 60 % 60), (unsigned)(s % 60), (unsigned)(t % 1000), msg);

  portENTER_CRITICAL(&logMux);
  for (int i = 0; i < LOG_LINES - 1; i++) memcpy(logBuf[i], logBuf[i + 1], sizeof(logBuf[i]));
  strncpy(logBuf[LOG_LINES - 1], line, sizeof(logBuf[0]) - 1);
  logBuf[LOG_LINES - 1][sizeof(logBuf[0]) - 1] = 0;
  dirtyLog = true;
  portEXIT_CRITICAL(&logMux);
}

void logDrain() {                          // dipanggil dari loop() core 1
  if (!logQ) return;
  LogMsg m;
  while (xQueueReceive(logQ, &m, 0) == pdTRUE) logProcess(m.t, m.msg);
}

// ===================== I2C HELPER =====================
bool probe(uint8_t a) {
  if (a == 0x68 || a == 0x69) {
    I2CGuard g;
    Wire.beginTransmission(a);
    return Wire.endTransmission() == 0;
  }
  I2C2Guard g;
  Wire1.beginTransmission(a);
  return Wire1.endTransmission() == 0;
}

bool readReg8(uint8_t addr, uint8_t reg, uint8_t &out) {
  I2CGuard g;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  out = Wire.read();
  return true;
}

// Ubah satu bit PCF8574 (read-modify-write di dalam mutex)
bool pcfSet(int bit, int level) {
  I2C2Guard g;
  if (level) pcfShadow |= (1 << bit);
  else       pcfShadow &= ~(1 << bit);
  Wire1.beginTransmission(PCF_ADDR);
  Wire1.write(pcfShadow);
  return Wire1.endTransmission() == 0;
}

volatile int  drvWant  = 0;                     // 1 = driver harus menyala
volatile bool drvDirty = false;

void driverEnable(bool en) {                    // dipanggil dari core 0: hanya menandai, tidak menyentuh bus
  drvWant = en ? 1 : 0;
  drvDirty = true;
}

void driverSync() {                             // dipanggil dari loop() core 1: menulis ke PCF8574 (EN aktif LOW)
  static uint32_t retryAt = 0;
  if (!drvDirty) return;
  if ((int32_t)(millis() - retryAt) < 0) return;
  drvDirty = false;
  int want = drvWant;
  if (!pcfSet(PCF_BIT_DRV_EN, want ? 0 : 1)) { drvDirty = true; retryAt = millis() + 20; }
}

const char* nameOf(uint8_t a) {
  if (a == 0x68 || a == 0x69) return "MPU6050";
  if (a >= 0x20 && a <= 0x27) return (a == 0x20) ? "PCF8574" : "I/O EXP";
  if (a == 0x29) return "VL53L1X";
  if (a >= 0x38 && a <= 0x3F) return "PCF8574A";
  if (a == 0x3C || a == 0x3D) return "OLED";
  if (a == 0x76 || a == 0x77) return "BME280";
  return "UNKNOWN";
}

// ===================== PARAMETER (simpan/baca) =====================
void loadParams() {
  prefs.begin("balance", true);
  for (int i = 0; i < NUM_PARAMS; i++) {
    float v = prefs.getFloat(params[i].key, params[i].defv);
    *params[i].ptr = constrain(v, params[i].minv, params[i].maxv);
  }
  prefs.end();
}

void saveParams() {
  prefs.begin("balance", false);
  for (int i = 0; i < NUM_PARAMS; i++) prefs.putFloat(params[i].key, *params[i].ptr);
  prefs.end();
}

void resetParams() {
  for (int i = 0; i < NUM_PARAMS; i++) *params[i].ptr = params[i].defv;
  prefs.begin("balance", false);
  prefs.clear();
  prefs.end();
}

void setParam(const char *key, float v) {
  for (int i = 0; i < NUM_PARAMS; i++) {
    if (!strcmp(key, params[i].key)) {
      *params[i].ptr = constrain(v, params[i].minv, params[i].maxv);
      return;
    }
  }
}

// ===================== KIRIM KE #1 =====================
void sendParams() {
  char buf[420];
  int n = snprintf(buf, sizeof(buf), "P|");
  for (int i = 0; i < NUM_PARAMS && n < (int)sizeof(buf) - 30; i++)
    n += snprintf(buf + n, sizeof(buf) - n, "%s%s=%.6f", i ? "," : "", params[i].key, (float)*params[i].ptr);
  Link.println(buf);
}

void sendTelemetry() {
  Link.printf("T|%d|%.2f|%.1f|%d|%d|%d\n", (int)state, (float)(angle - gOffset), (float)(posErr / STEPS_PER_M * 100.0f),
              calibrated ? 1 : 0, modeOn ? 1 : 0, imuOk ? 1 : 0);
}

// ===================== SERVO =====================
void servoWriteDeg(int pin, float deg, bool inv) {
  if (inv) deg = 180.0f - deg;
  deg = constrain(deg, 0.0f, 180.0f);
  float us = SERVO_US_MIN + (SERVO_US_MAX - SERVO_US_MIN) * deg / 180.0f;
  ledcWrite(pin, (uint32_t)(us * 16384.0f / 20000.0f));   // 50 Hz, 14 bit
}

void servoBegin() {
  ledcAttach(SERVO_PAN_PIN, 50, 14);
  ledcAttach(SERVO_TILT_PIN, 50, 14);
  servoWriteDeg(SERVO_PAN_PIN, panNow, SERVO_PAN_INVERT);
  servoWriteDeg(SERVO_TILT_PIN, tiltNow, SERVO_TILT_INVERT);
}

void setServoTargets(int p, int t) {
  p = constrain(p, SERVO_PAN_MIN, SERVO_PAN_MAX);
  t = constrain(t, SERVO_TILT_MIN, SERVO_TILT_MAX);
  if (p == panTarget && t == tiltTarget) return;
  panTarget = p;
  tiltTarget = t;
  lastServoCmd = millis();
  servoLogPending = true;
  dirtyDev = true;
}

void servoUpdate() {
  uint32_t now = millis();
  if (now - lastServoStep >= 20) {
    uint32_t dt = now - lastServoStep;
    if (dt > 100) dt = 100;
    float step = SERVO_SPEED_DPS * dt / 1000.0f;
    lastServoStep = now;
    if (radarSweeping) {
      // MODE RADAR: pan mengikuti gelombang segitiga berbasis waktu (melewati pembatas kecepatan servo)
      panNow = radarPanAt(now);
      panTarget = (int)(panNow + 0.5f);
      servoWriteDeg(SERVO_PAN_PIN, panNow, SERVO_PAN_INVERT);
    } else if (panNow != panTarget) {
      float d = panTarget - panNow;
      panNow = (fabsf(d) <= step) ? (float)panTarget : panNow + (d > 0 ? step : -step);
      servoWriteDeg(SERVO_PAN_PIN, panNow, SERVO_PAN_INVERT);
    }
    if (tiltNow != tiltTarget) {
      float d = tiltTarget - tiltNow;
      tiltNow = (fabsf(d) <= step) ? (float)tiltTarget : tiltNow + (d > 0 ? step : -step);
      servoWriteDeg(SERVO_TILT_PIN, tiltNow, SERVO_TILT_INVERT);
    }
  }
  if (servoLogPending && now - lastServoCmd > 600) {
    servoLogPending = false;
    addLog("servo pan %d tilt %d", panTarget, tiltTarget);
  }
}

// ===================== MOTOR =====================
void setWheel(FastAccelStepper *s, float v) {
  if (!s) return;
  float a = fabsf(v);
  if (a < MIN_SPEED_HZ) { s->stopMove(); return; }
  s->setSpeedInHz((uint32_t)a);
  s->applySpeedAcceleration();
  if (v > 0) s->runForward();
  else       s->runBackward();
}

void driveMotors(float v, float t) {   // v > 0 = robot maju, t = selisih putar
  setWheel(stepper1, (INVERT_MOTOR_1 ? -1.0f : 1.0f) * (v + t));
  setWheel(stepper2, (INVERT_MOTOR_2 ? -1.0f : 1.0f) * (v - t));
}

void stopMotorsNow() {
  if (stepper1) stepper1->forceStop();
  if (stepper2) stepper2->forceStop();
}

// Posisi maju rata-rata kedua roda (step) sejak titik nol; selisih putar saling meniadakan
float wheelForwardSteps() {
  if (!stepper1 || !stepper2) return 0.0f;
  float p1 = (float)(stepper1->getCurrentPosition() - wheelBase1) * (INVERT_MOTOR_1 ? -1.0f : 1.0f);
  float p2 = (float)(stepper2->getCurrentPosition() - wheelBase2) * (INVERT_MOTOR_2 ? -1.0f : 1.0f);
  return 0.5f * (p1 + p2);
}

void wheelZero() {
  if (stepper1) wheelBase1 = stepper1->getCurrentPosition();
  if (stepper2) wheelBase2 = stepper2->getCurrentPosition();
} 

// ===================== IMU =====================
bool imuInit(uint8_t addr) {
  I2CGuard g;
  if (IMU.init(calib, addr) != 0) return false;
  IMU.setGyroRange(500);
  IMU.setAccelRange(2);
  IMU.update();
  IMU.getAccel(&accelData);
  angle = atan2f(-accelData.accelY, accelData.accelZ) * 180.0f / PI;
  return true;
}

void readIMU(float dt) {
  uint32_t imuT0 = micros();
  {
    I2CGuard g;
    IMU.update();
    IMU.getAccel(&accelData);
    IMU.getGyro(&gyroData);
  }
  imuLastUs = micros();
  imuPeriodUs = (uint32_t)gLoop;
  { uint32_t w = imuLastUs - imuT0; if (w > imuMaxUs) imuMaxUs = w; }
  // DIAGNOSTIK: hanya mencatat, tidak mengubah perhitungan
  dbgTotal = dbgTotal + 1;
  bool dbgZero  = (accelData.accelY == 0.0f) || (accelData.accelZ == 0.0f);
  bool dbgBurst = fabsf(gyroData.gyroX - gyroBiasX) > 100.0f;
  if (dbgZero || dbgBurst) {
    if (dbgZero) dbgBad = dbgBad + 1; else dbgSpike = dbgSpike + 1;
    dbgRaw[0] = accelData.accelX; dbgRaw[1] = accelData.accelY; dbgRaw[2] = accelData.accelZ;
    dbgRaw[3] = gyroData.gyroX;   dbgRaw[4] = gyroData.gyroY;   dbgRaw[5] = gyroData.gyroZ;
  }
    // PENJAGA: buang sampel yang mustahil secara fisik
  {
    float amag = sqrtf(accelData.accelX * accelData.accelX + accelData.accelY * accelData.accelY + accelData.accelZ * accelData.accelZ);
    float candAngle = atan2f(-accelData.accelY, accelData.accelZ) * 180.0f / PI;
    bool bad = (accelData.accelZ == 0.0f) ||                 // Z persis 0 tidak mungkin saat robot tegak
               (amag < 0.6f || amag > 1.8f) ||               // total gravitasi harus sekitar 1 g
               (fabsf(gyroData.gyroX) > 480.0f);             // di luar rentang gyro 500 dps
    if (haveGoodImu && fabsf(candAngle - lastGoodAccAngle) > 25.0f) bad = true;   // loncat sudut mustahil dalam satu siklus
    if (bad && haveGoodImu) {
      accelData = lastGoodAcc;
      gyroData  = lastGoodGyro;
      imuRejected = imuRejected + 1;
    } else if (!bad) {
      lastGoodAcc = accelData;
      lastGoodGyro = gyroData;
      lastGoodAccAngle = candAngle;
      haveGoodImu = true;
    }
  }
  // X = poros roda, Y = depan, Z = atas. Condong depan -> accelY negatif.
  accAngle = atan2f(-accelData.accelY, accelData.accelZ) * 180.0f / PI;

  if (state == ST_CALIBRATING) return;

  float r = -(gyroData.gyroX - gyroBiasX);
  float a = gAlpha;
  rate  = r;
  angle = a * (angle + r * dt) + (1.0f - a) * accAngle;
}

// ===================== STATE MACHINE ROBOT =====================
void enterState(RobotState s) {
  state = s;
  driveCmd = 0;
  turnCmd = 0;
  turnNow = 0.0f;
  standTiming = false;
  fallTiming = false;

  switch (s) {
    case ST_IDLE:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      break;
    case ST_CALIBRATING:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      calGyroSum = 0; calAccSum = 0; calCount = 0;
      calStartMs = millis();
      break;
    case ST_WAIT_STAND:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      break;
    case ST_BALANCING:
      speedCmd = 0;
      wheelZero();
      posSteps = 0; posRef = 0; posErr = 0;
      rateF = rate;
      holdF = 0.0f;
      vDesF = 0.0f; iAng = 0.0f;
      balanceStartMs = millis();
      driverEnable(true);
      break;
    case ST_FALLEN:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      fallenEnterMs = millis();
      break;
  }
  addLog("robot: %s", ROBOT_NAMES[(int)s]);
}

void runCalibration() {
  // Kumpulkan SEMUA sampel selama 3 detik tanpa syarat gerak.
  // Motion check dihapus karena spike noise/EMI dari kamera & WiFi
  // sering me-reset timer tanpa henti sehingga kalibrasi tidak pernah selesai.
  calGyroSum += gyroData.gyroX;
  calAccSum  += accAngle;
  calCount++;

  if (millis() - calStartMs >= CALIBRATION_MS && calCount > 50) {
    gyroBiasX = (float)(calGyroSum / calCount);
    angle = (float)(calAccSum / calCount);
    rate = 0;
    calibrated = true;
    addLog("calibrated bias %.2f n=%u", gyroBiasX, (unsigned)calCount);
    enterState(ST_IDLE);
  }
}

void runWaitStand() {
  float err = angle - gOffset;
  bool upright = (fabsf(err) < gStartWin) && (fabsf(rate) < START_MAX_RATE);
  if (upright) {
    if (!standTiming) { standTiming = true; standStartMs = millis(); }
    else if (millis() - standStartMs >= STAND_HOLD_MS) enterState(ST_BALANCING);
  } else {
    standTiming = false;
  }
}

void runBalancing(float dt) {
  float kp = gKP, kd = gKD, kv = gKV;
  float maxTgt = gMaxTarget, maxSpd = gMaxSpeed;
  float err = angle - gOffset;

  if (fabsf(err) >= gFall) {
    if (!fallTiming) { fallTiming = true; fallStartMs = millis(); }
    else if (millis() - fallStartMs >= FALL_TIME_MS) { enterState(ST_FALLEN); return; }
  } else {
    fallTiming = false;
  }

  // Maju/mundur: condongkan target sudut selama tombol ditahan (berhenti otomatis jika perintah > 400 ms tidak diperbarui)
  int dir = (millis() - driveStamp < 400) ? (int)driveCmd : 0;
  float lean = 0.0f;
  if (!CASCADE_ON && dir != 0 && (speedCmd * dir) < gWalkSpd) lean = dir * gWalkLean;

  // Penahan posisi
  if (USE_STEP_COUNT && stepper1 && stepper2) posSteps = wheelForwardSteps();
  else posSteps += speedCmd * dt;
  bool turning = (millis() - turnStamp < 400) && (turnCmd != 0);
  if (dir != 0 || turning) posRef = posSteps;   // titik diam hanya bergeser saat ada perintah dari portal
  float posErrSteps = posSteps - posRef;
  posErr = posErrSteps;

  float hold;
  if (CASCADE_ON) {
    // Lapisan luar: posisi -> kecepatan yang diinginkan (saat ada perintah jalan: kecepatan jalan)
    float vWant = (dir != 0) ? dir * gWalkSpd : constrain(-gKPos * posErrSteps, -gVMax, gVMax);
    float vs = CASC_VSLEW * dt;
    vDesF += constrain(vWant - vDesF, -vs, vs);
    // Lapisan tengah: galat kecepatan -> sudut target (P + integral)
    float vErr = speedCmd - vDesF;
    if (fabsf(err) < 8.0f) iAng = constrain(iAng - gKI * vErr * dt, -CASC_I_MAX, CASC_I_MAX);
    hold = constrain(-kv * vErr + iAng, -maxTgt, maxTgt);
  } else {
    hold = constrain(-kv * speedCmd - gKX * posErrSteps, -maxTgt, maxTgt);
  }

  // Belajar offset: jika suku penahan terus condong ke satu arah, titik seimbang sebenarnya bergeser sebesar itu
  if (AUTO_OFFSET_ON && dir == 0 && (millis() - turnStamp >= 400) &&
      (millis() - balanceStartMs > AUTO_OFFSET_DELAY_MS) && fabsf(err) < 5.0f) {
    holdF += (hold - holdF) * constrain(dt, 0.0f, 1.0f);
    float no = gOffset + holdF * dt / AUTO_OFFSET_TAU;
    gOffset = constrain(no, -AUTO_OFFSET_MAX, AUTO_OFFSET_MAX);
  }

  float targetAngle = hold + lean;

  float lp = gRateLPF;
  rateF = lp * rateF + (1.0f - lp) * rate;
  float accel = kp * (err - targetAngle) + kd * rateF;   // step/s^2

  speedCmd += accel * dt;
  speedCmd = constrain(speedCmd, -maxSpd, maxSpd);

  // Putar di tempat: hanya selisih antar roda, tidak masuk ke speedCmd / penahan posisi
  int tdir = (millis() - turnStamp < 400) ? (int)turnCmd : 0;
  float tTarget = tdir * TURN_SPEED_HZ * (TURN_INVERT ? -1.0f : 1.0f);
  float tStep = TURN_ACCEL_HZ * dt;
  turnNow += constrain(tTarget - turnNow, -tStep, tStep);
  driveMotors(speedCmd, turnNow);
}

void setModeRequest(bool on) {
  if (!on) {
    if (modeOn) addLog("mode OFF");
    modeOn = false;
    return;
  }
  if (state == ST_CALIBRATING) { addLog("mode rejected: calibrating"); return; }
  if (!imuOk)      { addLog("mode rejected: IMU missing"); return; }
  if (!motorsOk)   { addLog("mode rejected: stepper error"); return; }
  if (!calibrated) { addLog("mode rejected: calibrate first"); return; }
  if (!modeOn) addLog("mode ON");
  modeOn = true;
}

void balanceStep() {
  uint32_t nowUs = micros();
  uint32_t loopUs = (uint32_t)gLoop;
  if (nowUs - lastLoopUs < loopUs) return;
  float dt = (nowUs - lastLoopUs) * 1e-6f;
  lastLoopUs = nowUs;

  if (reqCalibrate) {
    reqCalibrate = false;
    if (imuOk) { modeOn = false; enterState(ST_CALIBRATING); }
    else addLog("calibrate rejected: IMU missing");
  }

  // IMU hilang -> hentikan semuanya
  if (!imuOk) {
    if (state != ST_IDLE) { modeOn = false; calibrated = false; enterState(ST_IDLE); }
    return;
  }

  if (state != ST_CALIBRATING) {
    if (!modeOn && state != ST_IDLE)      enterState(ST_IDLE);
    else if (modeOn && state == ST_IDLE)  enterState(ST_WAIT_STAND);
  }

  readIMU(dt);

  switch (state) {
    case ST_IDLE:
      break;
    case ST_CALIBRATING:
      runCalibration();
      if (state == ST_CALIBRATING && millis() - calStartMs > 10000) {
        addLog("calibration timeout, force exit");
        enterState(ST_IDLE);
      }
      break;
    case ST_WAIT_STAND:
      runWaitStand();
      break;
    case ST_BALANCING:
      runBalancing(dt);
      break;
    case ST_FALLEN:
      if (millis() - fallenEnterMs >= FALLEN_HOLD_MS) enterState(ST_WAIT_STAND);
      break;
  }
}

// ===================== VL53L1X =====================
bool startVL() {
  I2C2Guard g;
  vl53.setBus(&Wire1);
  vl53.setTimeout(100);
  if (!vl53.init()) return false;
  vl53.setDistanceMode(VL53L1X::Long);
  vl53.setMeasurementTimingBudget(50000);
  vl53.startContinuous(50);
  lastVlMs = millis();
  return true;
}

void vlUpdate() {
  if (!vlOk) return;
  I2CGuard g;
  if (vl53.dataReady()) {
    vl53.read(false);
    lastVlMs = millis();
    distMm = (vl53.ranging_data.range_status == VL53L1X::RangeValid) ? vl53.ranging_data.range_mm : -1;
  } else if (millis() - lastVlMs > 1500) {
    distMm = -1;
  }
}

// ===================== LIDAR180 : LOGIKA =====================
void radPush(int a, int d) {
  uint32_t h = __atomic_load_n(&radHead, __ATOMIC_RELAXED);
  uint32_t t = __atomic_load_n(&radTail, __ATOMIC_ACQUIRE);
  if (h - t >= (uint32_t)RAD_N) return;                 // penuh: buang pembacaan baru
  radBuf[h % RAD_N].a = (int16_t)a;
  radBuf[h % RAD_N].d = (int16_t)d;
  __atomic_store_n(&radHead, h + 1, __ATOMIC_RELEASE);
}

// Sudut pan perintah (derajat) pada waktu t: gelombang segitiga, 0 -> 180 -> 0 ...
float radarPanAt(uint32_t t) {
  uint32_t ph = (t - radarT0) % (2 * RADAR_SWEEP_MS);
  float f = (ph < RADAR_SWEEP_MS) ? (float)ph / RADAR_SWEEP_MS : 2.0f - (float)ph / RADAR_SWEEP_MS;
  f = 0.5f - 0.5f * cosf(f * 3.14159265f);                  // gerak lembut: pelan di ujung, cepat di tengah
  return RADAR_PAN_MIN + (RADAR_PAN_MAX - RADAR_PAN_MIN) * f;
}

// Akses register VL53L1X langsung lewat Wire (dipanggil di dalam I2CGuard)
bool vlWriteReg8(uint16_t reg, uint8_t val) {
  Wire1.beginTransmission(0x29);
  Wire1.write((uint8_t)(reg >> 8));
  Wire1.write((uint8_t)(reg & 0xFF));
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

uint8_t vlReadReg8(uint16_t reg) {
  Wire1.beginTransmission(0x29);
  Wire1.write((uint8_t)(reg >> 8));
  Wire1.write((uint8_t)(reg & 0xFF));
  if (Wire1.endTransmission(false) != 0) return 0;
  if (Wire1.requestFrom((int)0x29, 1) != 1) return 0;
  return Wire1.read();
}

// ROI persegi n x n (4..16), berpusat di tengah sensor
void vlSetRoi(int n) {
  n = constrain(n, 4, 16);
  uint8_t oc = vlReadReg8(0x013E);                      // pusat optik dari NVM sensor
  if (oc == 0 || n > 10) oc = 199;
  vlWriteReg8(0x007F, oc);                              // ROI_CONFIG__USER_ROI_CENTRE_SPAD
  vlWriteReg8(0x0080, (uint8_t)(((n - 1) << 4) | (n - 1)));   // ROI_CONFIG__USER_ROI_REQUESTED_GLOBAL_XY_SIZE
}

// Terapkan konfigurasi sensor sesuai mode. Mutex I2C dilepas di antara langkah agar IMU tidak tertahan lama.
void vlApplyConfig() {
  if (!vlOk) { vlRanging = false; return; }
  uint32_t seq = vlCfgReq;
  if (seq == vlCfgDone) return;
  int m = lidarMode, roi = lidarRoi;
  bool radar = (m == LIDAR_RADAR);

  { I2C2Guard g; vl53.stopContinuous(); }
  vlRanging = false;
  distMm = -1;
  vTaskDelay(2 / portTICK_PERIOD_MS);

  if (m != LIDAR_IDLE) {
    { I2CGuard g; vl53.setDistanceMode(radar ? (RADAR_USE_MEDIUM ? VL53L1X::Medium : VL53L1X::Short) : VL53L1X::Long); }
    vTaskDelay(2 / portTICK_PERIOD_MS);
    { I2CGuard g; vl53.setMeasurementTimingBudget(radar ? RADAR_BUDGET_US : NORMAL_BUDGET_US); }
    vTaskDelay(2 / portTICK_PERIOD_MS);
    { I2CGuard g; vlSetRoi(roi); }
    vTaskDelay(2 / portTICK_PERIOD_MS);
    { I2CGuard g; vl53.startContinuous(radar ? RADAR_PERIOD_MS : NORMAL_PERIOD_MS); }
    lastVlMs = millis();
    vlRanging = true;
  }
  vlCfgDone = seq;
  addLog("lidar cfg %s roi %dx%d", LIDAR_NAMES[m], roi, roi);
}

// Task core 0: konfigurasi + membaca VL53L1X + mengisi ring buffer radar
void lidarTask(void *) {
  bool wasOk = false;
  uint32_t lastHzMs = millis(), lastCnt = 0;
  for (;;) {
    if (vlOk && !wasOk) vlCfgDone = vlCfgReq - 1;       // sensor baru terdeteksi: paksa konfigurasi ulang
    wasOk = vlOk;
    vlApplyConfig();

    int m = lidarMode;
    if (vlOk && vlRanging) {
      bool got = false;
      uint8_t rs = 0;
      int mm = 0;
      {
        I2C2Guard g;
        if (vl53.dataReady()) {
          vl53.read(false);
          rs = (uint8_t)vl53.ranging_data.range_status;
          mm = vl53.ranging_data.range_mm;
          got = true;
        }
      }
      uint32_t now = millis();
      if (got) {
        lastVlMs = now;
        int d = (rs == (uint8_t)VL53L1X::RangeValid) ? mm : -1;
        distMm = d;
        vlCount = vlCount + 1;
        if (m == LIDAR_RADAR && radarSweeping) {
          uint32_t tr = now - RADAR_LAG_MS;
          if ((int32_t)(tr - radarT0) >= 0) radPush((int)(radarPanAt(tr) + 0.5f), (d > RADAR_MAX_MM) ? -1 : d);
        }
      } else if (now - lastVlMs > 1500) {
        distMm = -1;
      }
    } else {
      distMm = -1;
    }

    uint32_t t2 = millis();
    if (t2 - lastHzMs >= 1000) {
      vlHz = (vlCount - lastCnt) * 1000 / (t2 - lastHzMs);
      lastCnt = vlCount;
      lastHzMs = t2;
    }
    vTaskDelay((m == LIDAR_RADAR ? 5 : (m == LIDAR_MANUAL ? 10 : 50)) / portTICK_PERIOD_MS);
  }
}

// Ganti mode (dipanggil dari core 1, saat memproses UART)
void lidarSetMode(int m) {
  if (m < 0 || m > 2 || m == lidarMode) return;
  uint32_t now = millis();
  radarSweeping = false;
  lidarMode = m;
  __atomic_store_n(&radTail, __atomic_load_n(&radHead, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);   // buang titik lama

  if (m == LIDAR_IDLE) {
    lidarRoi = MANUAL_ROI_DEFAULT;
    setServoTargets(LIDAR_IDLE_PAN, LIDAR_IDLE_TILT);
  } else if (m == LIDAR_RADAR) {
    lidarRoi = RADAR_ROI_DEFAULT;
    setServoTargets(RADAR_PAN_MIN, RADAR_TILT);           // tilt ke 90, pan ke awal sapuan
    float need = fmaxf(fabsf(panNow - RADAR_PAN_MIN), fabsf(tiltNow - RADAR_TILT)) / SERVO_SPEED_DPS * 1000.0f + 100.0f;
    uint32_t prep = RADAR_PREP_MS;
    if (need > (float)prep) prep = (uint32_t)need;        // minimal 500 ms, lebih lama jika servo masih jauh
    radarT0 = now + prep;
  } else {
    lidarRoi = MANUAL_ROI_DEFAULT;
    setServoTargets((int)(panNow + 0.5f), (int)(tiltNow + 0.5f));   // diam di posisi sekarang
  }
  vlCfgReq = vlCfgReq + 1;
  lastLidTx = now - 1000;                                 // kirim status segera
  addLog("lidar180: %s", LIDAR_NAMES[m]);
}

// Perintah dari #1: L|MODE|n  L|ROI|n
void handleLidarCmd(char *cmd) {
  if (!strncmp(cmd, "MODE|", 5)) {
    lidarSetMode(atoi(cmd + 5));
  } else if (!strncmp(cmd, "ROI|", 4)) {
    int r = constrain(atoi(cmd + 4), 4, 16);
    if (lidarMode != LIDAR_IDLE && r != lidarRoi) {
      lidarRoi = r;
      vlCfgReq = vlCfgReq + 1;
      lastLidTx = millis() - 1000;
    }
  }
}

// Dipanggil tiap loop() di core 1: mulai menyapu setelah jeda
void lidarTick() {
  if (lidarMode == LIDAR_RADAR && !radarSweeping && (int32_t)(millis() - radarT0) >= 0) radarSweeping = true;
}

// Status ke #1 tiap 200 ms: V|mode|roi|pan|tilt|jarak|Hz
void sendLidarStatus() {
  uint32_t now = millis();
  if (now - lastLidTx < 200) return;
  if (Link.availableForWrite() < 60) return;
  lastLidTx = now;
  Link.printf("V|%d|%d|%d|%d|%d|%u\n", (int)lidarMode, (int)lidarRoi, (int)(panNow + 0.5f), (int)(tiltNow + 0.5f),
              (int)distMm, (unsigned)vlHz);
}

// Titik radar ke #1 tiap 100 ms (maks 12 titik per baris): R|sudut:jarak,sudut:jarak,...
void radarFlush() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 100) return;
  uint32_t h = __atomic_load_n(&radHead, __ATOMIC_ACQUIRE);
  uint32_t t = __atomic_load_n(&radTail, __ATOMIC_RELAXED);
  if (h == t) { last = now; return; }
  if (Link.availableForWrite() < 140) return;           // buffer UART hampir penuh, coba lagi nanti
  char b[150];
  int n = snprintf(b, sizeof(b), "R|");
  int cnt = 0;
  while (t != h && cnt < 12) {
    n += snprintf(b + n, sizeof(b) - n, "%s%d:%d", cnt ? "," : "", (int)radBuf[t % RAD_N].a, (int)radBuf[t % RAD_N].d);
    t++;
    cnt++;
  }
  b[n++] = '\n';
  Link.write((const uint8_t *)b, n);
  __atomic_store_n(&radTail, t, __ATOMIC_RELEASE);
  last = now;
}

// ===================== PEMINDAIAN I2C =====================
void updatePresence(uint8_t a, bool ok) {
  if (ok != present[a]) {
    present[a] = ok;
    addLog("I2C 0x%02X %s %s", a, nameOf(a), ok ? "FOUND" : "LOST");
  }
}

// Pemeriksaan dan inisialisasi MPU6050. HANYA dipanggil dari balanceTask (core 0).
void imuCheck() {
  bool bal = (state == ST_BALANCING);
  bool a68 = probe(0x68);
  bool a69 = bal ? present[0x69] : probe(0x69);     // saat balancing cukup satu probe
  updatePresence(0x68, a68);
  updatePresence(0x69, a69);
  mpuOn = a68 || a69;
  imuAddr = a68 ? 0x68 : 0x69;

  if (mpuOn && !imuOk && !bal) {
    if (imuInit(imuAddr)) { imuOk = true; imuInitFailLogged = false; addLog("IMU ready"); }
    else if (!imuInitFailLogged) { imuInitFailLogged = true; addLog("IMU init FAILED"); }
    lastLoopUs = micros();                          // init bisa makan ratusan ms, jangan dihitung sebagai dt
  } else if (!mpuOn && imuOk) {
    imuOk = false;
    addLog("IMU lost");
  }
}

void imuSupervise() {                               // tiap 2 detik
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 2000) return;
  last = now;
  imuCheck();
}

void scanBus(bool full) {
  if (full) {
    int found = 0;
    unknownCount = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
      if (a == 0x68 || a == 0x69) continue;         // bus IMU diurus balanceTask (core 0)
      bool ok = probe(a);
      updatePresence(a, ok);
      if (ok) {
        found++;
        if (a != 0x68 && a != 0x69 && a != 0x20 && a != 0x29 && unknownCount < 4) unknownAddr[unknownCount++] = a;
      }
    }
    if (!scanned) { scanned = true; addLog("I2C scan: %d device(s)", found); }
  } else {
    static const uint8_t keys[] = {0x20, 0x29};     // pemeriksaan ringan saat BALANCING (IMU diurus balanceTask)
    for (uint8_t i = 0; i < sizeof(keys); i++) updatePresence(keys[i], probe(keys[i]));
  }

  pcfOn = present[PCF_ADDR];
  vlOn  = present[0x29];

  bool busy = (state == ST_BALANCING);

  // VL53L1X
  if (vlOn && !vlOk && !busy) {
    if (startVL()) { vlOk = true; vlInitFailLogged = false; addLog("VL53L1X ranging started"); }
    else if (!vlInitFailLogged) { vlInitFailLogged = true; addLog("VL53L1X init FAILED"); }
  } else if (!vlOn && vlOk) {
    vlOk = false;
    distMm = -1;
  }
  dirtyDev = true;
}

// ===================== LCD =====================
void putText(int x, int y, uint8_t size, uint16_t fg, uint16_t bg, int width, const char *fmt, ...) {
  char raw[96], out[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(raw, sizeof(raw), fmt, ap);
  va_end(ap);
  snprintf(out, sizeof(out), "%-*.*s", width, width, raw);
  tft.setTextSize(size);
  tft.setTextColor(fg, bg);
  tft.setCursor(x, y);
  tft.print(out);
}

int effectiveStatus() {
  if (!peerEver) return 10;
  if (!peerOnline) return 11;
  return peerStatus;
}

void drawFrame() {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 480, 24, TFT_NAVY);
  putText(6, 4, 2, TFT_WHITE, TFT_NAVY, 17, "EVENT REPORTER #2");
  putText(8, 32, 2, TFT_DARKGREY, TFT_BLACK, 10, "STATUS");
  tft.drawFastHLine(0, 196, 480, TFT_DARKGREY);
}

void drawTitle() {
  RobotState rs = state;
  uint16_t c = (rs == ST_BALANCING) ? TFT_GREEN : (rs == ST_FALLEN) ? TFT_RED :
               (rs == ST_CALIBRATING) ? TFT_CYAN : (rs == ST_WAIT_STAND) ? TFT_YELLOW : TFT_WHITE;
  putText(214, 4, 2, c, TFT_NAVY, 13, "%s", ROBOT_NAMES[(int)rs]);
  uint32_t s = millis() / 1000;
  putText(380, 4, 2, TFT_WHITE, TFT_NAVY, 8, "%02u:%02u:%02u", (unsigned)(s / 3600 % 100), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
}

void drawStatus() {
  int s = effectiveStatus();
  shownStatus = s;
  putText(8, 52, 3, statusColor(s), TFT_BLACK, 26, "%s", statusName(s));
}

void drawDevices() {
  bool mpu = imuOk;
  putText(8, 96, 2, mpu ? TFT_GREEN : TFT_RED, TFT_BLACK, 19, "MPU6050 : %s", mpu ? "OK" : (mpuOn ? "INIT FAIL" : "NOT FOUND"));
  putText(8, 116, 2, pcfOn ? TFT_GREEN : TFT_RED, TFT_BLACK, 19, "PCF8574 : %s", pcfOn ? "OK" : "NOT FOUND");
  int d = distMm;
  if (!vlOn)       putText(8, 136, 2, TFT_RED, TFT_BLACK, 19, "VL53L1X : NOT FOUND");
  else if (d >= 0) putText(8, 136, 2, TFT_GREEN, TFT_BLACK, 19, "VL53L1X : %d MM", d);
  else             putText(8, 136, 2, TFT_YELLOW, TFT_BLACK, 19, "VL53L1X : OK (-)");
  if (unknownCount == 0) {
    putText(8, 156, 2, TFT_DARKGREY, TFT_BLACK, 19, "OTHER   : -");
  } else {
    char b[40] = "";
    for (int i = 0; i < unknownCount && i < 2; i++) {
      char t[8];
      snprintf(t, sizeof(t), "%s0x%02X", i ? " " : "", unknownAddr[i]);
      strncat(b, t, sizeof(b) - strlen(b) - 1);
    }
    putText(8, 156, 2, TFT_ORANGE, TFT_BLACK, 19, "OTHER   : %s", b);
  }
  putText(8, 176, 2, TFT_CYAN, TFT_BLACK, 19, "SERVO   : P%03d T%03d", panTarget, tiltTarget);

  const char *u = !peerEver ? "WAITING" : (peerOnline ? "ONLINE" : "OFFLINE");
  uint16_t uc = !peerEver ? TFT_YELLOW : (peerOnline ? TFT_GREEN : TFT_RED);
  putText(250, 96, 2, uc, TFT_BLACK, 19, "#1 UART : %s", u);
  putText(250, 116, 2, TFT_WHITE, TFT_BLACK, 19, "CLIENTS : %d", peerOnline ? peerClients : 0);
  putText(250, 136, 2, TFT_WHITE, TFT_BLACK, 19, "FPS     : %u", peerOnline ? peerFps : 0);
  putText(250, 156, 2, (peerOnline && peerCamOk) ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK, 19, "CAMERA  : %s",
          !peerOnline ? "-" : (peerCamOk ? "OK" : "ERROR"));
  if (imuOk) putText(250, 176, 2, TFT_WHITE, TFT_BLACK, 19, "PITCH   : %+.1f", (float)(angle - gOffset));
  else       putText(250, 176, 2, TFT_DARKGREY, TFT_BLACK, 19, "PITCH   : -");
}

void drawLog() {
  char local[LOG_LINES][48];
  portENTER_CRITICAL(&logMux);
  memcpy(local, logBuf, sizeof(local));
  portEXIT_CRITICAL(&logMux);
  for (int i = 0; i < LOG_LINES; i++) {
    uint16_t c = (i == LOG_LINES - 1) ? TFT_YELLOW : TFT_LIGHTGREY;
    putText(0, 202 + i * 19, 2, c, TFT_BLACK, 40, "%s", local[i]);
  }
}

// ===================== ANIMASI MATA (LCD) =====================
// Digambar lewat sprite kecil supaya tidak berkedip. Semua dijalankan di core 0 (uiTask).
static lgfx::LGFX_Sprite eyeSpr(&tft);
bool eyeSprOk = false;
bool eyeForce = true;

const int   EYE_SPR_W = 160, EYE_SPR_H = 170;     // area gambar satu mata
const int   EYE_CXL = 150, EYE_CXR = 330, EYE_CY = 160;   // pusat mata kiri/kanan di layar 480x320
const float EYE_W = 110.0f, EYE_H = 130.0f;
const int   EYE_RADIUS = 30;
const uint32_t EYE_FRAME_MS = 33;

// Warna (R,G,B)
const uint8_t COL_BLUE[3]   = {40, 140, 255};
const uint8_t COL_YELLOW[3] = {255, 210, 0};
const uint8_t COL_RED[3]    = {255, 40, 40};
const uint8_t COL_ORANGE[3] = {255, 120, 0};
const uint8_t COL_GREEN[3]  = {0, 220, 100};      // belum dipakai, disiapkan

float eyeR = 40, eyeG = 140, eyeB = 255;          // warna sekarang (berubah halus)
float lookX = 0, lookY = 0, lookTX = 0, lookTY = 0;
float eyeH = 1.0f, eyeTilt = 0.0f;
bool  blinking = false;
uint32_t blinkStart = 0, nextBlink = 2500, nextLook = 1500;

long eyeRnd(long a, long b) { return a + (long)(esp_random() % (uint32_t)(b - a + 1)); }

// Prioritas warna: jatuh (merah) > kalibrasi (kuning) > tidak ada client portal (orange) > biru
const uint8_t* eyeTargetColor(RobotState rs) {
  if (rs == ST_FALLEN)      return COL_RED;
  if (rs == ST_CALIBRATING) return COL_YELLOW;
  if (!peerOnline || peerClients <= 0) return COL_ORANGE;
  return COL_BLUE;
}

void eyeFrame() {
  static uint32_t lastFrame = 0;
  static long sig[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
  uint32_t now = millis();
  if (now - lastFrame < EYE_FRAME_MS) return;
  float dt = (now - lastFrame) * 0.001f;
  if (dt > 0.1f) dt = 0.1f;
  lastFrame = now;
  if (eyeForce) { eyeForce = false; for (int i = 0; i < 8; i++) sig[i] = -1; }

  RobotState rs = state;

  // --- warna menuju target ---
  const uint8_t *tc = eyeTargetColor(rs);
  float kc = 1.0f - expf(-dt * 8.0f);
  eyeR += (tc[0] - eyeR) * kc;
  eyeG += (tc[1] - eyeG) * kc;
  eyeB += (tc[2] - eyeB) * kc;

  // --- parameter per status ---
  float lookScale = 1.0f, tgtH = 1.0f, tgtTilt = 0.0f;
  switch (rs) {
    case ST_IDLE:         lookScale = 1.0f; break;
    case ST_WAIT_STAND:   lookScale = 0.7f; break;
    case ST_BALANCING:    lookScale = 0.5f; break;
    case ST_CALIBRATING:  lookScale = 0.0f; tgtH = 0.7f; break;
    case ST_FALLEN:       lookScale = 0.0f; tgtH = 0.45f; tgtTilt = 14.0f; break;
  }

  // --- arah pandang acak (tidak jauh dari tengah) ---
  if (now >= nextLook) {
    if (lookScale > 0.0f && eyeRnd(0, 99) >= 25) {
      lookTX = eyeRnd(-16, 16) * lookScale;
      lookTY = eyeRnd(-10, 10) * lookScale;
    } else {
      lookTX = 0;
      lookTY = 0;
    }
    nextLook = now + eyeRnd(1200, 3500);
  }
  if (lookScale == 0.0f) { lookTX = 0; lookTY = (rs == ST_FALLEN) ? 12 : 0; }
  float kl = 1.0f - expf(-dt * 10.0f);
  lookX += (lookTX - lookX) * kl;
  lookY += (lookTY - lookY) * kl;

  // --- kedip acak ---
  float blinkScale = 1.0f;
  if (!blinking && now >= nextBlink) { blinking = true; blinkStart = now; }
  if (blinking) {
    float p = (now - blinkStart) / 180.0f;
    if (p >= 1.0f) {
      blinking = false;
      nextBlink = now + ((eyeRnd(0, 99) < 20) ? 150 : eyeRnd(2000, 6000));   // kadang kedip dua kali
    } else {
      blinkScale = 1.0f - sinf(p * 3.14159f) * 0.92f;
    }
  }

  float ks = 1.0f - expf(-dt * 6.0f);
  eyeH    += (tgtH - eyeH) * ks;
  eyeTilt += (tgtTilt - eyeTilt) * ks;

  int h = (int)(EYE_H * eyeH * blinkScale);
  if (h < 6) h = 6;
  int w = (int)(EYE_W * (1.0f + 0.12f * (1.0f - blinkScale)));
  int r = EYE_RADIUS;
  if (r > h / 2 - 1) r = h / 2 - 1;
  if (r < 1) r = 1;
  int ex = EYE_SPR_W / 2 + (int)lookX - w / 2;
  int ey = EYE_SPR_H / 2 + (int)lookY - h / 2;
  int tl = (int)eyeTilt;
  uint16_t col = eyeSpr.color565((uint8_t)eyeR, (uint8_t)eyeG, (uint8_t)eyeB);

  // --- gambar ulang hanya jika ada yang berubah ---
  long cur[8] = {ex, ey, w, h, col, tl, 0, 0};
  bool same = true;
  for (int i = 0; i < 6; i++) if (cur[i] != sig[i]) { same = false; break; }
  if (same) return;
  for (int i = 0; i < 6; i++) sig[i] = cur[i];

  for (int side = 0; side < 2; side++) {          // 0 = kiri, 1 = kanan
    eyeSpr.fillSprite(0);
    eyeSpr.fillRoundRect(ex, ey, w, h, r, col);
    if (tl > 0) {                                  // alis sedih: sudut luar turun
      if (side == 0) eyeSpr.fillTriangle(ex - 1, ey - 1, ex + w + 1, ey - 1, ex - 1, ey + tl, 0);
      else           eyeSpr.fillTriangle(ex - 1, ey - 1, ex + w + 1, ey - 1, ex + w + 1, ey + tl, 0);
    }
    int cx = (side == 0) ? EYE_CXL : EYE_CXR;
    eyeSpr.pushSprite(cx - EYE_SPR_W / 2, EYE_CY - EYE_SPR_H / 2);
  }
}

void startLCD() {
  pcfSet(PCF_BIT_SD_CS, 1);
  pcfSet(PCF_BIT_LCD_CS, 0);        // LCD terpilih terus
  pcfSet(PCF_BIT_LCD_RST, 0);
  delay(20);
  pcfSet(PCF_BIT_LCD_RST, 1);
  delay(150);
  tft.init();
  tft.setRotation(3);               // landscape, tidak terbalik
  tft.fillScreen(TFT_BLACK);
  if (!eyeSprOk) {
    eyeSpr.setColorDepth(16);
    eyeSprOk = (eyeSpr.createSprite(EYE_SPR_W, EYE_SPR_H) != nullptr);
    if (!eyeSprOk) addLog("eye sprite alloc FAILED");
  }
  eyeForce = true;
  lcdOk = true;
  addLog("LCD ready");
}

void lcdUpdate() {
  if (!lcdOk || !eyeSprOk) return;
  eyeFrame();
}

// ===================== UART DARI #1 =====================
void markPeerAlive() {
  lastPeerMs = millis();
  if (!peerEver) {
    peerEver = true;
    peerOnline = true;
    addLog("board #1 detected (UART)");
    sendParams();
  } else if (!peerOnline) {
    peerOnline = true;
    addLog("board #1 back online");
    sendParams();
  }
  dirtyStatus = true;
}

void handleBalanceCmd(char *cmd) {
  if (!strncmp(cmd, "CAL", 3)) {
    reqCalibrate = true;
  } else if (!strncmp(cmd, "MODE|", 5)) {
    setModeRequest(cmd[5] == '1');
  } else if (!strncmp(cmd, "DRV|", 4)) {
    int d = atoi(cmd + 4);
    driveCmd = (d > 0) ? 1 : (d < 0 ? -1 : 0);
    driveStamp = millis();
  } else if (!strncmp(cmd, "TURN|", 5)) {
    int d = atoi(cmd + 5);
    turnCmd = (d > 0) ? 1 : (d < 0 ? -1 : 0);
    turnStamp = millis();
  } else if (!strncmp(cmd, "SET|", 4)) {
    char *k = cmd + 4;
    char *sep = strchr(k, '|');
    if (sep) { *sep = 0; setParam(k, atof(sep + 1)); }
  } else if (!strncmp(cmd, "SAVE", 4)) {
    saveParams();
    sendParams();
    addLog("params saved");
  } else if (!strncmp(cmd, "RESET", 5)) {
    resetParams();
    sendParams();
    addLog("params reset to default");
  } else if (!strncmp(cmd, "REQ", 3)) {
    sendParams();
  }
}

void handleLine(char *line) {
  if (line[0] == 'E' && line[1] == '|') {
    char *p = line + 2;
    char *sep = strchr(p, '|');
    if (!sep) return;
    *sep = 0;
    peerStatus = atoi(p);
    markPeerAlive();
    addLog("#1 %s", sep + 1);
    dirtyStatus = true;
  } else if (line[0] == 'H' && line[1] == '|') {
    int st, cl, sm, cam;
    unsigned fp, heap;
    if (sscanf(line, "H|%d|%d|%d|%u|%u|%d", &st, &cl, &sm, &fp, &heap, &cam) == 6) {
      markPeerAlive();
      peerStatus = st; peerClients = cl; peerStreams = sm; peerFps = fp; peerHeapKB = heap; peerCamOk = cam;
    }
  } else if (line[0] == 'S' && line[1] == '|') {
    int p, t;
    if (sscanf(line, "S|%d|%d", &p, &t) == 2) {
      markPeerAlive();
      if (lidarMode == LIDAR_MANUAL) setServoTargets(p, t);   // hanya MODE MANUAL yang menerima slider
    }
  } else if (line[0] == 'L' && line[1] == '|') {
    markPeerAlive();
    handleLidarCmd(line + 2);
  } else if (line[0] == 'B' && line[1] == '|') {
    markPeerAlive();
    handleBalanceCmd(line + 2);
  }
}

void uartPoll() {
  while (Link.available()) {
    char c = Link.read();
    if (c == '\n') {
      rxLine[rxIdx] = 0;
      if (rxIdx > 0) handleLine(rxLine);
      rxIdx = 0;
    } else if (c != '\r') {
      if (rxIdx < (int)sizeof(rxLine) - 1) rxIdx++, rxLine[rxIdx - 1] = c;
      else rxIdx = 0;
    }
  }

  if (peerOnline && millis() - lastPeerMs > PEER_TIMEOUT_MS) {
    peerOnline = false;
    addLog("board #1 LOST (no UART data)");
    dirtyStatus = true;
  }
}

// ===================== LAPORAN SERIAL (tiap 500 ms) =====================
void serialReport() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 500) return;
  last = now;

  unsigned ms = now % 1000, s = now / 1000;
  Serial.printf("\n[%02u:%02u:%02u.%03u] ===== REPORT =====\n",
                (unsigned)(s / 3600 % 100), (unsigned)(s / 60 % 60), (unsigned)(s % 60), ms);

  Serial.printf(" ROBOT  : %s | mode=%d cal=%d imu=%d motor=%d drive=%d\n",
                ROBOT_NAMES[(int)state], (int)modeOn, (int)calibrated, (int)imuOk, (int)motorsOk, (int)driveCmd);
  Serial.printf(" IMU    : pitch=%+.2f rate=%+.1f accAngle=%+.2f offset=%.1f\n",
                (float)(angle - gOffset), (float)rate, (float)accAngle, (float)gOffset);
  Serial.printf(" IMU-DBG: total=%u zero=%u burst=%u REJECT=%u | last raw a=%.3f,%.3f,%.3f g=%.1f,%.1f,%.1f\n",
                (unsigned)dbgTotal, (unsigned)dbgBad, (unsigned)dbgSpike, (unsigned)imuRejected,
                (float)dbgRaw[0], (float)dbgRaw[1], (float)dbgRaw[2],
                (float)dbgRaw[3], (float)dbgRaw[4], (float)dbgRaw[5]);
  Serial.printf(" MOTOR  : speedCmd=%+.0f step/s | posErr=%+.1f cm\n",
                (float)speedCmd, (float)(posErr / STEPS_PER_M * 100.0f));
  Serial.printf(" WHEEL  : fwd=%+.2f putaran (%+.1f cm) | step L=%ld R=%ld | sumber=%s\n",
                (float)(posSteps / STEPS_PER_REV), (float)(posSteps / STEPS_PER_M * 100.0f),
                stepper1 ? (long)stepper1->getCurrentPosition() : 0L,
                stepper2 ? (long)stepper2->getCurrentPosition() : 0L,
                USE_STEP_COUNT ? "STEP" : "INTEGRASI");
  Serial.printf(" CASCADE: %s | vDes=%+.0f speedCmd=%+.0f | integral=%+.2f deg | kpos=%.3f ki=%.5f vmax=%.0f\n",
                CASCADE_ON ? "ON" : "OFF", (float)vDesF, (float)speedCmd, (float)iAng,
                (float)gKPos, (float)gKI, (float)gVMax);  
  Serial.printf(" PARAM  : kp=%.0f kd=%.0f kv=%.5f kx=%.5f loop=%.0f alpha=%.3f\n",
                (float)gKP, (float)gKD, (float)gKV, (float)gKX, (float)gLoop, (float)gAlpha);
  Serial.printf(" I2C    : MPU=%d PCF=%d VL53=%d | dist=%d mm\n",
                (int)mpuOn, (int)pcfOn, (int)vlOn, (int)distMm);
  Serial.printf(" SERVO  : pan %d->%.0f | tilt %d->%.0f\n",
                panTarget, (float)panNow, tiltTarget, (float)tiltNow);
  Serial.printf(" LIDAR  : mode=%s roi=%dx%d | ranging=%d sweep=%d | %u Hz | dist=%d mm\n",
                LIDAR_NAMES[(int)lidarMode], (int)lidarRoi, (int)lidarRoi, (int)vlRanging, (int)radarSweeping,
                (unsigned)vlHz, (int)distMm);
  Serial.printf(" I2C-IMU: baca terlama=%u us (normal < 1000; > 3000 berarti IMU tertahan bus)\n", (unsigned)imuMaxUs);
  imuMaxUs = 0;
  Serial.printf(" #1     : %s | status=%d clients=%d streams=%d fps=%u cam=%d heap=%dKB lastData=%lums\n",
                !peerEver ? "WAITING" : (peerOnline ? "ONLINE" : "OFFLINE"),
                peerStatus, peerClients, peerStreams, peerFps, peerCamOk, peerHeapKB,
                peerEver ? (unsigned long)(now - lastPeerMs) : 0UL);
  Serial.printf(" LCD    : lcd=%d eye=%d color=%d,%d,%d\n",
                (int)lcdOk, (int)eyeSprOk, (int)eyeR, (int)eyeG, (int)eyeB);
  Serial.printf(" MEMORY : heap=%u KB min=%u KB psram=%u KB\n",
                (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getMinFreeHeap() / 1024),
                (unsigned)(ESP.getFreePsram() / 1024));
}

// ===================== TASK UI (core 0) =====================
void uiTask(void *) {
  uint32_t lastScan = millis();
  for (;;) {
    uint32_t now = millis();
    bool busy = (state == ST_BALANCING);

    if (now - lastScan >= 2000) {
      lastScan = now;
      scanBus(!busy);           // saat BALANCING hanya pemeriksaan ringan
    }
    if (pcfOn && !lcdOk) startLCD();
    if (!pcfOn && lcdOk) { lcdOk = false; addLog("LCD off: PCF8574 lost"); }

    lcdUpdate();
    serialReport();
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// ===================== CORE 0: HANYA MPU6050 + STEPPER =====================
volatile bool balReady = false;
volatile int  balCore = -1;
volatile uint32_t balStackFree = 0;

void balanceTask(void *) {
  balCore = xPortGetCoreID();

  // Inisialisasi dilakukan di sini agar interrupt I2C IMU dan interrupt stepper ikut berada di core 0
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);

  engine.init(0);                                   // task internal FastAccelStepper ke core 0
  stepper1 = engine.stepperConnectToPin(STEP1_PIN);
  stepper2 = engine.stepperConnectToPin(STEP2_PIN);
  if (stepper1 && stepper2) {
    stepper1->setDirectionPin(DIR1_PIN);
    stepper2->setDirectionPin(DIR2_PIN);
    stepper1->setAcceleration(STEPPER_ACCEL);
    stepper2->setAcceleration(STEPPER_ACCEL);
    motorsOk = true;
  } else {
    addLog("stepper init FAILED");
  }

  imuCheck();
  enterState(ST_IDLE);
  lastLoopUs = micros();
  balReady = true;

  uint32_t lastYield = millis(), lastStk = millis();
  for (;;) {
    imuSupervise();
    balanceStep();

    // Beri kesempatan task IDLE core 0 (watchdog). Tidur hanya jika sisa waktu siklus > 1,5 ms.
    int32_t remain = (int32_t)((uint32_t)gLoop - (micros() - lastLoopUs));
    if (remain > 1500 || millis() - lastYield >= 10) { vTaskDelay(1); lastYield = millis(); }

    if (millis() - lastStk >= 1000) { lastStk = millis(); balStackFree = uxTaskGetStackHighWaterMark(NULL); }
  }
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  logQ = xQueueCreate(32, sizeof(LogMsg));
  delay(1000);
  Serial.println("\n##### ROBOT + EVENT REPORTER #2 #####");
  memset(logBuf, 0, sizeof(logBuf));

  i2cMux = xSemaphoreCreateMutex();
  i2c2Mux = xSemaphoreCreateMutex();

  // Bus I2C kedua (VL53L1X + PCF8574) dimulai di core 1
  Wire1.begin(PIN_SDA2, PIN_SCL2);
  Wire1.setClock(I2C2_CLOCK);
  Wire1.setTimeOut(50);

  loadParams();

  // Driver motor mati dulu (EN HIGH lewat PCF8574)
  pcfSet(PCF_BIT_DRV_EN, 1);

  Link.setRxBufferSize(1024);
  Link.setTxBufferSize(512);
  Link.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  servoBegin();

  addLog("board #2 boot");

  // CORE 0: balancing (MPU6050 + stepper). Tunggu sampai siap, maksimal 3 detik.
  xTaskCreatePinnedToCore(balanceTask, "balance", 8192, NULL, 5, NULL, 0);
  uint32_t t0 = millis();
  while (!balReady && millis() - t0 < 3000) delay(5);

  scanBus(true);

  // CORE 1: semua yang lain
  xTaskCreatePinnedToCore(uiTask, "ui", 8192, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(lidarTask, "lidar", 6144, NULL, 2, NULL, 1);
}

void loop() {                              // berjalan di core 1
  uartPoll();
  servoUpdate();
  lidarTick();
  driverSync();

  uint32_t now = millis();
  if (now - lastTelem >= 200) { lastTelem = now; sendTelemetry(); }
  if (now - lastParamsTx >= 5000) { lastParamsTx = now; if (peerOnline) sendParams(); }
  sendLidarStatus();
  radarFlush();
  logDrain();

  vTaskDelay(1);                           // beri giliran ke uiTask dan lidarTask
}

