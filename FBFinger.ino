/*
 * CH552_ToF_Servo.ino
 *  CH552 + M5Stack ToF Unit (VL53L0X, I2C 0x29) + SG90 サーボ
 *  測った距離に応じてサーボの角度を変える
 *
 *  開発環境 : Arduino IDE + ch55xduino (SDCC / C言語)
 *  クロック : 24MHz または 16MHz（F_CPU から自動計算）
 *
 *  対象 : CH552E (MSOP-10)
 *    CH552E で使えるIOは P1.4 / P1.5 / P1.6 / P1.7 と P3.6 / P3.7 (USB D+/D-)。
 *    USB(書き込み・シリアル表示)を残すため、P1.x の範囲だけを使う。
 *
 *  配線 (CH552E ピン番号)
 *    ToF SDA  -> P1.6 (3番ピン)  ソフトウェアI2C。外付けプルアップ（3.3Vへ 4.7kΩ程度）必須
 *                                マイコン側は High-Z 入力 / L駆動 のみ（H駆動しない）
 *    ToF SCL  -> P1.7 (4番ピン)
 *    ToF VCC  -> 5V（または3.3V）, GND -> GND
 *    SG90 信号 -> P1.5 (2番ピン)
 *    SG90 電源 -> 5V（別電源推奨。GNDは共通に）
 *    P1.4 (1番ピン) は未使用（空き）
 *
 *  CH552 にはハードウェアI2Cがないので、ビットバングで実装しています。
 *  サーボの 50Hz パルスは Timer2 でパルス幅を計っています（Timer0はmillis用）。
 */

#include <Arduino.h>

// ---------------- ピン設定 ----------------
#define SDA_PIN    16   // P1.6 (CH552E 3番ピン)
#define SCL_PIN    17   // P1.7 (CH552E 4番ピン)
#define SERVO_PIN  15   // P1.5 (CH552E 2番ピン)

// ---------------- 距離→角度の対応 ----------------
#define DIST_MIN_MM    50    // この距離以下で 0°
#define DIST_MAX_MM    500   // この距離以上で 180°
#define PULSE_MIN_US   500   // SG90 0°   (個体差あり。必要なら調整)
#define PULSE_MAX_US   2400  // SG90 180°
#define SERVO_PERIOD_MS 20   // 50Hz

// ---------------- VL53L0X ----------------
#define TOF_ADDR 0x29

#define SYSRANGE_START                0x00
#define SYSTEM_SEQUENCE_CONFIG        0x01
#define SYSTEM_INTERRUPT_CONFIG_GPIO  0x0A
#define SYSTEM_INTERRUPT_CLEAR        0x0B
#define RESULT_INTERRUPT_STATUS       0x13
#define RESULT_RANGE_STATUS           0x14
#define FINAL_RANGE_MIN_COUNT_RATE    0x44
#define MSRC_CONFIG_CONTROL           0x60
#define VHV_CONFIG_PAD_SCL_SDA_EXTSUP 0x89
#define GPIO_HV_MUX_ACTIVE_HIGH       0x84
#define GLOBAL_CONFIG_SPAD_ENABLES_REF_0 0xB0
#define GLOBAL_CONFIG_REF_EN_START_SELECT 0xB6
#define DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD 0x4E
#define DYNAMIC_SPAD_REF_EN_START_OFFSET    0x4F

uint8_t  stopVariable;
uint8_t  sensorOK = 0;
uint16_t distanceMM = 0;
uint16_t targetPulse = (PULSE_MIN_US + PULSE_MAX_US) / 2;
uint16_t currentPulse = (PULSE_MIN_US + PULSE_MAX_US) / 2;
uint32_t lastPulseMs = 0;
uint32_t lastPrintMs = 0;

// =====================================================================
//  ソフトウェア I2C
//   プルアップは外付け（3.3V）。マイコン側は「入力(High-Z)」と「L出力」だけを使い、
//   Hを駆動することは一切しない。
//   P1_MOD_OC=0 とし、出力ラッチは常に 0 に固定したまま P1_DIR_PU で切り替える。
//     P1_DIR_PU のビット = 0 : High-Z 入力（内部プルアップなし） → 外付け抵抗でH
//     P1_DIR_PU のビット = 1 : プッシュプル出力・ラッチ0         → L駆動
// =====================================================================
#define SDA_MASK  (1 << 6)   // P1.6
#define SCL_MASK  (1 << 7)   // P1.7

#define I2C_DELAY() delayMicroseconds(3)

static void sda_hi(void) { P1_DIR_PU &= ~SDA_MASK; }   // 解放（High-Z）
static void sda_lo(void) { P1_DIR_PU |=  SDA_MASK; }   // L駆動
static void scl_lo(void) { P1_DIR_PU |=  SCL_MASK; }
static void scl_hi(void) {
  uint16_t n = 1000;
  P1_DIR_PU &= ~SCL_MASK;
  while (!(P1 & SCL_MASK) && --n) ;   // クロックストレッチ待ち
}
static uint8_t sda_read(void) { return (P1 & SDA_MASK) ? 1 : 0; }

static void i2c_pins_init(void) {
  P1_MOD_OC &= ~(SDA_MASK | SCL_MASK);  // 非オープンドレイン（DIR_PUで入力/出力を切替）
  P1_DIR_PU &= ~(SDA_MASK | SCL_MASK);  // まず High-Z 入力
  P1        &= ~(SDA_MASK | SCL_MASK);  // 出力ラッチは常に 0
}

static void i2c_start(void) {
  sda_hi(); scl_hi(); I2C_DELAY();
  sda_lo(); I2C_DELAY();
  scl_lo(); I2C_DELAY();
}

static void i2c_stop(void) {
  sda_lo(); I2C_DELAY();
  scl_hi(); I2C_DELAY();
  sda_hi(); I2C_DELAY();
}

// 戻り値 1 = ACK
static uint8_t i2c_write(uint8_t b) {
  uint8_t i, ack;
  for (i = 0; i < 8; i++) {
    if (b & 0x80) sda_hi(); else sda_lo();
    I2C_DELAY();
    scl_hi(); I2C_DELAY();
    scl_lo();
    b <<= 1;
  }
  sda_hi(); I2C_DELAY();
  scl_hi(); I2C_DELAY();
  ack = sda_read() ? 0 : 1;
  scl_lo(); I2C_DELAY();
  return ack;
}

static uint8_t i2c_read(uint8_t sendAck) {
  uint8_t i, b = 0;
  sda_hi();
  for (i = 0; i < 8; i++) {
    b <<= 1;
    I2C_DELAY();
    scl_hi(); I2C_DELAY();
    if (sda_read()) b |= 1;
    scl_lo();
  }
  if (sendAck) sda_lo(); else sda_hi();
  I2C_DELAY();
  scl_hi(); I2C_DELAY();
  scl_lo();
  sda_hi(); I2C_DELAY();
  return b;
}

// ---------------- レジスタアクセス ----------------
static void writeReg(uint8_t reg, uint8_t val) {
  i2c_start();
  i2c_write(TOF_ADDR << 1);
  i2c_write(reg);
  i2c_write(val);
  i2c_stop();
}

static void writeReg16(uint8_t reg, uint16_t val) {
  i2c_start();
  i2c_write(TOF_ADDR << 1);
  i2c_write(reg);
  i2c_write(val >> 8);
  i2c_write(val & 0xFF);
  i2c_stop();
}

static void readMulti(uint8_t reg, uint8_t *buf, uint8_t len) {
  i2c_start();
  i2c_write(TOF_ADDR << 1);
  i2c_write(reg);
  i2c_start();                       // リピーテッドスタート
  i2c_write((TOF_ADDR << 1) | 1);
  while (len) {
    *buf++ = i2c_read(len > 1);
    len--;
  }
  i2c_stop();
}

static uint8_t readReg(uint8_t reg) {
  uint8_t v;
  readMulti(reg, &v, 1);
  return v;
}

static uint16_t readReg16(uint8_t reg) {
  uint8_t b[2];
  readMulti(reg, b, 2);
  return ((uint16_t)b[0] << 8) | b[1];
}

static void writeMulti(uint8_t reg, uint8_t *buf, uint8_t len) {
  i2c_start();
  i2c_write(TOF_ADDR << 1);
  i2c_write(reg);
  while (len--) i2c_write(*buf++);
  i2c_stop();
}

static uint8_t devicePresent(void) {
  uint8_t ack;
  i2c_start();
  ack = i2c_write(TOF_ADDR << 1);
  i2c_stop();
  return ack;
}

// =====================================================================
//  VL53L0X 初期化（Pololu VL53L0X ライブラリの手順を C に移植・簡略化）
// =====================================================================
static uint8_t waitStatus(uint8_t reg, uint8_t mask, uint8_t wantNonZero, uint16_t timeoutMs) {
  uint32_t t0 = millis();
  while (1) {
    uint8_t v = readReg(reg) & mask;
    if (wantNonZero ? (v != 0) : (v == 0)) return 1;
    if ((uint32_t)(millis() - t0) > timeoutMs) return 0;
  }
}

static uint8_t getSpadInfo(uint8_t *count, uint8_t *isAperture) {
  uint8_t tmp;
  writeReg(0x80, 0x01); writeReg(0xFF, 0x01); writeReg(0x00, 0x00);
  writeReg(0xFF, 0x06); writeReg(0x83, readReg(0x83) | 0x04);
  writeReg(0xFF, 0x07); writeReg(0x81, 0x01);
  writeReg(0x80, 0x01);
  writeReg(0x94, 0x6B); writeReg(0x83, 0x00);
  if (!waitStatus(0x83, 0xFF, 1, 500)) return 0;
  writeReg(0x83, 0x01);
  tmp = readReg(0x92);
  *count = tmp & 0x7F;
  *isAperture = (tmp >> 7) & 0x01;
  writeReg(0x81, 0x00); writeReg(0xFF, 0x06);
  writeReg(0x83, readReg(0x83) & ~0x04);
  writeReg(0xFF, 0x01); writeReg(0x00, 0x01);
  writeReg(0xFF, 0x00); writeReg(0x80, 0x00);
  return 1;
}

static uint8_t singleRefCalibration(uint8_t vhvInitByte) {
  writeReg(SYSRANGE_START, 0x01 | vhvInitByte);
  if (!waitStatus(RESULT_INTERRUPT_STATUS, 0x07, 1, 500)) return 0;
  writeReg(SYSTEM_INTERRUPT_CLEAR, 0x01);
  writeReg(SYSRANGE_START, 0x00);
  return 1;
}

// レジスタ番号と値のペア（デフォルトチューニング設定）
__code const uint8_t tuning[] = {
  0xFF,0x01, 0x00,0x00, 0xFF,0x00, 0x09,0x00, 0x10,0x00, 0x11,0x00,
  0x24,0x01, 0x25,0xFF, 0x75,0x00, 0xFF,0x01, 0x4E,0x2C, 0x48,0x00,
  0x30,0x20, 0xFF,0x00, 0x30,0x09, 0x54,0x00, 0x31,0x04, 0x32,0x03,
  0x40,0x83, 0x46,0x25, 0x60,0x00, 0x27,0x00, 0x50,0x06, 0x51,0x00,
  0x52,0x96, 0x56,0x08, 0x57,0x30, 0x61,0x00, 0x62,0x00, 0x64,0x00,
  0x65,0x00, 0x66,0xA0, 0xFF,0x01, 0x22,0x32, 0x47,0x14, 0x49,0xFF,
  0x4A,0x00, 0xFF,0x00, 0x7A,0x0A, 0x7B,0x00, 0x78,0x21, 0xFF,0x01,
  0x23,0x34, 0x42,0x00, 0x44,0xFF, 0x45,0x26, 0x46,0x05, 0x40,0x40,
  0x0E,0x06, 0x20,0x1A, 0x43,0x40, 0xFF,0x00, 0x34,0x03, 0x35,0x44,
  0xFF,0x01, 0x31,0x04, 0x4B,0x09, 0x4C,0x05, 0x4D,0x04, 0xFF,0x00,
  0x44,0x00, 0x45,0x20, 0x47,0x08, 0x48,0x28, 0x67,0x00, 0x70,0x04,
  0x71,0x01, 0x72,0xFE, 0x76,0x00, 0x77,0x00, 0xFF,0x01, 0x0D,0x01,
  0xFF,0x00, 0x80,0x01, 0x01,0xF8, 0xFF,0x01, 0x8E,0x01, 0x00,0x01,
  0xFF,0x00, 0x80,0x00
};

static uint8_t tofInit(void) {
  uint8_t spadCount, isAperture, firstSpad, enabled, i;
  uint8_t spadMap[6];

  if (!devicePresent()) return 0;
  if (readReg(0xC0) != 0xEE) return 0;            // モデルID確認

  // I/O を 2.8V モードに
  writeReg(VHV_CONFIG_PAD_SCL_SDA_EXTSUP, readReg(VHV_CONFIG_PAD_SCL_SDA_EXTSUP) | 0x01);

  writeReg(0x88, 0x00);
  writeReg(0x80, 0x01); writeReg(0xFF, 0x01); writeReg(0x00, 0x00);
  stopVariable = readReg(0x91);
  writeReg(0x00, 0x01); writeReg(0xFF, 0x00); writeReg(0x80, 0x00);

  writeReg(MSRC_CONFIG_CONTROL, readReg(MSRC_CONFIG_CONTROL) | 0x12);
  writeReg16(FINAL_RANGE_MIN_COUNT_RATE, 32);     // 0.25 MCPS (Q9.7形式)
  writeReg(SYSTEM_SEQUENCE_CONFIG, 0xFF);

  // リファレンス SPAD 設定
  if (!getSpadInfo(&spadCount, &isAperture)) return 0;
  readMulti(GLOBAL_CONFIG_SPAD_ENABLES_REF_0, spadMap, 6);
  writeReg(0xFF, 0x01);
  writeReg(DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
  writeReg(DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
  writeReg(0xFF, 0x00);
  writeReg(GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);
  firstSpad = isAperture ? 12 : 0;
  enabled = 0;
  for (i = 0; i < 48; i++) {
    if (i < firstSpad || enabled == spadCount)
      spadMap[i >> 3] &= ~(1 << (i & 7));
    else if ((spadMap[i >> 3] >> (i & 7)) & 0x01)
      enabled++;
  }
  writeMulti(GLOBAL_CONFIG_SPAD_ENABLES_REF_0, spadMap, 6);

  // チューニング設定
  for (i = 0; i < sizeof(tuning); i += 2) writeReg(tuning[i], tuning[i + 1]);

  // 測定完了で割り込みステータスを立てる
  writeReg(SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
  writeReg(GPIO_HV_MUX_ACTIVE_HIGH, readReg(GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10);
  writeReg(SYSTEM_INTERRUPT_CLEAR, 0x01);

  // ※タイミングバジェット再計算は省略（デフォルト設定のまま、約30ms/回）
  writeReg(SYSTEM_SEQUENCE_CONFIG, 0xE8);

  // キャリブレーション
  writeReg(SYSTEM_SEQUENCE_CONFIG, 0x01);
  if (!singleRefCalibration(0x40)) return 0;
  writeReg(SYSTEM_SEQUENCE_CONFIG, 0x02);
  if (!singleRefCalibration(0x00)) return 0;
  writeReg(SYSTEM_SEQUENCE_CONFIG, 0xE8);

  return 1;
}

static void tofStartContinuous(void) {
  writeReg(0x80, 0x01); writeReg(0xFF, 0x01); writeReg(0x00, 0x00);
  writeReg(0x91, stopVariable);
  writeReg(0x00, 0x01); writeReg(0xFF, 0x00); writeReg(0x80, 0x00);
  writeReg(SYSRANGE_START, 0x02);                 // 連続（back-to-back）測定
}

static uint8_t tofDataReady(void) {
  return (readReg(RESULT_INTERRUPT_STATUS) & 0x07) != 0;
}

static uint16_t tofReadMM(void) {
  uint16_t mm = readReg16(RESULT_RANGE_STATUS + 10);
  writeReg(SYSTEM_INTERRUPT_CLEAR, 0x01);
  return mm;
}

// =====================================================================
//  サーボ：Timer2 (Fsys/12) でパルス幅を計測して1発出力
// =====================================================================
static void servoPulse(uint16_t us) {
  // Fsys/12 のカウント数 = us * F_CPU / 12,000,000
  uint16_t ticks  = (uint16_t)(((uint32_t)us * (F_CPU / 100000UL)) / 120UL);
  uint16_t reload = (uint16_t)(0 - ticks);

  T2CON  = 0x00;                // 停止・16bitタイマ
  T2MOD &= ~bT2_CLK;            // Fsys/12
  TH2 = reload >> 8;   TL2 = reload & 0xFF;
  RCAP2H = reload >> 8; RCAP2L = reload & 0xFF;

  digitalWrite(SERVO_PIN, HIGH);
  TR2 = 1;
  while (!TF2) ;                // 割り込みが入っても幅はほぼ崩れない
  digitalWrite(SERVO_PIN, LOW);
  TR2 = 0;
  TF2 = 0;
}

static uint16_t distToPulse(uint16_t mm) {
  if (mm <= DIST_MIN_MM) return PULSE_MIN_US;
  if (mm >= DIST_MAX_MM) return PULSE_MAX_US;
  return PULSE_MIN_US +
         (uint16_t)(((uint32_t)(mm - DIST_MIN_MM) * (PULSE_MAX_US - PULSE_MIN_US))
                    / (DIST_MAX_MM - DIST_MIN_MM));
}

// =====================================================================
void setup() {
  i2c_pins_init();                  // SDA/SCL: High-Z 入力 / L駆動 のみ
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  delay(100);                       // センサ起動待ち
  sensorOK = tofInit();
  if (sensorOK) tofStartContinuous();
}

void loop() {
  uint32_t now = millis();

  // 測定データが出ていれば読む（ブロックしない）
  if (sensorOK && tofDataReady()) {
    uint16_t mm = tofReadMM();
    if (mm < 8000) {                // 8190/8191 は範囲外
      distanceMM  = mm;
      targetPulse = distToPulse(mm);
    }                               // 範囲外のときは直前の位置を保持
  }

  // 20ms ごとにサーボへパルス（少しずつ目標へ近づけてガタつきを抑える）
  if ((uint32_t)(now - lastPulseMs) >= SERVO_PERIOD_MS) {
    lastPulseMs = now;
    currentPulse = (uint16_t)(((uint32_t)currentPulse * 3 + targetPulse) / 4);
    servoPulse(currentPulse);
  }

  // 200ms ごとに USB シリアルへ表示
  if ((uint32_t)(now - lastPrintMs) >= 200) {
    lastPrintMs = now;
    if (!sensorOK) {
      USBSerial_println("ToF init failed");
    } else {
      USBSerial_print("dist(mm)=");
      USBSerial_print((uint16_t)distanceMM);
      USBSerial_print("  pulse(us)=");
      USBSerial_println((uint16_t)currentPulse);
    }
    USBSerial_flush();
  }
}
