// M5Atom Matrix + Atomic GPS Base(SD付き) + Unit CAN -> SD保存 + BLE(Nordic UART互換)
//  - GPS     : Atomic GPS Base  UART RX=G22 (GPS TXのみ。本体からGPSへの送信は不可)
//  - SD      : Atomic GPS Base  SPI SCK=G23 / MISO=G33 / MOSI=G19 (CSはハード固定)
//  - IMU     : Atom Matrix内蔵 MPU6886 (I2C SDA=G25, SCL=G21)
//  - ボタン  : Atom Matrix前面(画面)=G39 -> 長押し(1秒)=SD記録の開始/停止, 短押し=イベントマーカー(記録中のみ)
//  - CAN     : Unit CAN (G26/G32) リッスンオンリー。全フレームをSDに保存
// ログ行形式(SD/BLE共通):
//   G,ms,lat,lon,km/h,方位,衛星数,HDOP,yymmddhhmmss
//   C,ms,ID(hex),ext,DLC,データhex     I,ms,ax,ay,az[g],gx,gy,gz[dps]     E,ms,通番     R,ms,記録中(1/0),記録開始ms (BLEのみ。状態通知)
#include <Arduino.h>
#include "esp_log.h"
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <TinyGPSPlus.h>
#include <NimBLEDevice.h>
#include <Adafruit_NeoPixel.h>
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

// ===== 設定 =====
#define ENABLE_CAN   0           // 0=CAN未接続(GPS/IMU/SDのみ) / 1=CAN有効
#define CAN_RX_PIN   32          // 通信できなければ26/32を入れ替え
#define CAN_TX_PIN   26
#define CAN_BITRATE  500         // 125 / 250 / 500 / 1000 [kbps]
#define GPS_RX_PIN   22
#define GPS_BAUD     9600
#define SD_SCK_PIN   23
#define SD_MISO_PIN  33
#define SD_MOSI_PIN  19
#define IMU_SDA_PIN  25
#define IMU_SCL_PIN  21
#define IMU_RATE_HZ  50          // SD記録周期
#define BTN_PIN      39
#define LED_PIN      27
#define LED_COUNT    25
#define BLE_NAME     "M5Atom-GPS"
#define SEND_INTERVAL_MS_DEFAULT 50   // BLEへCAN最新値を送る周期(SDには全フレーム保存)

#define SVC_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  // PC -> Atom
#define TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  // Atom -> PC (notify)

// ===== 型・グローバル =====
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
Adafruit_NeoPixel led(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

struct CanRec  { uint32_t t; uint32_t id; uint8_t ext; uint8_t dlc; uint8_t d[8]; };
struct TextRec { char s[104]; };
QueueHandle_t canQ = nullptr, textQ = nullptr;

struct CanSlot { uint32_t id; bool ext; uint8_t dlc; uint8_t data[8]; uint32_t t; bool dirty; bool used; };
#define MAX_SLOTS 96
CanSlot slots[MAX_SLOTS];
portMUX_TYPE slotMux = portMUX_INITIALIZER_UNLOCKED;

NimBLECharacteristic *txChar = nullptr;
volatile bool bleConnected = false;
volatile uint16_t bleMtu = 23;

#define MAX_FILTER 32
uint32_t filterIds[MAX_FILTER];
int filterCount = 0;
uint32_t sendInterval = SEND_INTERVAL_MS_DEFAULT;
String outBuf;

volatile uint32_t canRxCount = 0, canDropCount = 0, textDropCount = 0;
File logFile;
volatile bool sdOk = false, sdErr = false, imuOk = false;   // sdOk=カード認識済み
volatile bool recOn = false;      // SD記録中(sdTaskが管理)
volatile int recReq = 0;          // 0=なし 1=開始要求 2=停止要求
volatile uint32_t recStartMs = 0;
volatile uint32_t flashColor = 0;
volatile int xferCmd = 0;          // BLE経由のSD取得要求 1=一覧 2=ダウンロード
char xferName[40] = "";
volatile bool xferBusy = false;
volatile uint32_t imuCnt = 0, imuFail = 0;   // IMU読み出し成功/失敗回数(診断用)
volatile uint32_t ackPkts = 0;      // ビューアから受信確認済みのパケット数(ダウンロード用ウィンドウ制御)
uint32_t pktSent = 0;
#define XFER_WINDOW 8         // 未確認のまま送れる最大パケット数
volatile uint32_t sdBytes = 0;
char logPath[40] = "";

struct ImuSample { float ax, ay, az, gx, gy, gz; uint32_t t; volatile bool fresh; } imuLatest;
volatile uint32_t evFlashUntil = 0;
int evCount = 0;

void logText(const char *s) {   // SD書込みキューへ(ブロックしない)
  if (!textQ) return;
  TextRec r;
  strncpy(r.s, s, sizeof(r.s) - 1);
  r.s[sizeof(r.s) - 1] = 0;
  if (xQueueSend(textQ, &r, 0) != pdTRUE) textDropCount++;
}

// ===== BLE =====
class SrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, ble_gap_conn_desc *d) override { bleConnected = true; s->updateConnParams(d->conn_handle, 6, 12, 0, 200); }
  void onDisconnect(NimBLEServer *s) override { bleConnected = false; bleMtu = 23; NimBLEDevice::startAdvertising(); }
  void onMTUChange(uint16_t mtu, ble_gap_conn_desc *) override { bleMtu = mtu; }
};

// コマンド: "F,0x123,0x456\n"=BLE送信IDフィルタ(引数なし=全通過) / "I,100\n"=BLE送信周期[ms]
//   "L\n"=SDログ一覧(応答 L,名前,サイズ ... L,END) / "D,S0001.log\n"=ログ取得(応答 D,BEGIN,名前,サイズ → 本文 → D,END)。記録中は不可
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c) override {
    String s = String(c->getValue().c_str()); s.trim();
    if (s.length() < 1) return;
    if (s[0] == 'F') {
      filterCount = 0;
      int p = s.indexOf(',');
      while (p >= 0 && filterCount < MAX_FILTER) {
        int q = s.indexOf(',', p + 1);
        String t = (q < 0) ? s.substring(p + 1) : s.substring(p + 1, q);
        t.trim();
        if (t.length()) filterIds[filterCount++] = strtoul(t.c_str(), nullptr, 0);
        p = q;
      }
    } else if (s[0] == 'A') {
      int p = s.indexOf(',');
      if (p > 0) ackPkts = strtoul(s.substring(p + 1).c_str(), nullptr, 10);
    } else if (s[0] == 'L') {
      xferCmd = 1;
    } else if (s[0] == 'D') {
      int p = s.indexOf(',');
      if (p > 0) { String nm = s.substring(p + 1); nm.trim(); strncpy(xferName, nm.c_str(), sizeof(xferName) - 1); xferName[sizeof(xferName) - 1] = 0; xferCmd = 2; }
    } else if (s[0] == 'I') {
      int p = s.indexOf(',');
      if (p > 0) { long v = s.substring(p + 1).toInt(); if (v >= 10 && v <= 2000) sendInterval = v; }
    }
  }
};

void bleInit() {
  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setMTU(247);
  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  NimBLEService *svc = srv->createService(SVC_UUID);
  txChar = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *rx = svc->createCharacteristic(RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID);
  adv->setScanResponse(true);
  adv->start();
}

void bleFlush() {
  if (!bleConnected || !txChar || outBuf.length() == 0) { if (!bleConnected) outBuf = ""; return; }
  size_t chunk = bleMtu > 3 ? bleMtu - 3 : 20;
  size_t pos = 0;
  while (pos < outBuf.length()) {
    size_t n = min(chunk, (size_t)outBuf.length() - pos);
    txChar->setValue((const uint8_t *)outBuf.c_str() + pos, n);
    txChar->notify();
    pos += n;
    delay(2);
  }
  outBuf = "";
}

// ===== CAN =====
#if ENABLE_CAN
bool canInit() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 128;
#if CAN_BITRATE == 1000
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
#elif CAN_BITRATE == 500
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
#elif CAN_BITRATE == 250
  twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
#else
  twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
#endif
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g, &t, &f) != ESP_OK) return false;
  return twai_start() == ESP_OK;
}

void canTask(void *) {   // 受信専用タスク: 全フレームをSDキューへ、BLE用に最新値表を更新
  twai_message_t m;
  for (;;) {
    if (twai_receive(&m, pdMS_TO_TICKS(20)) != ESP_OK) continue;
    if (m.rtr) continue;
    uint32_t t = millis();
    canRxCount++;
    CanRec r; r.t = t; r.id = m.identifier; r.ext = m.extd ? 1 : 0; r.dlc = m.data_length_code;
    memset(r.d, 0, 8); memcpy(r.d, m.data, 8);
    if (xQueueSend(canQ, &r, 0) != pdTRUE) canDropCount++;
    taskENTER_CRITICAL(&slotMux);
    int idx = -1, freeIdx = -1;
    for (int i = 0; i < MAX_SLOTS; i++) {
      if (slots[i].used) { if (slots[i].id == r.id && slots[i].ext == (bool)r.ext) { idx = i; break; } }
      else if (freeIdx < 0) freeIdx = i;
    }
    if (idx < 0 && freeIdx >= 0) { idx = freeIdx; slots[idx].used = true; slots[idx].id = r.id; slots[idx].ext = r.ext; }
    if (idx >= 0) { slots[idx].dlc = r.dlc; memcpy(slots[idx].data, r.d, 8); slots[idx].t = t; slots[idx].dirty = true; }
    taskEXIT_CRITICAL(&slotMux);
  }
}
#endif

bool passFilter(uint32_t id) {
  if (filterCount == 0) return true;
  for (int i = 0; i < filterCount; i++) if (filterIds[i] == id) return true;
  return false;
}

void canQueueDirty() {
  char line[64];
  for (int i = 0; i < MAX_SLOTS; i++) {
    CanSlot s;
    taskENTER_CRITICAL(&slotMux);
    s = slots[i];
    if (s.used && s.dirty) slots[i].dirty = false;
    taskEXIT_CRITICAL(&slotMux);
    if (!s.used || !s.dirty || !passFilter(s.id)) continue;
    int n = snprintf(line, sizeof(line), "C,%lu,%lX,%d,%d,", (unsigned long)s.t, (unsigned long)s.id, s.ext ? 1 : 0, s.dlc);
    for (int b = 0; b < s.dlc && b < 8; b++) n += snprintf(line + n, sizeof(line) - n, "%02X", s.data[b]);
    line[n++] = '\n'; line[n] = 0;
    outBuf += line;
  }
}

// ===== IMU (MPU6886) =====
#define MPU_ADDR 0x68
void mpuWrite(uint8_t reg, uint8_t v) { Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }
bool mpuRead(uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool imuInit() {
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 400000);
  uint8_t id = 0;
  if (!mpuRead(0x75, &id, 1)) return false;
  Serial.printf("MPU WHO_AM_I=0x%02X (MPU6886=0x19)\n", id);
  mpuWrite(0x6B, 0x80); delay(20);   // reset
  mpuWrite(0x6B, 0x01); delay(10);   // クロック選択
  mpuWrite(0x1C, 0x10);              // 加速度 ±8g
  mpuWrite(0x1B, 0x18);              // ジャイロ ±2000dps
  mpuWrite(0x1A, 0x01);              // DLPF
  mpuWrite(0x19, 0x00);
  mpuWrite(0x1D, 0x00);
  mpuWrite(0x6C, 0x00);
  delay(10);
  return id == 0x19;
}
void imuTask(void *) {
  TickType_t last = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / IMU_RATE_HZ);
  uint8_t b[14];
  char line[104];
  for (;;) {
    vTaskDelayUntil(&last, period);
    if (!mpuRead(0x3B, b, 14)) { imuFail++; continue; }
    imuCnt++;
    int16_t ax = (b[0] << 8) | b[1], ay = (b[2] << 8) | b[3], az = (b[4] << 8) | b[5];
    int16_t gx = (b[8] << 8) | b[9], gy = (b[10] << 8) | b[11], gz = (b[12] << 8) | b[13];
    uint32_t t = millis();
    imuLatest.ax = ax * (8.0f / 32768.0f); imuLatest.ay = ay * (8.0f / 32768.0f); imuLatest.az = az * (8.0f / 32768.0f);
    imuLatest.gx = gx * (2000.0f / 32768.0f); imuLatest.gy = gy * (2000.0f / 32768.0f); imuLatest.gz = gz * (2000.0f / 32768.0f);
    imuLatest.t = t; imuLatest.fresh = true;
    snprintf(line, sizeof(line), "I,%lu,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f\n", (unsigned long)t,
             imuLatest.ax, imuLatest.ay, imuLatest.az, imuLatest.gx, imuLatest.gy, imuLatest.gz);
    logText(line);
  }
}

// ===== SD =====
bool sdInit() {
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, -1);
  if (!SD.begin(-1, SPI, 20000000)) return false;   // CSはGPS Base側で固定
  if (SD.cardType() == CARD_NONE) return false;
  if (!SD.exists("/M5LOG")) SD.mkdir("/M5LOG");
  return true;
}

// 記録開始: /M5LOG/Sxxxx.log を新規作成(連番)
bool openNewLog() {
  int maxN = 0;
  File dir = SD.open("/M5LOG");
  if (dir) {
    File f = dir.openNextFile();
    while (f) {
      String nm = f.name();
      int sl = nm.lastIndexOf('/'); if (sl >= 0) nm = nm.substring(sl + 1);
      int n = 0;
      if (sscanf(nm.c_str(), "S%d.log", &n) == 1 && n > maxN) maxN = n;
      f.close();
      f = dir.openNextFile();
    }
    dir.close();
  }
  snprintf(logPath, sizeof(logPath), "/M5LOG/S%04d.log", maxN + 1);
  logFile = SD.open(logPath, FILE_WRITE);
  return (bool)logFile;
}

// ===== BLE経由のSDログ取得(一覧/ダウンロード) =====
bool bleSendRaw(const uint8_t *p, size_t n, bool windowed = false) {
  size_t chunk = bleMtu > 3 ? bleMtu - 3 : 20;
  size_t pos = 0;
  while (pos < n) {
    size_t m = min(chunk, n - pos);
    if (windowed) {   // 未確認パケットがウィンドウ分溜まったら、ビューアの確認(A,n)を待つ
      uint32_t w0 = millis();
      while (bleConnected && pktSent - ackPkts >= XFER_WINDOW) {
        if (millis() - w0 > 3000) return false;
        vTaskDelay(1);
      }
    }
    if (!bleConnected) return false;
    txChar->setValue(p + pos, m);
    txChar->notify();
    pktSent++;
    pos += m;
    if (!windowed) vTaskDelay(10);
  }
  return true;
}
void bleSendStr(const char *s) { bleSendRaw((const uint8_t *)s, strlen(s)); }

bool validLogName(const char *n) {
  size_t l = strlen(n);
  if (l < 5 || l > 30 || strcmp(n + l - 4, ".log") != 0) return false;
  for (size_t i = 0; i < l; i++) if (!(isalnum((unsigned char)n[i]) || n[i] == '_' || n[i] == '.' || n[i] == '-')) return false;
  return true;
}

void xferTask(void *) {
  static uint8_t buf[244];
  for (;;) {
    if (!xferCmd) { vTaskDelay(20); continue; }
    int cmd = xferCmd; xferCmd = 0;
    char name[40]; strncpy(name, xferName, sizeof(name)); name[sizeof(name) - 1] = 0;
    if (!sdOk) { bleSendStr("X,ERR,SDカード未認識\n"); continue; }
    if (recOn) { bleSendStr("X,ERR,記録中は取得できません(長押しで停止してください)\n"); continue; }
    xferBusy = true;
    vTaskDelay(100);   // loop側のBLE送信が終わるのを待つ
    char line[96];
    if (cmd == 1) {
      File dir = SD.open("/M5LOG");
      if (dir) {
        File f = dir.openNextFile();
        while (f) {
          String nm = f.name();
          int sl = nm.lastIndexOf('/'); if (sl >= 0) nm = nm.substring(sl + 1);
          if (!f.isDirectory() && validLogName(nm.c_str())) {
            snprintf(line, sizeof(line), "L,%s,%lu\n", nm.c_str(), (unsigned long)f.size());
            bleSendStr(line);
          }
          f.close();
          f = dir.openNextFile();
        }
        dir.close();
      }
      bleSendStr("L,END\n");
    } else if (cmd == 2) {
      if (!validLogName(name)) { bleSendStr("X,ERR,不正なファイル名\n"); xferBusy = false; continue; }
      char path[64]; snprintf(path, sizeof(path), "/M5LOG/%s", name);
      File f = SD.open(path, FILE_READ);
      if (!f) { bleSendStr("X,ERR,ファイルを開けません\n"); xferBusy = false; continue; }
      snprintf(line, sizeof(line), "D,BEGIN,%s,%lu\n", name, (unsigned long)f.size());
      bool ok = bleSendRaw((const uint8_t *)line, strlen(line));
      ackPkts = 0; pktSent = 0;   // 本文のパケット数を数え直す
      size_t chunk = bleMtu > 3 ? bleMtu - 3 : 20; if (chunk > sizeof(buf)) chunk = sizeof(buf);
      size_t total = f.size(), pos = 0; int fails = 0;
      while (ok && pos < total) {
        size_t want = min(chunk, total - pos);
        size_t n = f.read(buf, want);
        if (n == 0) {   // 読み出し失敗: 位置を戻して再試行(最大5回)
          if (++fails > 5) break;
          f.seek(pos); vTaskDelay(20);
          continue;
        }
        fails = 0;
        ok = bleSendRaw(buf, n, true);
        pos += n;
      }
      f.close();
      if (ok && pos == total) {
        snprintf(line, sizeof(line), "\nD,END,%lu\n", (unsigned long)pos);
        bleSendStr(line);
      } else if (ok) {
        snprintf(line, sizeof(line), "X,ERR,SD読み出し失敗 %lu/%lu byte\n", (unsigned long)pos, (unsigned long)total);
        bleSendStr(line);
      }
      Serial.printf("XFER %s sent=%lu/%lu\n", name, (unsigned long)pos, (unsigned long)total);
    }
    xferBusy = false;
  }
}

void sdTask(void *) {
  static char buf[4096];
  size_t n = 0;
  uint32_t lastWrite = millis(), lastFlush = millis();
  auto flushBuf = [&]() {
    if (n == 0) return;
    size_t w = logFile.write((const uint8_t *)buf, n);
    if (w != n) sdErr = true; else sdBytes += n;
    n = 0; lastWrite = millis();
  };
  for (;;) {
    if (recReq == 1) {
      recReq = 0;
      if (sdOk && !recOn && !xferBusy) {
        if (openNewLog()) {
          { TextRec dump; while (xQueueReceive(textQ, &dump, 0) == pdTRUE) {} }   // 押下前に溜まったIMU行を捨てる
          n = 0; sdBytes = 0; sdErr = false;
          recStartMs = millis();
          n += snprintf(buf + n, sizeof(buf) - n, "# M5Atom-GPS log v3 can=%d bitrate=%dk\nR,%lu,1,%lu\n", ENABLE_CAN, CAN_BITRATE,
                        (unsigned long)recStartMs, (unsigned long)recStartMs);
          recOn = true; lastWrite = lastFlush = millis();
          Serial.printf("REC START %s\n", logPath);
        } else { sdErr = true; Serial.println("REC START FAIL (file open)"); }
      }
    } else if (recReq == 2) {
      recReq = 0;
      if (recOn) {
        flushBuf(); logFile.flush(); logFile.close(); recOn = false;
        Serial.printf("REC STOP %s (%lu bytes)\n", logPath, (unsigned long)sdBytes);
      }
    }
    bool got = false;
    TextRec tr;
    while (xQueueReceive(textQ, &tr, 0) == pdTRUE) {
      got = true;
      if (!recOn) continue;
      size_t l = strlen(tr.s);
      if (n + l >= sizeof(buf)) flushBuf();
      memcpy(buf + n, tr.s, l); n += l;
    }
#if ENABLE_CAN
    CanRec r; int cnt = 0;
    while (cnt++ < 128 && xQueueReceive(canQ, &r, 0) == pdTRUE) {
      got = true;
      if (!recOn) continue;
      if (n + 64 >= sizeof(buf)) flushBuf();
      n += snprintf(buf + n, sizeof(buf) - n, "C,%lu,%lX,%d,%d,", (unsigned long)r.t, (unsigned long)r.id, r.ext, r.dlc);
      for (int b = 0; b < r.dlc && b < 8; b++) n += snprintf(buf + n, sizeof(buf) - n, "%02X", r.d[b]);
      buf[n++] = '\n';
    }
#endif
    if (recOn) {
      if (n >= 3072 || (n > 0 && millis() - lastWrite > 200)) flushBuf();
      if (millis() - lastFlush > 1000) { logFile.flush(); lastFlush = millis(); }   // 電源断でも最大1秒分の損失
    }
    vTaskDelay(got ? 1 : 5);
  }
}

// ===== LED / ボタン =====
// 1:GPS(赤=データ無/黄=未測位/緑=測位) 2:BLE(白=待機/青=接続) 3:CAN(消灯=無効/赤=未受信/緑=受信) 4:SD(黄=待機/緑=記録中/赤=異常) 5:IMU(緑/赤)
// 最下段が赤点滅=SD記録中。長押しで開始=全面緑フラッシュ / 停止=全面赤フラッシュ
void ledStatus() {
  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();
  if (millis() < evFlashUntil) {   // イベント押下時は全面白
    uint32_t fc = flashColor ? flashColor : led.Color(80, 80, 80);
    for (int i = 0; i < LED_COUNT; i++) led.setPixelColor(i, fc);
    led.show(); return;
  }
  bool fix = gps.location.isValid() && gps.location.age() < 3000;
  uint32_t c[5];
  c[0] = gps.charsProcessed() == 0 ? led.Color(60, 0, 0) : (fix ? led.Color(0, 60, 0) : led.Color(50, 35, 0));
  c[1] = bleConnected ? led.Color(0, 0, 80) : led.Color(30, 30, 30);
  c[2] = !ENABLE_CAN ? 0 : (canRxCount > 0 ? led.Color(0, 60, 0) : led.Color(60, 0, 0));
  c[3] = (sdOk && !sdErr) ? (recOn ? led.Color(0, 60, 0) : led.Color(40, 40, 0)) : led.Color(60, 0, 0);
  c[4] = imuOk ? led.Color(0, 60, 0) : led.Color(60, 0, 0);
  for (int i = 0; i < LED_COUNT; i++) led.setPixelColor(i, i < 5 ? c[i] : 0);
  // 記録中表示: 最下段(5行目)を赤く点滅(0.5秒周期)。待機中は消灯
  if (xferBusy) for (int i = 20; i < 25; i++) led.setPixelColor(i, led.Color(0, 0, 90));   // SD転送中=最下段青
  if (recOn && ((millis() / 500) % 2 == 0)) for (int i = 20; i < 25; i++) led.setPixelColor(i, led.Color(90, 0, 0));
  led.show();
}

void buttonPoll() {
  static bool prev = false, longDone = false;
  static uint32_t downAt = 0, lastEv = 0;
  bool now = digitalRead(BTN_PIN) == LOW;
  if (now && !prev) { downAt = millis(); longDone = false; }
  if (now && !longDone && millis() - downAt >= 1000) {   // 長押し: 記録 開始/停止
    longDone = true;
    if (!sdOk) { flashColor = led.Color(90, 40, 0); evFlashUntil = millis() + 600; Serial.println("REC: SD card not ready"); }
    else if (recOn) { recReq = 2; flashColor = led.Color(90, 0, 0); evFlashUntil = millis() + 500; }
    else if (xferBusy) { flashColor = led.Color(0, 0, 90); evFlashUntil = millis() + 600; Serial.println("REC: SD busy (transfer)"); }
    else { evCount = 0; recReq = 1; flashColor = led.Color(0, 90, 0); evFlashUntil = millis() + 500; }
  }
  if (!now && prev && !longDone && millis() - downAt > 30 && millis() - lastEv > 250) {   // 短押し: イベント(記録中のみ)
    if (recOn) {
      lastEv = millis();
      char line[40];
      snprintf(line, sizeof(line), "E,%lu,%d\n", (unsigned long)millis(), ++evCount);
      outBuf += line;
      logText(line);
      flashColor = 0; evFlashUntil = millis() + 300;
      Serial.printf("EVENT #%d\n", evCount);
    } else Serial.println("EVENT ignored (not recording; hold 1s to start)");
  }
  prev = now;
}

void setup() {
  Serial.begin(115200);
  esp_log_level_set("gpio", ESP_LOG_NONE);   // SD.begin(-1)(CS未使用)由来のgpioエラーログ洪水を抑止
  led.begin(); led.setBrightness(30);
  for (int i = 0; i < LED_COUNT; i++) led.setPixelColor(i, led.Color(40, 40, 40));
  led.show();
  Serial.println("boot: M5Atom-GPS v6");
  pinMode(BTN_PIN, INPUT);
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, -1);   // 送信ピンなし(G19はSDのMOSI)
  textQ = xQueueCreate(64, sizeof(TextRec));
  outBuf.reserve(2048);

  sdOk = sdInit();
  Serial.printf("SD: %s (ボタン長押し1秒で記録開始/停止)\n", sdOk ? "OK" : "FAIL(card missing / not FAT32?)");
  imuOk = imuInit();
  Serial.printf("IMU: %s\n", imuOk ? "OK" : "FAIL");
#if ENABLE_CAN
  canQ = xQueueCreate(2048, sizeof(CanRec));
  bool ok = canInit();
  Serial.printf("CAN init: %s (%d kbps, listen-only)\n", ok ? "OK" : "FAIL", CAN_BITRATE);
  if (ok) xTaskCreatePinnedToCore(canTask, "can", 4096, nullptr, 5, nullptr, 1);
#else
  Serial.println("CAN disabled (GPS/IMU/SD only)");
#endif
  xTaskCreatePinnedToCore(sdTask, "sd", 6144, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(xferTask, "xfer", 6144, nullptr, 2, nullptr, 1);
  if (imuOk) xTaskCreatePinnedToCore(imuTask, "imu", 3072, nullptr, 3, nullptr, 1);
  bleInit();
}

void loop() {
  while (gpsSerial.available()) gps.encode(gpsSerial.read());
  if (gps.location.isUpdated()) {
    char line[104];
    snprintf(line, sizeof(line), "G,%lu,%.6f,%.6f,%.1f,%.1f,%d,%.1f,%02d%02d%02d%02d%02d%02d\n",
             (unsigned long)millis(), gps.location.lat(), gps.location.lng(),
             gps.speed.kmph(), gps.course.deg(), (int)gps.satellites.value(), gps.hdop.hdop(),
             gps.date.year() % 100, gps.date.month(), gps.date.day(), gps.time.hour(), gps.time.minute(), gps.time.second());
    outBuf += line;
    logText(line);
  }
  buttonPoll();

  static uint32_t lastR = 0; static bool lastRec = false;
  if (recOn != lastRec || millis() - lastR >= 1000) {   // 記録状態をBLEで通知
    lastRec = recOn; lastR = millis();
    char line[48];
    snprintf(line, sizeof(line), "R,%lu,%d,%lu\n", (unsigned long)millis(), recOn ? 1 : 0, (unsigned long)recStartMs);
    outBuf += line;
  }

  static uint32_t lastSend = 0, lastImuBle = 0;
  if (millis() - lastSend >= sendInterval) {
    lastSend = millis();
#if ENABLE_CAN
    canQueueDirty();
#endif
    if (imuLatest.fresh && millis() - lastImuBle >= 100) {   // IMUは10HzでBLEへ(SDは全サンプル)
      lastImuBle = millis(); imuLatest.fresh = false;
      char line[80];
      snprintf(line, sizeof(line), "I,%lu,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f\n", (unsigned long)imuLatest.t,
               imuLatest.ax, imuLatest.ay, imuLatest.az, imuLatest.gx, imuLatest.gy, imuLatest.gz);
      outBuf += line;
    }
    if (xferBusy) outBuf = ""; else bleFlush();
  }
  ledStatus();

  static uint32_t lastDbg = 0;
  if (millis() - lastDbg > 5000) {
    lastDbg = millis();
    Serial.printf("gpsChars=%lu sentOK=%lu csumFail=%lu sats=%d fix=%d | sd=%d rec=%d err=%d bytes=%lu textDrop=%lu | canRx=%lu canDrop=%lu | imu=%lu/fail%lu | ble=%d ev=%d\n",
                  (unsigned long)gps.charsProcessed(), (unsigned long)gps.passedChecksum(), (unsigned long)gps.failedChecksum(),
                  (int)gps.satellites.value(), gps.location.isValid(), sdOk, recOn, sdErr, (unsigned long)sdBytes,
                  (unsigned long)textDropCount, (unsigned long)canRxCount, (unsigned long)canDropCount, (unsigned long)imuCnt, (unsigned long)imuFail, bleConnected, evCount);
  }
}
