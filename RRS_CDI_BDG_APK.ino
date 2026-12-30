// RRS CDI BDG APK - ESP32-C3 SuperMini
// Pasangan aplikasi Android RRS CDI BDG.
// Bluetooth saja, WiFi tidak pernah dinyalakan.
// Setelah SAVE terverifikasi aplikasi melepas Bluetooth sendiri.
//
// Pinout mengikuti wiring asli:
// GPIO4 input pulser dari PC817 atas, aktif LOW, R10K dari 3.3 ke GPIO4
// GPIO5 output trigger ke PC817 bawah, aktif HIGH
// Board: ESP32C3 Dev Module, USB CDC On Boot: Enabled
//
// Perintah BLE / Serial:
// SET:1 SET:2 SET:3, MODE:2 MODE:4, LIM:11000, LIMTYPE:0/1/2 (Soft/Normal/Hold)
// TONJ:38 DIA:112, ADV:7000:31.5 (16 titik, 1000 sampai 16000, boleh setengah derajat)
// NAMA:HARIAN, SAVE, SAVE1, SAVE2, SAVE3, SAVEALL, HIST, CEK, GEJALA:1 sampai 5
// DEFAULT:1..3 mengembalikan setingan ke pabrik (nama, kurva, limiter)
// Balasan SAVE: OK:SAVE

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>

// ---------------------------------------------------------------------
// Pin & batas nilai
// ---------------------------------------------------------------------
#define PIN_PULSER  4
#define PIN_TRIGGER 5

// Batas wajar geometri tonjolan/magnet supaya hitungOffset() tidak
// pernah membagi dengan nol atau menghasilkan sudut yang tidak masuk akal.
#define TONJ_MIN_MM   5.0f
#define TONJ_MAX_MM   200.0f
#define DIA_MIN_MM    30.0f
#define DIA_MAX_MM    400.0f

// ---------------------------------------------------------------------
// Struktur & data setingan
// ---------------------------------------------------------------------
struct Setting {
  char nama[16];
  uint8_t mode;          // 2 atau 4
  uint16_t limiter;
  uint8_t limType;       // 0 Soft, 1 Normal, 2 Hold
  int16_t curve[2][16];  // [0]=2-tak [1]=4-tak, advance x10, titik 1000..16000
};

// Setelan pabrik. Dipakai saat boot pertama dan saat perintah DEFAULT:n.
const Setting PABRIK[3] = {
  {"Standar", 4, 10000, 0,
   {{120,160,200,240,270,290,300,300,290,280,260,240,220,200,180,160},
    {100,140,180,220,260,290,310,320,320,310,300,290,280,270,260,250}}},
  {"Turing", 4, 11500, 0,
   {{130,170,210,250,280,300,310,310,300,290,270,250,230,210,190,170},
    {110,150,190,230,270,300,320,330,330,320,310,300,290,280,270,260}}},
  {"Irit", 4, 9500, 0,
   {{100,140,180,220,250,270,280,280,270,260,240,220,200,180,160,140},
    {80,120,160,200,240,270,280,280,270,260,250,240,230,220,210,200}}}
};
Setting settings[3];   // diisi dari PABRIK lalu dari NVS saat boot

uint8_t setinganAktif = 0;
DRAM_ATTR int16_t curveAktif[16];
volatile uint16_t limiterAktif = 10000;
volatile uint8_t modeAktif = 4;
volatile uint8_t limTypeAktif = 0;

float panjangTonjolan = 38.0;
float diameterMagnet = 112.0;
volatile int offsetBelakangX10 = 389;
volatile int sudutAwalX10 = 389;

// ---------------------------------------------------------------------
// Status pulser & spark (dipakai bareng ISR)
// ---------------------------------------------------------------------
volatile uint32_t lastPulseUs = 0;
volatile uint32_t lastFallUs = 0;     // awal pulsa LOW (tonjolan masuk pulser)
volatile uint32_t lebarPulsaUs = 0;   // lebar pulsa LOW = lebar tonjolan dalam waktu
volatile uint32_t rpmNow = 0;
volatile int advanceX10Now = 0;
volatile uint32_t targetSparkUs = 0;
volatile bool sparkPending = false;
volatile bool mintaHistory = false;
volatile bool mintaCek = false;
volatile int mintaGejala = 0;

// ---------------------------------------------------------------------
// Pencatatan kesalahan (dicek di loop, bukan di ISR)
// ---------------------------------------------------------------------
#define ADV_LOW_RPM      3000    // di bawah ini dianggap putaran rendah
#define ADV_LOW_MAX_X10  200     // advance maks 20 derajat di putaran rendah
#define RUN_RPM          1500    // di atas ini dianggap mesin berputar
#define PULSER_LOST_US   300000UL // tanpa pulsa selama ini saat berputar = pulser hilang

struct ErrRec { uint32_t nomor; uint8_t kode; uint32_t rpm; int16_t advX10; };
ErrRec errHist[10];
uint8_t errJumlah = 0, errPosisi = 0;
uint32_t errNomor = 0, errAdvLastMs = 0, errOffLastMs = 0;
bool pulserSudahLapor = false;
volatile bool mintaErrCetak = false;

// ---------------------------------------------------------------------
// Batas aman advance per putaran (x10 derajat), tersimpan di NVS.
// Dijaga di ISR: advance tidak pernah melewati nilai ini.
// ---------------------------------------------------------------------
int16_t batasAktif[16];   // titik 1000..16000 rpm, default 35 derajat

static inline int16_t batasX10(uint32_t r) {
  int idx = (r <= 1000) ? 0 : (int)((r - 500) / 1000);
  if (idx > 15) idx = 15;
  int16_t b = batasAktif[idx];
  if (b > offsetBelakangX10) b = offsetBelakangX10; // tidak boleh melewati offset
  return b;
}

// ---------------------------------------------------------------------
// History
// ---------------------------------------------------------------------
struct Hist {
  uint32_t nomor;
  uint8_t setingan;
  uint8_t mode;
  uint16_t limiter;
  float tonj;
  float dia;
  int16_t offsetX10;
  int16_t advMaxX10;
};
Hist historyData[20];
uint8_t histJumlah = 0;
uint8_t histPosisi = 0;
uint32_t histNomor = 0;

// ---------------------------------------------------------------------
// BLE & tugas spark
// ---------------------------------------------------------------------
Preferences prefs;

void simpanBatas() {
  prefs.putBytes("batas", batasAktif, sizeof(batasAktif));
}
BLECharacteristic *pStatus = nullptr;
TaskHandle_t sparkTaskHandle = nullptr;
void kirimTeks(String teks);

// =======================================================================
// Geometri & kurva
// =======================================================================

void hitungOffset() {
  // Clamp dulu supaya diameterMagnet tidak pernah nol/negatif -> hindari
  // pembagian dengan nol yang bisa merusak offsetBelakangX10/sudutAwalX10.
  panjangTonjolan = constrain(panjangTonjolan, TONJ_MIN_MM, TONJ_MAX_MM);
  diameterMagnet  = constrain(diameterMagnet, DIA_MIN_MM, DIA_MAX_MM);

  float sudutTonjolan = panjangTonjolan / (3.14159f * diameterMagnet) * 360.0f;
  offsetBelakangX10 = (int)(sudutTonjolan * 10.0f);
  sudutAwalX10 = offsetBelakangX10;
}

void salinKeAktif() {
  limiterAktif = settings[setinganAktif].limiter;
  modeAktif = settings[setinganAktif].mode;
  limTypeAktif = settings[setinganAktif].limType;
  int mi = (modeAktif == 2) ? 0 : 1;
  memcpy(curveAktif, settings[setinganAktif].curve[mi], sizeof(curveAktif));
}

int IRAM_ATTR getAdvanceX10(uint32_t r) {
  if (r <= 1000) return curveAktif[0];
  if (r >= 16000) return curveAktif[15];
  uint32_t idx = (r - 1000) / 1000;
  uint32_t frac = (r - 1000) % 1000;
  int a = curveAktif[idx];
  int b = curveAktif[idx + 1];
  return a + (int)(((int32_t)(b - a) * (int32_t)frac) / 1000);
}

// =======================================================================
// Pulser (ISR) & eksekusi spark
// =======================================================================

void IRAM_ATTR onPulser() {
  uint32_t now = micros();
  // Sisi naik (pulsa selesai): ukur lebar tonjolan
  if (digitalRead(PIN_PULSER) == HIGH) {
    lebarPulsaUs = now - lastFallUs;
    return;
  }
  // Sisi turun (pulsa mulai): hitung RPM dan jadwalkan pengapian
  uint32_t period = now - lastPulseUs;
  if (lastPulseUs != 0 && period < 2800) return;
  lastPulseUs = now;
  lastFallUs = now;
  if (period > 250000) { rpmNow = 0; return; }

  uint32_t r = 60000000UL / period;
  rpmNow = r;
  int advX10 = (r < 600) ? 80 : getAdvanceX10(r);

  if (r > limiterAktif) {
    if (limTypeAktif == 2 && r <= (uint32_t)limiterAktif + 300) {
      if (advX10 > 100) advX10 = 100; // Hold: tahan dengan pengapian mundur
    } else {
      sparkPending = false;
      return; // Soft dan Normal: api dipotong di atas limiter
    }
  } else if (limTypeAktif == 0 && r > (uint32_t)limiterAktif - 500) {
    advX10 -= 100; // Soft: mundur dulu sebelum limiter
    if (advX10 < 0) advX10 = 0;
  }
  int16_t batas = batasX10(r);
  if (advX10 > batas) advX10 = batas;   // batas aman: tidak pernah dilewati
  advanceX10Now = advX10;

  int diffX10 = sudutAwalX10 - advX10;
  uint32_t delayUs = 0;
  if (diffX10 > 0) delayUs = ((uint32_t)diffX10 * period) / 3600UL;
  targetSparkUs = now + delayUs;
  sparkPending = true;

  BaseType_t hp = pdFALSE;
  vTaskNotifyGiveFromISR(sparkTaskHandle, &hp);
  if (hp) portYIELD_FROM_ISR();
}

void sparkTask(void *pv) {
  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (!sparkPending) continue;
    while (sparkPending && (int32_t)(micros() - targetSparkUs) < 0) {}
    if (sparkPending) {
      sparkPending = false;
      digitalWrite(PIN_TRIGGER, HIGH);
      delayMicroseconds(300);
      digitalWrite(PIN_TRIGGER, LOW);
    }
  }
}

// =======================================================================
// History & penyimpanan
// =======================================================================

int16_t advTerbesarX10(Setting &st) {
  int mi = (st.mode == 2) ? 0 : 1;
  int16_t m = 0;
  for (int i = 0; i < 16; i++) if (st.curve[mi][i] > m) m = st.curve[mi][i];
  return m;
}

void tambahHistory(uint8_t idx) {
  histNomor++;
  Hist h;
  h.nomor = histNomor;
  h.setingan = idx + 1;
  h.mode = settings[idx].mode;
  h.limiter = settings[idx].limiter;
  h.tonj = panjangTonjolan;
  h.dia = diameterMagnet;
  h.offsetX10 = offsetBelakangX10;
  h.advMaxX10 = advTerbesarX10(settings[idx]);
  historyData[histPosisi] = h;
  histPosisi = (histPosisi + 1) % 20;
  if (histJumlah < 20) histJumlah++;
  prefs.putBytes("hist", historyData, sizeof(historyData));
  prefs.putUChar("histn", histJumlah);
  prefs.putUChar("histp", histPosisi);
  prefs.putUInt("histno", histNomor);
}

void simpanSetingan(uint8_t idx) {
  char key[8];
  snprintf(key, sizeof(key), "set%u", idx + 1);
  prefs.putBytes(key, &settings[idx], sizeof(Setting));
  prefs.putFloat("tonj", panjangTonjolan);
  prefs.putFloat("dia", diameterMagnet);
  prefs.putUChar("aktif", setinganAktif);
  tambahHistory(idx);
  Serial.print("Setingan ");
  Serial.print(idx + 1);
  Serial.println(" tersimpan, masuk history");
  kirimTeks("OK:SAVE");
}

void muatSemua() {
  for (int i = 0; i < 3; i++) settings[i] = PABRIK[i];
  for (int i = 0; i < 16; i++) batasAktif[i] = 350;
  if (prefs.getBytesLength("batas") == sizeof(batasAktif))
    prefs.getBytes("batas", batasAktif, sizeof(batasAktif));
  for (int i = 0; i < 3; i++) {
    char key[8];
    snprintf(key, sizeof(key), "set%d", i + 1);
    if (prefs.getBytesLength(key) == sizeof(Setting))
      prefs.getBytes(key, &settings[i], sizeof(Setting));
  }
  panjangTonjolan = prefs.getFloat("tonj", 38.0);
  diameterMagnet = prefs.getFloat("dia", 112.0);
  setinganAktif = constrain(prefs.getUChar("aktif", 0), 0, 2);
  if (prefs.getBytesLength("hist") == sizeof(historyData))
    prefs.getBytes("hist", historyData, sizeof(historyData));
  histJumlah = prefs.getUChar("histn", 0);
  histPosisi = prefs.getUChar("histp", 0);
  histNomor = prefs.getUInt("histno", 0);
  hitungOffset();
  salinKeAktif();
}

// =======================================================================
// Output teks (Serial + BLE notify)
// =======================================================================

void kirimTeks(String teks) {
  Serial.println(teks);
  if (pStatus) {
    pStatus->setValue(teks.c_str());
    pStatus->notify();
  }
}

void cetakHistory() {
  if (histJumlah == 0) { kirimTeks("HIST kosong, belum ada simpan"); return; }
  int mulai = (histJumlah < 20) ? 0 : histPosisi;
  for (int n = 0; n < histJumlah; n++) {
    Hist &h = historyData[(mulai + n) % 20];
    char buf[120];
    snprintf(buf, sizeof(buf),
             "HIST #%lu SET%u MODE%u LIM%u TONJ%.0f DIA%.0f OFF%.1f ADVMAX%.1f",
             (unsigned long)h.nomor, h.setingan, h.mode, h.limiter,
             h.tonj, h.dia, h.offsetX10 / 10.0, h.advMaxX10 / 10.0);
    kirimTeks(String(buf));
    delay(40);
  }
}

void cetakCek() {
  int16_t advMaxX10 = advTerbesarX10(settings[setinganAktif]);
  char buf[120];
  snprintf(buf, sizeof(buf), "CEK SET%u %s LIM%u ADVMAX%.1f OFFSET%.1f",
           setinganAktif + 1, settings[setinganAktif].nama,
           limiterAktif, advMaxX10 / 10.0, offsetBelakangX10 / 10.0);
  kirimTeks(String(buf));
  if (advMaxX10 >= offsetBelakangX10)
    kirimTeks("PERHATIAN advance mentok offset, kurangi advance tertinggi");
  else
    kirimTeks("Advance tertinggi masih di bawah offset");
  if (curveAktif[0] > 180)
    kirimTeks("PERHATIAN advance langsam tinggi, risiko nendang balik");
  int lompatMax = 0;
  for (int i = 1; i < 16; i++) {
    int d = abs((int)curveAktif[i] - (int)curveAktif[i - 1]);
    if (d > lompatMax) lompatMax = d;
  }
  if (lompatMax > 60)
    kirimTeks("PERHATIAN lompatan kurva curam, haluskan titiknya");
  if (limiterAktif > 13000)
    kirimTeks("PERHATIAN limiter sangat tinggi, cek per klep dan stang seher");
  bool lewat = false;
  for (int i = 0; i < 16; i++)
    if (curveAktif[i] > batasX10(1000 + i * 1000)) lewat = true;
  if (lewat) kirimTeks("PERHATIAN ada titik kurva di atas batas aman, akan dipotong");
  kirimTeks("Referensi awal, ubah sedikit dan cek timing light serta busi");
}

void cetakGejala(int g) {
  if (g == 1) {
    kirimTeks("GEJALA susah hidup: turunkan advance 1000-2000 rpm 2-3 derajat");
    kirimTeks("Cek juga offset tonjolan dan tanda F timing light");
  } else if (g == 2) {
    kirimTeks("GEJALA brebet atas: cek rpm kena limiter atau tidak");
    kirimTeks("Coba mundurkan advance 9000 rpm ke atas 2 derajat");
  } else if (g == 3) {
    kirimTeks("GEJALA panas/ngelitik: mundurkan advance 5000-9000 rpm 2 derajat");
    kirimTeks("Jangan naikkan limiter, cek warna busi");
  } else if (g == 4) {
    kirimTeks("GEJALA tenaga atas kosong: majukan advance 7000-9000 rpm 1-2 derajat");
    kirimTeks("Pastikan advance tidak mentok offset");
  } else if (g == 5) {
    char buf[90];
    snprintf(buf, sizeof(buf), "GEJALA limiter cepat: naikkan LIM dari %u ke %u bertahap",
             limiterAktif, limiterAktif + 500);
    kirimTeks(String(buf));
  }
  kirimTeks("Setelah diubah tekan Simpan supaya masuk history");
}

void ubahKurva(uint16_t r, float adv) {
  int mi = (modeAktif == 2) ? 0 : 1;
  int idx = (int)lroundf(((float)r - 1000.0f) / 1000.0f);
  idx = constrain(idx, 0, 15);
  settings[setinganAktif].curve[mi][idx] =
      (int16_t)constrain((int)lroundf(adv * 10.0f), 0, 450);
  salinKeAktif();
}

// =======================================================================
// Parser perintah (Serial + BLE write)
// =======================================================================

void prosesPerintah(String s) {
  s.trim();
  String asli = s;
  s.toUpperCase();
  if (s.length() == 0) return;
  Serial.print("Perintah: ");
  Serial.println(s);

  if (s.startsWith("SET:")) {
    int n = constrain(s.substring(4).toInt(), 1, 3);
    setinganAktif = n - 1;
    salinKeAktif();
  } else if (s == "MODE:2" || s == "MODE:4") {
    settings[setinganAktif].mode = (s == "MODE:2") ? 2 : 4;
    salinKeAktif();
  } else if (s.startsWith("LIMTYPE:")) {
    settings[setinganAktif].limType = constrain(s.substring(8).toInt(), 0, 2);
    salinKeAktif();
  } else if (s.startsWith("LIM:")) {
    settings[setinganAktif].limiter = constrain(s.substring(4).toInt(), 4000, 16000);
    salinKeAktif();
  } else if (s.startsWith("TONJ:")) {
    panjangTonjolan = constrain(s.substring(5).toFloat(), TONJ_MIN_MM, TONJ_MAX_MM);
    hitungOffset();
  } else if (s.startsWith("DIA:")) {
    diameterMagnet = constrain(s.substring(4).toFloat(), DIA_MIN_MM, DIA_MAX_MM);
    hitungOffset();
  } else if (s.startsWith("ADV:")) {
    int p = s.indexOf(':', 4);
    if (p > 0) ubahKurva(s.substring(4, p).toInt(), s.substring(p + 1).toFloat());
  } else if (s.startsWith("NAMA:")) {
    String nama = asli.substring(5);
    nama.toCharArray(settings[setinganAktif].nama, 16);
  } else if (s == "SAVE") {
    simpanSetingan(setinganAktif);
  } else if (s == "SAVE1" || s == "SAVE2" || s == "SAVE3") {
    simpanSetingan(s.charAt(4) - '1');
  } else if (s == "SAVEALL") {
    for (int i = 0; i < 3; i++) simpanSetingan(i);
  } else if (s == "HIST") {
    mintaHistory = true;
  } else if (s == "CEK") {
    mintaCek = true;
  } else if (s.startsWith("GEJALA:")) {
    mintaGejala = constrain(s.substring(7).toInt(), 1, 5);
  } else if (s.startsWith("DEFAULT:")) {
    int n = s.substring(8).toInt();
    if (n >= 1 && n <= 3) {
      settings[n - 1] = PABRIK[n - 1];
      char key[8];
      snprintf(key, sizeof(key), "set%d", n);
      prefs.putBytes(key, &settings[n - 1], sizeof(Setting));
      if (n - 1 == setinganAktif) salinKeAktif();
      kirimTeks("OK:DEFAULT" + String(n));
    }
  } else if (s == "BATASRESET") {
    for (int i = 0; i < 16; i++) batasAktif[i] = 350;
    simpanBatas();
    kirimTeks("OK:BATASRESET");
  } else if (s.startsWith("BATAS:")) {
    int p = s.indexOf(':', 6);
    if (p > 0) {
      int idx = constrain((int)lroundf((s.substring(6, p).toFloat() - 1000.0f) / 1000.0f), 0, 15);
      batasAktif[idx] = constrain((int)lroundf(s.substring(p + 1).toFloat() * 10.0f), 0, 450);
      simpanBatas();
      kirimTeks("OK:BATAS");
    }
  } else if (s == "ERR") {
    mintaErrCetak = true;
  } else if (s == "ERRCLR") {
    errJumlah = 0;
    errPosisi = 0;
    kirimTeks("ERR: riwayat dihapus");
  }
}

class CmdCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    prosesPerintah(String(c->getValue().c_str()));
  }
};

// =======================================================================
// Fungsi pencatatan kesalahan
const char* namaErr(uint8_t k) {
  switch (k) {
    case 1: return "ADV_TINGGI";
    case 2: return "PULSER_HILANG";
    case 3: return "ADV_MENTOK_OFFSET";
  }
  return "?";
}

void catatErr(uint8_t kode, uint32_t r, int16_t adv) {
  errNomor++;
  errHist[errPosisi].nomor = errNomor;
  errHist[errPosisi].kode = kode;
  errHist[errPosisi].rpm = r;
  errHist[errPosisi].advX10 = adv;
  errPosisi = (errPosisi + 1) % 10;
  if (errJumlah < 10) errJumlah++;
  char buf[100];
  snprintf(buf, sizeof(buf), "ERR:%s RPM:%lu ADV:%.1f",
           namaErr(kode), (unsigned long)r, adv / 10.0);
  kirimTeks(String(buf));
}

void cekError() {
  uint32_t now = millis();
  uint32_t r = rpmNow;
  int16_t adv = advanceX10Now;
  uint32_t umurPulsa = micros() - lastPulseUs;

  // 1. Advance terlalu tinggi di putaran rendah
  if (r > 0 && r < ADV_LOW_RPM && adv > ADV_LOW_MAX_X10 && now - errAdvLastMs > 2000) {
    errAdvLastMs = now;
    catatErr(1, r, adv);
  }
  // 2. Advance mentok offset tonjolan
  if (r > 0 && adv >= offsetBelakangX10 && now - errOffLastMs > 2000) {
    errOffLastMs = now;
    catatErr(3, r, adv);
  }
  // 3. Pulser hilang: pulsa berhenti mendadak saat RPM terakhir sudah tinggi
  if (umurPulsa < 50000UL) pulserSudahLapor = false;
  if (!pulserSudahLapor && umurPulsa > PULSER_LOST_US && umurPulsa < 2000000UL && r >= RUN_RPM) {
    pulserSudahLapor = true;
    catatErr(2, r, adv);
  }
}

void cetakErr() {
  if (errJumlah == 0) { kirimTeks("ERR kosong, belum ada kejadian"); return; }
  int mulai = (errJumlah < 10) ? 0 : errPosisi;
  for (int n = 0; n < errJumlah; n++) {
    ErrRec &e = errHist[(mulai + n) % 10];
    char buf[120];
    snprintf(buf, sizeof(buf), "ERRLOG #%lu %s RPM:%lu ADV:%.1f",
             (unsigned long)e.nomor, namaErr(e.kode),
             (unsigned long)e.rpm, e.advX10 / 10.0);
    kirimTeks(String(buf));
    delay(40);
  }
}

// =======================================================================
// Setup & loop
// =======================================================================

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIGGER, OUTPUT);
  digitalWrite(PIN_TRIGGER, LOW);
  pinMode(PIN_PULSER, INPUT);

  prefs.begin("rrscdi", false);
  muatSemua();

  xTaskCreatePinnedToCore(sparkTask, "spark", 2048, NULL, 10, &sparkTaskHandle, 0);
  attachInterrupt(digitalPinToInterrupt(PIN_PULSER), onPulser, CHANGE);

  // Bluetooth saja. WiFi tidak dinyalakan sama sekali.
  BLEDevice::init("RRS CDI BDG");
  BLEServer *server = BLEDevice::createServer();
  BLEService *service = server->createService("4fafc201-1fb5-459e-8fcc-c5c9c331914b");
  pStatus = service->createCharacteristic(
    "beb5483e-36e1-4688-b7f5-ea07361b26a8",
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pStatus->addDescriptor(new BLE2902());
  BLECharacteristic *pCmd = service->createCharacteristic(
    "beb5483e-36e1-4688-b7f5-ea07361b26a9",
    BLECharacteristic::PROPERTY_WRITE);
  pCmd->setCallbacks(new CmdCallback());
  service->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(service->getUUID());
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();

  Serial.println("RRS CDI BDG APK siap, Bluetooth saja WiFi OFF");
}

void loop() {
  if (Serial.available()) prosesPerintah(Serial.readStringUntil('\n'));
  if (mintaHistory) { mintaHistory = false; cetakHistory(); }
  if (mintaCek) { mintaCek = false; cetakCek(); }
  if (mintaGejala > 0) { int g = mintaGejala; mintaGejala = 0; cetakGejala(g); }
  if (mintaErrCetak) { mintaErrCetak = false; cetakErr(); }
  cekError();

  static uint32_t lastNotify = 0;
  if (millis() - lastNotify >= 200) {
    lastNotify = millis();
    if (micros() - lastPulseUs > 500000) {
      rpmNow = 0;
      advanceX10Now = 0;
    }
    char buf[120];
    // Derajat tonjolan terukur = lebar pulsa / periode putaran x 360
    float tonjD = 0;
    uint32_t periodeUs = (rpmNow > 0) ? 60000000UL / rpmNow : 0;
    uint32_t lebar = lebarPulsaUs;
    if (periodeUs > 0 && lebar < periodeUs) tonjD = lebar * 360.0f / periodeUs;
    snprintf(buf, sizeof(buf), "RPM:%lu,BAT:0.0,ADV:%.1f,LIM:%u,MODE:%u,SET:%u,TONJD:%.1f",
             (unsigned long)rpmNow, advanceX10Now / 10.0,
             limiterAktif, modeAktif, setinganAktif + 1, tonjD);
    if (pStatus) {
      pStatus->setValue(buf);
      pStatus->notify();
    }
  }
  delay(10);
}
