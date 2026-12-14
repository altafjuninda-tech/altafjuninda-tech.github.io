#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ESP32Servo.h>

// --- UUID BLE (Samakan dengan kode web) ---
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// --- Konfigurasi Pin Aktuator, Sensor Voltase & Buzzer ---
const int PIN_BUZZER          = 15; // Kaki (+) passive buzzer di D15, kaki (-) di GND
const int PIN_SERVO_PINTU     = 12; // Kabel sinyal servo di D12
const int PIN_VOLTASE_BATERAI = 34; // Titik tengah pembagi tegangan (2 krem seri + 1 biru) di D34
const int PIN_RELAY_CHARGER   = 1;  // Pin IN relay charger HP di TX0 (GPIO 1) - Active-Low

// Logika Relay SRD-5VDC-SL-C (Active-Low)
const int RELAY_ON  = LOW;
const int RELAY_OFF = HIGH;

// Pengaturan Volume Passive Buzzer (0 - 127). 18 = lembut & sopan untuk di kelas
const int VOLUME_BUZZER = 18;

// Sudut Pintu Servo (Diperlebar ke 110° agar daun pintu menjauh dari sensor IR)
const int SUDUT_PINTU_TERTUTUP = 0;
const int SUDUT_PINTU_TERBUKA  = 110;
const unsigned long JEDA_TUTUP_SETELAH_JATUH_MS = 2000;

// Kalibrasi Pembacaan Baterai 2S3P (6.0V - 8.4V)
// R1 = 2x resistor krem 1kΩ seri (2kΩ), R2 = resistor pembagi di pin D34.
// Rasio terukur dari lapangan: 7.83V baterai -> 3.124V di pin ADC = 1:2.51
// (bukan 1:4 seperti asumsi awal). Faktor di bawah sudah dikalibrasi.
const float FAKTOR_PEMBAGI = 2.51f;
const float KALIBRASI_ADC  = 1.00f; // Ubah sedikit (mis. 0.98 - 1.02) bila perlu presisi ekstra

Servo servoPintu;

// --- Konfigurasi 4 Jalur & 4 Sensor IR Individual ---
const int JUMLAH_MOTOR = 4;

// Sensor 1 dipindah ke D2 karena D34 dipakai untuk baca voltase baterai
const int PINS_SENSOR_IR[JUMLAH_MOTOR] = {
  2,  // Sensor 1 (D2)  -> Motor 1
  35, // Sensor 2 (D35) -> Motor 2
  36, // Sensor 3 (VP)  -> Motor 3
  39  // Sensor 4 (VN)  -> Motor 4
};

const int KONDISI_TERDETEKSI = LOW;

// =========================================================================
// KALIBRASI ROLLER PULPEN BEKAS
// =========================================================================
const int LANGKAH_PER_PUTARAN = 4096;
const float PUTARAN_PER_RISOL_5CM = 1.9f;
const float PUTARAN_MAKS_40CM = 15.0f;

const int JEDA_ANTAR_LANGKAH_MS = 4;
const int JEDA_PINDAH_JALUR_MS = 400;
const int JEDA_ANTAR_RISOL_MS = 500;
const unsigned long BATAS_TUNGGU_SENSOR_KOSONG_MS = 1500;

const int PINS_MOTOR[JUMLAH_MOTOR][4] = {
  {23, 22, 21, 19}, // Motor 1
  {18, 5,  17, 16}, // Motor 2
  {4,  13, 32, 33}, // Motor 3
  {14, 27, 26, 25}  // Motor 4
};

const int STEP_SEQ[8][4] = {
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {0, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 0, 0, 1},
  {1, 0, 0, 1}
};

BLEServer *pServer = nullptr;
BLECharacteristic *pCharacteristic = nullptr;
bool deviceConnected = false;

bool jalurTersedia[JUMLAH_MOTOR] = {true, true, true, true};
long langkahTerpakai[JUMLAH_MOTOR] = {0, 0, 0, 0};

// =========================================================================
// STOK PER CONVEYOR (LANE)
// Setiap conveyor punya catatan stok sendiri. Kalau stok suatu jalur sudah 0,
// jalur itu langsung dilewati tanpa menunggu sensor IR timeout.
// =========================================================================
int stokJalur[JUMLAH_MOTOR] = {3, 3, 2, 2};

volatile int jumlahPesananDispense = 0;
volatile bool adaPesananDispense = false;
volatile bool adaResetStok = false;
volatile int targetRewindMotor = 0;
volatile bool adaNotifConnect = false;

volatile bool adaSetStok = false;
volatile int stokBaru[JUMLAH_MOTOR] = {0, 0, 0, 0};

bool statusChargerAktif = false;
unsigned long terakhirKirimVoltase = 0;

int hitungTotalStokJalur() {
  int total = 0;
  for (int i = 0; i < JUMLAH_MOTOR; i++) {
    total += stokJalur[i];
  }
  return total;
}

String teksStokJalur() {
  String teks = "STOK:";
  for (int i = 0; i < JUMLAH_MOTOR; i++) {
    teks += String(stokJalur[i]);
    if (i < JUMLAH_MOTOR - 1) teks += ",";
  }
  return teks;
}

// =========================================================================
// FUNGSI PASSIVE BUZZER LEMBUT (Ramah Kelas & Anti-Bocor Timer)
// =========================================================================
void mainkanNadaLembut(int frekuensiHz, int durasiMs) {
  if (frekuensiHz <= 0) {
    ledcWrite(PIN_BUZZER, 0);
    delay(durasiMs);
    return;
  }
  ledcChangeFrequency(PIN_BUZZER, frekuensiHz, 8);
  ledcWrite(PIN_BUZZER, VOLUME_BUZZER);
  delay(durasiMs);
  ledcWrite(PIN_BUZZER, 0);
}

void nadaMesinSiap() {
  mainkanNadaLembut(850, 50);
}

void nadaBluetoothTerhubung() {
  mainkanNadaLembut(950, 45);
  delay(30);
  mainkanNadaLembut(1250, 55);
}

void nadaPembayaranLunas() {
  mainkanNadaLembut(1047, 50);
  delay(25);
  mainkanNadaLembut(1319, 50);
  delay(25);
  mainkanNadaLembut(1568, 70);
}

void nadaMesinBerputar() {
  mainkanNadaLembut(650, 20);
}

void nadaRisolJatuh() {
  mainkanNadaLembut(1400, 50); // 1x bip singkat 50 ms
}

void nadaStokHabis() {
  mainkanNadaLembut(700, 70);
  delay(50);
  mainkanNadaLembut(520, 90);
}

void nadaRewindSelesai() {
  mainkanNadaLembut(1100, 45);
  delay(30);
  mainkanNadaLembut(950, 50);
}

// =========================================================================
// FUNGSI BACA VOLTASE BATERAI 2S3P (Pin D34)
// =========================================================================
float bacaVoltaseBaterai() {
  long totalMv = 0;
  for (int i = 0; i < 16; i++) {
    totalMv += analogReadMilliVolts(PIN_VOLTASE_BATERAI);
    delay(2);
  }
  float voltPin = (totalMv / 16.0f) / 1000.0f;
  return voltPin * FAKTOR_PEMBAGI * KALIBRASI_ADC;
}

// --- Fungsi Kontrol Pintu Servo Soft-Start ---
void gerakkanPintuBertahap(int sudutAwal, int sudutAkhir) {
  int langkah = (sudutAkhir > sudutAwal) ? 5 : -5;
  for (int pos = sudutAwal; pos != sudutAkhir; pos += langkah) {
    servoPintu.write(pos);
    delay(25);
    yield();
  }
  servoPintu.write(sudutAkhir);
  delay(200);
}

void bukaPintu() {
  gerakkanPintuBertahap(SUDUT_PINTU_TERTUTUP, SUDUT_PINTU_TERBUKA);
}

void tutupPintu() {
  gerakkanPintuBertahap(SUDUT_PINTU_TERBUKA, SUDUT_PINTU_TERTUTUP);
}

void kirimBLE(const String &pesan) {
  if (deviceConnected && pCharacteristic != nullptr) {
    pCharacteristic->setValue(pesan.c_str());
    pCharacteristic->notify();
  }
}

void matikanMotor(int idxMotor) {
  for (int p = 0; p < 4; p++) {
    digitalWrite(PINS_MOTOR[idxMotor][p], LOW);
  }
}

void matikanSemuaMotor() {
  for (int m = 0; m < JUMLAH_MOTOR; m++) {
    matikanMotor(m);
  }
}

void putarSatuLangkah(int idxMotor, int &seqIdx, bool maju) {
  for (int p = 0; p < 4; p++) {
    digitalWrite(PINS_MOTOR[idxMotor][p], STEP_SEQ[seqIdx][p]);
  }
  if (maju) {
    seqIdx = (seqIdx + 1) % 8;
  } else {
    seqIdx = (seqIdx + 7) % 8;
  }
  delay(JEDA_ANTAR_LANGKAH_MS);
  yield();
}

bool sensorJalurAktifTerpicu(int idxMotor) {
  int pinTarget = PINS_SENSOR_IR[idxMotor];
  if (digitalRead(pinTarget) != KONDISI_TERDETEKSI) {
    return false;
  }
  delay(8);
  return (digitalRead(pinTarget) == KONDISI_TERDETEKSI);
}

bool tungguSensorKosong(int idxMotor) {
  int pinTarget = PINS_SENSOR_IR[idxMotor];
  unsigned long mulaiTunggu = millis();
  while (digitalRead(pinTarget) == KONDISI_TERDETEKSI) {
    if (millis() - mulaiTunggu >= BATAS_TUNGGU_SENSOR_KOSONG_MS) {
      return false;
    }
    delay(10);
    yield();
  }
  return true;
}

bool dorongSatuRisol5Cm(int idxMotor) {
  long langkahBatas5Cm = (long)(LANGKAH_PER_PUTARAN * PUTARAN_PER_RISOL_5CM);
  long langkahBatasTotal40Cm = (long)(LANGKAH_PER_PUTARAN * PUTARAN_MAKS_40CM);

  if (langkahBatas5Cm < 1) langkahBatas5Cm = 1;

  long sisaLangkahConveyor = langkahBatasTotal40Cm - langkahTerpakai[idxMotor];
  if (sisaLangkahConveyor <= 0) {
    return false;
  }

  long batasLangkahSekarang = min(langkahBatas5Cm, sisaLangkahConveyor);
  int seqIdx = 0;

  if (!tungguSensorKosong(idxMotor)) {
    matikanMotor(idxMotor);
    return false;
  }

  nadaMesinBerputar();

  for (long langkah = 1; langkah <= batasLangkahSekarang; langkah++) {
    putarSatuLangkah(idxMotor, seqIdx, true);
    langkahTerpakai[idxMotor]++;

    if (sensorJalurAktifTerpicu(idxMotor)) {
      matikanMotor(idxMotor);
      nadaRisolJatuh();
      return true;
    }
  }

  matikanMotor(idxMotor);
  return false;
}

bool keluarkanSatuRisol() {
  for (int idx = 0; idx < JUMLAH_MOTOR; idx++) {
    // Jalur yang stoknya sudah 0 langsung dilewati tanpa menunggu sensor.
    if (!jalurTersedia[idx] || stokJalur[idx] <= 0) continue;

    if (dorongSatuRisol5Cm(idx)) {
      if (stokJalur[idx] > 0) stokJalur[idx]--;
      return true;
    } else {
      // Sensor tidak mendeteksi risol: anggap jalur ini kosong.
      jalurTersedia[idx] = false;
      stokJalur[idx] = 0;
      delay(JEDA_PINDAH_JALUR_MS);
    }
  }
  return false;
}

void prosesPesanan(int jumlah) {
  // Jeda sementara charger HP saat motor/servo bekerja agar tegangan baterai tetap stabil
  if (statusChargerAktif) {
    digitalWrite(PIN_RELAY_CHARGER, RELAY_OFF);
  }

  nadaPembayaranLunas();
  delay(120);

  kirimBLE("MULAI:" + String(jumlah));

  // Buka pintu terlebih dahulu dan tunggu getaran berhenti agar sensor IR sudah mati
  bukaPintu();
  delay(350);

  int berhasilKeluar = 0;
  for (int i = 1; i <= jumlah; i++) {
    if (hitungTotalStokJalur() <= 0) {
      nadaStokHabis();
      kirimBLE("HABIS");
      break;
    }

    kirimBLE("PROSES:" + String(i) + "/" + String(jumlah));
    servoPintu.write(SUDUT_PINTU_TERBUKA);

    if (keluarkanSatuRisol()) {
      berhasilKeluar++;
      kirimBLE(teksStokJalur());
      if (i < jumlah) {
        delay(JEDA_ANTAR_RISOL_MS);
      }
    } else {
      nadaStokHabis();
      kirimBLE("HABIS");
      break;
    }
  }

  matikanSemuaMotor();
  kirimBLE("SELESAI:" + String(berhasilKeluar) + "/" + String(jumlah));
  kirimBLE(teksStokJalur());

  if (berhasilKeluar > 0) {
    unsigned long mulaiTahan = millis();
    while (millis() - mulaiTahan < JEDA_TUTUP_SETELAH_JATUH_MS) {
      servoPintu.write(SUDUT_PINTU_TERBUKA);
      delay(20);
      yield();
    }
  }

  tutupPintu();

  // Kembalikan status charger HP jika sebelumnya sedang aktif mengecas
  if (statusChargerAktif) {
    digitalWrite(PIN_RELAY_CHARGER, RELAY_ON);
  }
}

void kembalikanSatuConveyorSesuaiPosisi(int idxMotor) {
  long langkahKembali = langkahTerpakai[idxMotor];
  long batasMaks40Cm = (long)(LANGKAH_PER_PUTARAN * PUTARAN_MAKS_40CM);

  if (langkahKembali > batasMaks40Cm) {
    langkahKembali = batasMaks40Cm;
  }

  if (langkahKembali <= 0) {
    jalurTersedia[idxMotor] = stokJalur[idxMotor] > 0;
    return;
  }

  kirimBLE("REWIND_PROSES:" + String(idxMotor + 1));

  int seqIdx = 0;
  for (long langkah = 1; langkah <= langkahKembali; langkah++) {
    putarSatuLangkah(idxMotor, seqIdx, false);
  }

  matikanMotor(idxMotor);
  langkahTerpakai[idxMotor] = 0;
  jalurTersedia[idxMotor] = stokJalur[idxMotor] > 0;
}

void prosesRewind(int target) {
  nadaMesinBerputar();
  if (target == 99) {
    for (int m = 0; m < JUMLAH_MOTOR; m++) {
      kembalikanSatuConveyorSesuaiPosisi(m);
      if (m < JUMLAH_MOTOR - 1) {
        delay(JEDA_PINDAH_JALUR_MS);
      }
    }
    nadaRewindSelesai();
    kirimBLE("REWIND_SELESAI:ALL");
  } else if (target >= 1 && target <= JUMLAH_MOTOR) {
    kembalikanSatuConveyorSesuaiPosisi(target - 1);
    nadaRewindSelesai();
    kirimBLE("REWIND_SELESAI:" + String(target));
  }
  matikanSemuaMotor();
  kirimBLE(teksStokJalur());
}

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    deviceConnected = true;
    adaNotifConnect = true;
  }

  void onDisconnect(BLEServer* pServer) override {
    deviceConnected = false;
    matikanSemuaMotor();
    BLEDevice::startAdvertising();
  }
};

class CharCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pCharacteristic) override {
    String perintah = String(pCharacteristic->getValue().c_str());
    perintah.trim();

    if (perintah.startsWith("DISPENSE_")) {
      int jumlah = perintah.substring(9).toInt();
      if (jumlah > 0 && !adaPesananDispense) {
        jumlahPesananDispense = jumlah;
        adaPesananDispense = true;
      }
    } else if (perintah.equalsIgnoreCase("RESET_STOK")) {
      adaResetStok = true;
    } else if (perintah.startsWith("SETSTOK:")) {
      // Format: SETSTOK:3,3,2,2
      String data = perintah.substring(8);
      int nilai[JUMLAH_MOTOR] = {0, 0, 0, 0};
      int idx = 0;
      int posisi = 0;
      while (idx < JUMLAH_MOTOR && posisi <= (int)data.length()) {
        int koma = data.indexOf(',', posisi);
        String potong = (koma == -1) ? data.substring(posisi) : data.substring(posisi, koma);
        potong.trim();
        int angka = potong.toInt();
        if (angka < 0) angka = 0;
        nilai[idx] = angka;
        idx++;
        if (koma == -1) break;
        posisi = koma + 1;
      }
      for (int i = 0; i < JUMLAH_MOTOR; i++) stokBaru[i] = nilai[i];
      adaSetStok = true;
    } else if (perintah.equalsIgnoreCase("REWIND_ALL")) {
      if (targetRewindMotor == 0) targetRewindMotor = 99;
    } else if (perintah.startsWith("REWIND_")) {
      int m = perintah.substring(7).toInt();
      if (m >= 1 && m <= JUMLAH_MOTOR && targetRewindMotor == 0) {
        targetRewindMotor = m;
      }
    } else if (perintah.equalsIgnoreCase("CHARGER_ON")) {
      statusChargerAktif = true;
      digitalWrite(PIN_RELAY_CHARGER, RELAY_ON);
      kirimBLE("CHARGER:ON");
    } else if (perintah.equalsIgnoreCase("CHARGER_OFF")) {
      statusChargerAktif = false;
      digitalWrite(PIN_RELAY_CHARGER, RELAY_OFF);
      kirimBLE("CHARGER:OFF");
    }
  }
};

void setup() {
  // Pin TX0 (GPIO 1) dipakai sebagai OUTPUT Relay Charger HP (bukan Serial Monitor)
  pinMode(PIN_RELAY_CHARGER, OUTPUT);
  digitalWrite(PIN_RELAY_CHARGER, RELAY_OFF);

  pinMode(PIN_VOLTASE_BATERAI, INPUT);

  for (int m = 0; m < JUMLAH_MOTOR; m++) {
    pinMode(PINS_SENSOR_IR[m], INPUT);
    for (int p = 0; p < 4; p++) {
      pinMode(PINS_MOTOR[m][p], OUTPUT);
      digitalWrite(PINS_MOTOR[m][p], LOW);
    }
  }

  // Sinkronkan status jalur dengan stok awal
  for (int i = 0; i < JUMLAH_MOTOR; i++) {
    jalurTersedia[i] = stokJalur[i] > 0;
  }

  delay(500);

  // 1. Jalankan Bluetooth BLE terlebih dahulu
  BLEDevice::init("VendingRisol_ESP32");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_WRITE_NR |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pCharacteristic->addDescriptor(new BLE2902());
  pCharacteristic->setCallbacks(new CharCallbacks());

  pService->start();
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  BLEDevice::startAdvertising();

  // 2. Pasang Servo di Timer 0 sebelum PWM Buzzer agar timer tidak bentrok
  ESP32PWM::allocateTimer(0);
  servoPintu.setPeriodHertz(50);
  servoPintu.attach(PIN_SERVO_PINTU, 500, 2400);
  tutupPintu();

  // 3. Baru pasang PWM Passive Buzzer
  ledcAttach(PIN_BUZZER, 1000, 8);
  ledcWrite(PIN_BUZZER, 0);

  nadaMesinSiap();
}

void loop() {
  if (adaNotifConnect) {
    adaNotifConnect = false;
    nadaBluetoothTerhubung();
    float voltAwal = bacaVoltaseBaterai();
    kirimBLE("BATT:" + String(voltAwal, 2));
    kirimBLE(teksStokJalur());
    terakhirKirimVoltase = millis();
  }

  // Kirim voltase baterai secara berkala setiap 10 detik saat terhubung
  if (deviceConnected && (millis() - terakhirKirimVoltase >= 10000)) {
    terakhirKirimVoltase = millis();
    float voltase = bacaVoltaseBaterai();
    kirimBLE("BATT:" + String(voltase, 2));
  }

  if (adaSetStok) {
    adaSetStok = false;
    for (int i = 0; i < JUMLAH_MOTOR; i++) {
      stokJalur[i] = stokBaru[i];
      jalurTersedia[i] = stokJalur[i] > 0;
    }
    nadaMesinSiap();
    kirimBLE(teksStokJalur());
  }

  if (adaResetStok) {
    adaResetStok = false;
    for (int i = 0; i < JUMLAH_MOTOR; i++) {
      jalurTersedia[i] = stokJalur[i] > 0;
    }
    matikanSemuaMotor();
    nadaMesinSiap();
    kirimBLE(teksStokJalur());
  }

  if (targetRewindMotor != 0) {
    int target = targetRewindMotor;
    targetRewindMotor = 0;
    prosesRewind(target);
  }

  if (adaPesananDispense) {
    int jumlah = jumlahPesananDispense;
    jumlahPesananDispense = 0;
    adaPesananDispense = false;

    prosesPesanan(jumlah);
  }

  delay(20);
}
