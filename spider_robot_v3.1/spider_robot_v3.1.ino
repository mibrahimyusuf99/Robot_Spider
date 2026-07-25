/* ============================================================
 * SPIDER ROBOT V3.1
 * ------------------------------------------------------------
 * Maker  : Muhammad Ibrahim Yusuf (10824006)
 * Version: 3.1
 * Board  : ESP32 (Dev Module) - DOIT ESP32 DEVKIT V1
 * Servo  : 8x SG90
 * Sensor : HC-SR04 (trigPin 4, echoPin 16)
 * OLED   : SSD1306 128x32 I2C (SDA 21, SCL 22)
 * ------------------------------------------------------------
 * PIN YANG DIPAKAI
 * ------------------------------------------------------------
 *  Servo (paha/lutut, 8x SG90):
 *    Paha  Depan Kanan     -> GPIO 13
 *    Lutut Depan Kanan     -> GPIO 12
 *    Paha  Depan Kiri      -> GPIO 14
 *    Lutut Depan Kiri      -> GPIO 27
 *    Paha  Belakang Kanan  -> GPIO 26
 *    Lutut Belakang Kanan  -> GPIO 25
 *    Paha  Belakang Kiri   -> GPIO 33
 *    Lutut Belakang Kiri   -> GPIO 32
 *
 *  Sensor Ultrasonik HC-SR04:
 *    Trig -> GPIO 4
 *    Echo -> GPIO 16  (dibaca via interrupt, bukan pulseIn())
 *
 *  OLED SSD1306 128x32 (I2C):
 *    SDA -> GPIO 21
 *    SCL -> GPIO 22
 *    Alamat I2C: 0x3C
 * ------------------------------------------------------------
 * CATATAN VCC / POWER
 * ------------------------------------------------------------
 *  - ESP32       : 5V (VIN) / 3.3V logic, dari sumber power terpisah
 *                  dari servo (mis. via USB atau regulator sendiri).
 *  - Servo SG90  : disuplai dari STEP-DOWN 5V 3A TERPISAH (bukan dari
 *                  pin 5V/VIN ESP32). Ini penting - servo ditarik
 *                  langsung dari step-down khusus untuk menghindari
 *                  brownout-reset ESP32 saat banyak servo gerak
 *                  bersamaan. GND step-down HARUS disatukan (common
 *                  ground) dengan GND ESP32.
 *  - HC-SR04     : VCC 3.3V, GND common ground dengan ESP32.
 *  - OLED SSD1306: VCC 3.3V (sebagian modul toleran 5V, cek datasheet
 *                  modul yang dipakai), GND common ground.
 * ------------------------------------------------------------
 * ============================================================ */

#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

const char* ssid = "wifi_ssid";       
const char* password = "wifi_pass"; 

WebServer server(80);

// Pin Ultrasonik
const int trigPin = 4;  
const int echoPin = 16; 

// ====== BACA ECHO PAKAI INTERRUPT (bukan pulseIn) ======
volatile unsigned long echoMulai = 0;
volatile unsigned long echoDurasi = 0;
volatile bool echoSelesai = false;

void IRAM_ATTR echoISR() {
  if (digitalRead(echoPin) == HIGH) {
    echoMulai = micros();
  } else {
    echoDurasi = micros() - echoMulai;
    echoSelesai = true;
  }
}

// ====== OLED SSD1306 (I2C) - 0.91 inch, 128x32 ======
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32
#define OLED_RESET    -1
#define SDA_PIN 21
#define SCL_PIN 22
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Deklarasi Servo (SG90)
Servo servoPahaDk, servoLututDk; // Depan Kanan
Servo servoPahaDi, servoLututDi; // Depan Kiri
Servo servoPahaBk, servoLututBk; // Belakang Kanan
Servo servoPahaBi, servoLututBi; // Belakang Kiri

// ====== KONSTANTA SUDUT SERVO (kalibrasi di sini saja) ======
const int SUDUT_NETRAL   = 90;
const int SUDUT_PAHA_MAJU  = 75;  // paha terangkat ke depan
const int SUDUT_PAHA_MUNDUR = 105; // paha terangkat ke belakang
// Langkah pendek untuk sisi dalam saat belok
const int SUDUT_PAHA_MAJU_PENDEK   = 80;
const int SUDUT_PAHA_MUNDUR_PENDEK = 100;
const int SUDUT_LUTUT_ANGKAT = 65;  // lutut terangkat (kaki naik)
const int SUDUT_LUTUT_TURUN  = 130; // lutut turun (kaki menapak/merunduk)
const int JEDA_LANGKAH_MS = 150;
const int JEDA_ANTAR_SERVO_MS = 25; // jeda antar 1 servo ke servo berikutnya di dalam 1 langkah gait

// Status Mode Robot
bool autoMode = false;
bool sedangBergerak = false; // guard anti-reentrancy

// Jarak ultrasonik terakhir yang terbaca (cm) - dibaca terus-menerus di
// loop() terlepas dari mode apapun, supaya bisa dipantau lewat Serial
// Monitor dan ditampilkan di halaman web kapan saja.
long jarakTerakhir = 999;
unsigned long waktuBacaJarakTerakhir = 0;
const int INTERVAL_BACA_JARAK_MS = 1000; // seberapa sering sensor dibaca (ms) - dinaikkan dari 300ms

// ====== DAFTAR SERVO UNTUK MODE KALIBRASI ======
// Urutan id 0-7 dipakai di halaman /kalibrasi dan endpoint /set_servo
Servo* daftarServo[8] = {
  &servoPahaDk, &servoLututDk,   // 0, 1
  &servoPahaDi, &servoLututDi,   // 2, 3
  &servoPahaBk, &servoLututBk,   // 4, 5
  &servoPahaBi, &servoLututBi    // 6, 7
};
const char* namaServo[8] = {
  "Paha Depan Kanan", "Lutut Depan Kanan",
  "Paha Depan Kiri",  "Lutut Depan Kiri",
  "Paha Belakang Kanan", "Lutut Belakang Kanan",
  "Paha Belakang Kiri",  "Lutut Belakang Kiri"
};
int sudutServoSaatIni[8] = {90, 90, 90, 90, 90, 90, 90, 90};

// Nama 4 kaki (dipakai di halaman /cek_kaki). Urutan ini match dengan
// pasangan (paha,lutut) di daftarServo: leg*2 = paha, leg*2+1 = lutut
const char* namaKaki[4] = {
  "Depan Kanan", "Depan Kiri", "Belakang Kanan", "Belakang Kiri"
};

// ====== FLAG INVERT PER SERVO ======
// Hasil tes di halaman /cek_kaki (bukan pola global kanan/kiri, tapi
// campuran per servo - karena mounting fisik tiap servo beda-beda):
//   Paha  Depan Kanan    : normal
//   Lutut Depan Kanan    : normal
//   Paha  Depan Kiri     : TERBALIK
//   Lutut Depan Kiri     : TERBALIK
//   Paha  Belakang Kanan : normal
//   Lutut Belakang Kanan : TERBALIK
//   Paha  Belakang Kiri  : TERBALIK
//   Lutut Belakang Kiri  : normal
// Urutan array ini SAMA dengan daftarServo/namaServo (index 0-7).
const bool invertServo[8] = {
  false, false,   // Paha Dk, Lutut Dk
  true,  true,    // Paha Di, Lutut Di
  false, true,    // Paha Bk, Lutut Bk
  true,  false    // Paha Bi, Lutut Bi
};

// Ubah "sudut logis" (yang dipakai di seluruh kode: gait, kalibrasi, cek kaki)
// jadi "sudut fisik" yang benar-benar dikirim ke servo, sesuai arah mounting-nya.
// Dicerminkan dari 90 (netral) agar SUDUT_NETRAL tetap 90 di kedua arah.
int sudutFisik(int sudutLogis, bool invert) {
  return invert ? (180 - sudutLogis) : sudutLogis;
}

// Tulis 1 servo (index 0-7, sama seperti daftarServo) pakai sudut LOGIS.
// Fungsi ini otomatis handle invert + update tampilan sudut di web.
void tulisServoLogis(int idx, int sudutLogis) {
  sudutLogis = constrain(sudutLogis, 0, 180);
  daftarServo[idx]->write(sudutFisik(sudutLogis, invertServo[idx]));
  sudutServoSaatIni[idx] = sudutLogis;
}

// Gerakkan 8 servo untuk 1 langkah gait, Tiap servo diberi jeda (JEDA_ANTAR_SERVO_MS)
void setSemuaServo(int pdk, int ldk, int pdi, int ldi, int pbk, int lbk, int pbi, int lbi) {
  tulisServoLogis(0, pdk);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(1, ldk);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(2, pdi);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(3, ldi);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(4, pbk);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(5, lbk);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(6, pbi);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
  tulisServoLogis(7, lbi);  delayNonBlocking(JEDA_ANTAR_SERVO_MS);
}

// Delay yang tetap membiarkan web server merespon
void delayNonBlocking(int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    server.handleClient();
    delay(5);
  }
}

// Tampilkan info IP di OLED saat pertama kali nyala
void tampilkanInfoOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("SPIDER ROBOT");
  display.println("WiFi: " + String(ssid));
  display.print("IP: ");
  display.println(WiFi.localIP());
  display.display();
}

// Tampilkan status "menyambung..." di OLED selagi menunggu koneksi WiFi
void tampilkanStatusMenyambung() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Menyambung ke WiFi:");
  display.println(ssid);
  display.display();
}

// Update status mode di OLED (dipanggil saat toggle mode)
void updateStatusOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.print("IP: ");
  display.println(WiFi.localIP());
  display.println("");
  display.setTextSize(2);
  display.print("Mode: ");
  display.println(autoMode ? "AUTO" : "MANU");
  display.display();
}

// Update tampilan jarak saat auto mode berjalan (dipanggil dari loop)
void updateJarakOLED(long jarak) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Mode: AUTO");
  display.setTextSize(2);
  display.print(jarak);
  display.println(" cm");
  display.display();
}

// Fungsi membaca jarak ultrasonik (dalam cm), pakai interrupt di echoPin
long bacaJarak() {
  const int MAX_PERCOBAAN_BACA = 3;
  const unsigned long MIN_DURASI_VALID_US = 60;

  for (int percobaan = 0; percobaan < MAX_PERCOBAAN_BACA; percobaan++) {
    echoSelesai = false;

    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long waktuMulaiTunggu = millis();
    while (!echoSelesai && (millis() - waktuMulaiTunggu) < 30) {
      // nunggu echoISR selesai nyatet durasi pulsa, maksimal 30ms
    }

    if (echoSelesai && echoDurasi >= MIN_DURASI_VALID_US) {
      return echoDurasi * 0.034 / 2; // berhasil & masuk akal, langsung kembalikan
    }
    delay(10); // jeda kecil sebelum coba lagi (HC-SR04 butuh jeda antar trigger)
  }

  return 999; // gagal terus setelah beberapa percobaan (timeout ATAU cuma noise)
}

// Endpoint AJAX - dipanggil dari halaman web tiap 1 detik buat update
// tampilan jarak ultrasonik secara live tanpa reload halaman.
void handleJarak() {
  server.send(200, "text/plain", String(jarakTerakhir));
}

// Tampilan Web Server dengan tombol Mode
void handleRoot() {
  String html = "<html><head><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  html += "<style>body{text-align:center; font-family:Arial; background:#222; color:#fff;}";
  html += ".btn{display:inline-block; width:120px; padding:15px; margin:10px; font-size:16px; font-weight:bold; color:#fff; background:#007BFF; border:none; border-radius:8px; cursor:pointer;}";
  html += ".btn-mode{background:#28a745; width:260px;} .btn-kalibrasi{background:#6f42c1; width:260px;} .btn-cekkaki{background:#fd7e14; width:260px;} .btn-selebrasi{width:260px;} .btn:active, .btn-mode:active, .btn-kalibrasi:active, .btn-cekkaki:active, .btn-selebrasi:active{background:#444;}";
  html += ".jarak-label{font-weight:bold; color:#17a2b8; font-size:20px;}</style>";
  // JS: ambil nilai jarak ultrasonik tiap 1 detik dari /jarak (AJAX), tanpa reload halaman
  html += "<script>";
  html += "function updateJarak(){fetch('/jarak').then(r=>r.text()).then(t=>{document.getElementById('jarakNow').innerText=t;}).catch(e=>{});}";
  html += "setInterval(updateJarak, 1000); window.onload = updateJarak;";
  html += "</script>";
  html += "</head><body>";
  html += "<h1>SPIDER ROBOT V3</h1>";
  html += "<p>Mode Saat Ini: " + String(autoMode ? "<b>OTOMATIS</b>" : "<b>MANUAL</b>") + "</p>";
  html += "<p>Jarak Ultrasonik: <span class='jarak-label' id='jarakNow'>" + String(jarakTerakhir) + "</span> cm</p>";

  html += "<button class='btn btn-mode' onclick=\"location.href='/toggle_mode'\">GANTI KE MODE " + String(autoMode ? "MANUAL" : "AUTO") + "</button><br><br>";

  if (!autoMode) {
    html += "<button class='btn' onclick=\"location.href='/maju'\">MAJU</button><br>";
    html += "<button class='btn' onclick=\"location.href='/kiri'\">KIRI</button>";
    html += "<button class='btn' onclick=\"location.href='/diam'\">DIAM</button>";
    html += "<button class='btn' onclick=\"location.href='/kanan'\">KANAN</button><br>";
    html += "<button class='btn' onclick=\"location.href='/mundur'\">MUNDUR</button>";

    // --- Tombol selebrasi (hanya tampil di mode manual) ---
    html += "<br><br><button class='btn btn-selebrasi' style='background:#e83e8c;' onclick=\"location.href='/wave_tangan'\">WAVE TANGAN (x2)</button><br>";
    html += "<button class='btn btn-selebrasi' style='background:#20c997;' onclick=\"location.href='/duduk'\">DUDUK 3 DETIK</button>";
  } else {
    html += "<p style='color:#ffc107;'>Robot berjalan otomatis menghindari halangan...</p>";
    html += "<button class='btn' onclick=\"location.href='/diam'\">STOP AUTO</button>";
  }

  html += "<br><br><button class='btn btn-kalibrasi' onclick=\"location.href='/kalibrasi'\">MODE KALIBRASI SERVO</button>";
  html += "<br><button class='btn btn-cekkaki' onclick=\"location.href='/cek_kaki'\">CEK KAKI PER BAGIAN</button>";
  html += "</body></html>";
  server.send(200, "text/html", html);
}

// ====== HALAMAN MODE KALIBRASI ======
// Dipakai saat pasang kaki fisik: tiap servo bisa digeser sendiri-sendiri
// lewat slider, tanpa jalanin gait/pattern gerak.
void handleKalibrasi() {
  autoMode = false; // safety: matikan auto mode supaya robot tidak gerak sendiri saat dikalibrasi

  String html = "<html><head><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  html += "<style>body{text-align:center; font-family:Arial; background:#222; color:#fff;}";
  html += "table{margin:0 auto; width:90%; max-width:420px;}";
  html += "td{padding:8px; text-align:left;} input[type=range]{width:100%;}";
  html += ".sudut-label{font-weight:bold; color:#17a2b8;}";
  html += ".btn{display:inline-block; width:220px; padding:12px; margin:8px; font-size:15px; font-weight:bold; color:#fff; background:#007BFF; border:none; border-radius:8px; cursor:pointer;}";
  html += ".btn-netral{background:#dc3545;} .btn-kembali{background:#6c757d;}</style>";

  // JS: kirim nilai slider ke ESP32 lewat fetch tiap kali user selesai geser (onchange),
  // dan update angka di layar secara langsung selagi digeser (oninput) tanpa nunggu request.
  html += "<script>";
  html += "function updateLabel(id,val){document.getElementById('label'+id).innerText=val;}";
  html += "function setServo(id,val){";
  html += "fetch('/set_servo?id='+id+'&sudut='+val).catch(function(e){console.log(e);});";
  html += "}";
  html += "</script>";
  html += "</head><body>";
  html += "<h1>MODE KALIBRASI</h1>";
  html += "<p style='color:#ffc107;'>Geser slider untuk atur posisi tiap servo.<br>Auto mode otomatis nonaktif selama di halaman ini.</p>";
  html += "<table>";

  for (int i = 0; i < 8; i++) {
    html += "<tr><td>" + String(namaServo[i]) + " (id " + String(i) + ")<br>";
    html += "<span class='sudut-label' id='label" + String(i) + "'>" + String(sudutServoSaatIni[i]) + "</span>&deg;</td></tr>";
    html += "<tr><td>";
    html += "<input type='range' min='0' max='180' value='" + String(sudutServoSaatIni[i]) + "' ";
    html += "oninput=\"updateLabel(" + String(i) + ", this.value)\" ";
    html += "onchange=\"setServo(" + String(i) + ", this.value)\">";
    html += "</td></tr>";
  }

  html += "</table><br>";
  html += "<button class='btn btn-netral' onclick=\"location.href='/kalibrasi_netral'\">KEMBALI KE NETRAL (90&deg;)</button><br>";
  html += "<button class='btn btn-kembali' onclick=\"location.href='/'\">KEMBALI KE MENU UTAMA</button>";
  html += "</body></html>";

  server.send(200, "text/html", html);
}

// Endpoint dipanggil dari slider (AJAX) - set 1 servo tanpa reload halaman
void handleSetServo() {
  if (!server.hasArg("id") || !server.hasArg("sudut")) {
    server.send(400, "text/plain", "id/sudut tidak lengkap");
    return;
  }
  int id = server.arg("id").toInt();
  int sudut = server.arg("sudut").toInt();

  if (id < 0 || id > 7) {
    server.send(400, "text/plain", "id servo tidak valid");
    return;
  }
  sudut = constrain(sudut, 0, 180); // jaga-jaga supaya tidak keluar batas aman SG90
  tulisServoLogis(id, sudut);

  server.send(200, "text/plain", "OK");
}

// Reset semua servo ke posisi netral (90 derajat), dipanggil dari tombol di halaman kalibrasi
void handleKalibrasiNetral() {
  posisiDiam(); // sudah otomatis update sudutServoSaatIni lewat tulisServoLogis()
  server.sendHeader("Location", "/kalibrasi");
  server.send(302, "text/plain", "");
}

// ====== HALAMAN CEK KAKI PER BAGIAN ======
// Tes paha (MAJU/MUNDUR) dan lutut (NAIK/TURUN) satu kaki dalam satu
// waktu, terpisah dari gait/pattern gerak - berguna buat cek satu-satu
// apakah tiap kaki sudah bergerak ke arah yang benar setelah dipasang.
void handleCekKaki() {
  autoMode = false; // safety: matikan auto mode supaya robot tidak gerak sendiri saat dites

  String html = "<html><head><meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  html += "<style>body{text-align:center; font-family:Arial; background:#222; color:#fff;}";
  html += ".kaki-box{border:1px solid #444; border-radius:10px; margin:12px auto; padding:10px; max-width:360px;}";
  html += ".sudut-label{font-weight:bold; color:#17a2b8;}";
  html += ".btn-kecil{display:inline-block; width:80px; padding:10px; margin:4px; font-size:13px; font-weight:bold; color:#fff; background:#007BFF; border:none; border-radius:8px; cursor:pointer;}";
  html += ".btn-netral-kecil{background:#6c757d;}";
  html += ".btn{display:inline-block; width:220px; padding:12px; margin:8px; font-size:15px; font-weight:bold; color:#fff; background:#007BFF; border:none; border-radius:8px; cursor:pointer;}";
  html += ".btn-kembali{background:#6c757d;}</style></head><body>";
  html += "<h1>CEK KAKI PER BAGIAN</h1>";
  html += "<p style='color:#ffc107;'>Tiap tombol gerak PAKAI DELAY (sama seperti gait normal), bukan instan.<br>Auto mode otomatis nonaktif selama di halaman ini.</p>";

  for (int leg = 0; leg < 4; leg++) {
    int idxPaha = leg * 2;
    int idxLutut = leg * 2 + 1;

    html += "<div class='kaki-box'><h3>" + String(namaKaki[leg]) + "</h3>";

    // Kontrol Paha
    html += "<p>Paha: <span class='sudut-label'>" + String(sudutServoSaatIni[idxPaha]) + "&deg;</span></p>";
    html += "<button class='btn-kecil' onclick=\"location.href='/cek_gerak?leg=" + String(leg) + "&bagian=paha&arah=mundur'\">MUNDUR</button>";
    html += "<button class='btn-kecil btn-netral-kecil' onclick=\"location.href='/cek_gerak?leg=" + String(leg) + "&bagian=paha&arah=netral'\">NETRAL</button>";
    html += "<button class='btn-kecil' onclick=\"location.href='/cek_gerak?leg=" + String(leg) + "&bagian=paha&arah=maju'\">MAJU</button>";

    // Kontrol Lutut
    html += "<p>Lutut: <span class='sudut-label'>" + String(sudutServoSaatIni[idxLutut]) + "&deg;</span></p>";
    html += "<button class='btn-kecil' onclick=\"location.href='/cek_gerak?leg=" + String(leg) + "&bagian=lutut&arah=turun'\">TURUN</button>";
    html += "<button class='btn-kecil btn-netral-kecil' onclick=\"location.href='/cek_gerak?leg=" + String(leg) + "&bagian=lutut&arah=netral'\">NETRAL</button>";
    html += "<button class='btn-kecil' onclick=\"location.href='/cek_gerak?leg=" + String(leg) + "&bagian=lutut&arah=naik'\">NAIK</button>";

    html += "</div>";
  }

  html += "<button class='btn btn-kembali' onclick=\"location.href='/'\">KEMBALI KE MENU UTAMA</button>";
  html += "</body></html>";

  server.send(200, "text/html", html);
}

// Handler tombol di halaman /cek_kaki - gerakkan SATU bagian (paha ATAU lutut)
// dari SATU kaki saja. Tetap pakai delayNonBlocking supaya gerakannya halus
// dan web server tidak macet, sama seperti gait normal.
void handleCekGerak() {
  if (!server.hasArg("leg") || !server.hasArg("bagian") || !server.hasArg("arah")) {
    server.send(400, "text/plain", "parameter tidak lengkap");
    return;
  }

  int leg = server.arg("leg").toInt();
  String bagian = server.arg("bagian");
  String arah = server.arg("arah");

  if (leg < 0 || leg > 3) {
    server.send(400, "text/plain", "leg tidak valid");
    return;
  }

  int idx;
  int sudutTarget;

  if (bagian == "paha") {
    idx = leg * 2;
    if (arah == "maju") sudutTarget = SUDUT_PAHA_MAJU;
    else if (arah == "mundur") sudutTarget = SUDUT_PAHA_MUNDUR;
    else sudutTarget = SUDUT_NETRAL;
  } else if (bagian == "lutut") {
    idx = leg * 2 + 1;
    if (arah == "naik") sudutTarget = SUDUT_LUTUT_ANGKAT;
    else if (arah == "turun") sudutTarget = SUDUT_LUTUT_TURUN;
    else sudutTarget = SUDUT_NETRAL;
  } else {
    server.send(400, "text/plain", "bagian tidak valid");
    return;
  }

  tulisServoLogis(idx, sudutTarget);
  delayNonBlocking(JEDA_LANGKAH_MS); // tetap pakai delay, sama seperti gait normal

  server.sendHeader("Location", "/cek_kaki");
  server.send(302, "text/plain", "");
}

// --- FUNGSI GERAKAN INTERNAL ---
void posisiDiam() {
  setSemuaServo(SUDUT_NETRAL, SUDUT_NETRAL, SUDUT_NETRAL, SUDUT_NETRAL,
                SUDUT_NETRAL, SUDUT_NETRAL, SUDUT_NETRAL, SUDUT_NETRAL);
}

// Semua kaki pakai target MAJU saat diangkat (bukan campur MAJU/MUNDUR
// antar kaki kanan-kiri) - supaya SEMUA kaki mendorong ke arah yang SAMA
// (maju) saat menapak. Diagonal pair cuma ngatur GILIRAN (step mana yang
// lift duluan), bukan arah dorongnya - arah dorong tiap kaki sudah benar
// secara fisik lewat invertServo, jadi di sini semua leg cukup diberi
// instruksi semantik yang SAMA (MAJU) untuk hasil yang simetris.

void gerakMaju()
{
        // STEP 1
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 2
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 3
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 4
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);
}

void gerakMundur()
{
        // STEP 1
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 2
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 3
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 4
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);
}

void gerakKiri()
{
        // STEP 1
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 2
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 3
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 4
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);
}
void gerakKanan()
{
        // STEP 1
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 2
        setSemuaServo(
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 3
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MUNDUR,  SUDUT_LUTUT_ANGKAT,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);

        // STEP 4
        setSemuaServo(
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MAJU,    SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL,
            SUDUT_PAHA_MUNDUR,  SUDUT_NETRAL
        );
        delayNonBlocking(JEDA_LANGKAH_MS);
}

// --- FUNGSI ROUTING WEB ---
void handleToggleMode() {
  autoMode = !autoMode;
  posisiDiam();
  updateStatusOLED();
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void handleDiamWeb() {
  autoMode = false;
  posisiDiam();
  updateStatusOLED();
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

// Guard anti-reentrancy: kalau lagi bergerak, request baru diabaikan (langsung redirect balik)
void handleMaju() {
  if (!sedangBergerak) { sedangBergerak = true; for (int i = 0; i < 3; i++) {gerakMaju();} posisiDiam(); sedangBergerak = false; }
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}
void handleMundur() {
  if (!sedangBergerak) { sedangBergerak = true; for (int i = 0; i < 3; i++) {gerakMundur();}  posisiDiam(); sedangBergerak = false; }
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}
void handleKanan() {
  if (!sedangBergerak) { sedangBergerak = true; for (int i = 0; i < 3; i++) {gerakKanan();} posisiDiam(); sedangBergerak = false; }
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}
void handleKiri() {
  if (!sedangBergerak) { sedangBergerak = true; for (int i = 0; i < 3; i++) {gerakKiri();} posisiDiam(); sedangBergerak = false; }
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

// --- AKSI SELEBRASI AUTO MODE (dipanggil sendiri waktu ketemu halangan) ---
void jalankanAksiSelebrasi() {

  Serial.println("[AUTO] Objek terdeteksi!");

  posisiDiam();
  delayNonBlocking(400);

  // Mundur sedikit
  for (int i = 0; i < 2; i++) {
    gerakMundur();
  }

  posisiDiam();
  delayNonBlocking(300);

  // Wave kaki depan kiri
  for (int i = 0; i < 3; i++) {

    // Angkat kaki
    tulisServoLogis(3, SUDUT_LUTUT_ANGKAT - 40);          // Lutut depan kiri
    tulisServoLogis(2, SUDUT_PAHA_MAJU + 20);        // Paha depan kiri
    delayNonBlocking(300);

    tulisServoLogis(2, SUDUT_PAHA_MUNDUR - 20);
    delayNonBlocking(300);
  }

  // Turunkan kembali kaki
  tulisServoLogis(2, SUDUT_NETRAL);
  tulisServoLogis(3, SUDUT_NETRAL);

  posisiDiam();
  delayNonBlocking(500);

  // Cari jalan
  Serial.println("[AUTO] Mencari jalan...");

  int percobaan = 0;
  while (bacaJarak() <= 25 && percobaan < 40) {
    gerakKanan();
    percobaan++;
  }

  posisiDiam();
}

// --- AKSI SELEBRASI MODE MANUAL (dipanggil lewat tombol di web) ---
void jalankanWaveTangan() {
  Serial.println("[MANUAL] Wave tangan!");

  // 1. Angkat lutut belakang -> badan turun/miring ke belakang (posisi duduk bersandar)
  tulisServoLogis(5, SUDUT_LUTUT_ANGKAT- 10); // Lutut Belakang Kanan
  tulisServoLogis(7, SUDUT_LUTUT_ANGKAT - 25); // Lutut Belakang Kiri
  delayNonBlocking(300);

  // 2. Angkat kedua lutut depan supaya kaki depan bebas dari tanah untuk melambai
  tulisServoLogis(1, SUDUT_LUTUT_ANGKAT-25); // Lutut Depan Kanan
  tulisServoLogis(3, SUDUT_LUTUT_ANGKAT-10); // Lutut Depan Kiri
  delayNonBlocking(200);
  tulisServoLogis(2, SUDUT_PAHA_MAJU - 20);        // Paha depan kiri
  tulisServoLogis(3, SUDUT_NETRAL); // Lutut Depan KiriSUDUT_NETRAL
  delayNonBlocking(200);

  // 3. Melambai 2 kali: paha depan kanan & kiri gerak maju-mundur bergantian,
  //    lutut TIDAK diubah lagi di loop ini (tetap ANGKAT terus)
  for (int i = 0; i < 2; i++) {
    tulisServoLogis(0, SUDUT_PAHA_MAJU + 30);    // Paha Depan Kanan
    
    delayNonBlocking(300);

    tulisServoLogis(0, SUDUT_PAHA_MUNDUR - 30);
    delayNonBlocking(300);
  }

  // 4. Kembali berdiri normal
  posisiDiam();
}

// DUDUK: keempat lutut diangkat bersamaan (paha tetap netral) sehingga
// badan turun seperti duduk, ditahan 3 detik, lalu kembali berdiri normal.
void jalankanDuduk() {
  Serial.println("[MANUAL] Duduk!");

  tulisServoLogis(1, SUDUT_LUTUT_ANGKAT -25); // Lutut Depan Kanan
  delayNonBlocking(JEDA_LANGKAH_MS);
  tulisServoLogis(3, SUDUT_LUTUT_ANGKAT -25); // Lutut Depan Kiri
  delayNonBlocking(JEDA_LANGKAH_MS);
  tulisServoLogis(5, SUDUT_LUTUT_ANGKAT -25); // Lutut Belakang Kanan
  delayNonBlocking(JEDA_LANGKAH_MS);
  tulisServoLogis(7, SUDUT_LUTUT_ANGKAT -25); // Lutut Belakang Kiri

  delayNonBlocking(3000); // tahan posisi duduk selama 3 detik

  posisiDiam(); // kembali berdiri normal (semua servo balik netral)
}

// Handler web untuk kedua tombol selebrasi manual - dipagari sedangBergerak
// (anti-reentrancy) sama seperti tombol arah, dan auto mode dipaksa mati
// dulu untuk jaga-jaga (walau tombolnya memang cuma muncul di menu manual).
void handleWaveTangan() {
  autoMode = false;
  if (!sedangBergerak) { sedangBergerak = true; jalankanWaveTangan(); sedangBergerak = false; }
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}
void handleDuduk() {
  autoMode = false;
  if (!sedangBergerak) { sedangBergerak = true; jalankanDuduk(); sedangBergerak = false; }
  server.sendHeader("Location", "/");
  server.send(302, "text/plain", "");
}

void setup() {
  Serial.begin(115200);
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  attachInterrupt(digitalPinToInterrupt(echoPin), echoISR, CHANGE);

  // Inisialisasi OLED
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED tidak terdeteksi, cek wiring/alamat I2C!");
  }
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("Booting...");
  display.display();

  // SG90: range pulse aman 500-2400us
  servoPahaDk.attach(13, 500, 2400); servoLututDk.attach(12, 500, 2400);
  servoPahaDi.attach(14, 500, 2400); servoLututDi.attach(27, 500, 2400);
  servoPahaBk.attach(26, 500, 2400); servoLututBk.attach(25, 500, 2400);
  servoPahaBi.attach(33, 500, 2400); servoLututBi.attach(32, 500, 2400);

  posisiDiam();

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Menyambung ke WiFi: ");
  Serial.println(ssid);
  tampilkanStatusMenyambung();

  unsigned long waktuMulai = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
    // Kalau lebih dari 20 detik belum konek, robot tetap lanjut jalan
    // (servo & auto mode tetap berfungsi walau tanpa web control)
    if (millis() - waktuMulai > 20000) {
      Serial.println("\nGagal konek WiFi, cek ulang SSID/password.");
      display.clearDisplay();
      display.setCursor(0, 0);
      display.println("WiFi gagal konek!");
      display.println("Cek SSID/password");
      display.display();
      break;
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.print("Terhubung! IP Address: ");
    Serial.println(WiFi.localIP());
    tampilkanInfoOLED();
  }

  server.on("/", handleRoot);
  server.on("/toggle_mode", handleToggleMode);
  server.on("/diam", handleDiamWeb);
  server.on("/maju", handleMaju);
  server.on("/mundur", handleMundur);
  server.on("/kanan", handleKanan);
  server.on("/kiri", handleKiri);
  server.on("/kalibrasi", handleKalibrasi);
  server.on("/set_servo", handleSetServo);
  server.on("/kalibrasi_netral", handleKalibrasiNetral);
  server.on("/cek_kaki", handleCekKaki);
  server.on("/cek_gerak", handleCekGerak);
  server.on("/jarak", handleJarak);
  server.on("/wave_tangan", handleWaveTangan);
  server.on("/duduk", handleDuduk);

  server.begin();
}

void loop() {
  server.handleClient();

  // Baca sensor ultrasonik terus-menerus (tiap INTERVAL_BACA_JARAK_MS),
  // terlepas dari mode MANUAL atau AUTO - supaya bisa dipantau kapan saja
  // lewat Serial Monitor dan halaman web.
  unsigned long sekarang = millis();
  if (!sedangBergerak && (sekarang - waktuBacaJarakTerakhir >= (unsigned long)INTERVAL_BACA_JARAK_MS)) {
    waktuBacaJarakTerakhir = sekarang;
    jarakTerakhir = bacaJarak();
    Serial.print("Jarak Ultrasonik: ");
    Serial.print(jarakTerakhir);
    Serial.println(" cm");
    if (autoMode) {
      updateJarakOLED(jarakTerakhir);
    }
  }

  if (autoMode && !sedangBergerak) {
    sedangBergerak = true;

    if (jarakTerakhir <= 15) {
      jalankanAksiSelebrasi();
    } else {
      gerakMaju();
    }

    sedangBergerak = false;
  }
}
