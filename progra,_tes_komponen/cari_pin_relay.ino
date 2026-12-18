/*
  Cari Pin Relay - ESP32
  Program ini mencoba tiap GPIO satu per satu: pin ditarik LOW 1.5 detik (relay aktif LOW = ON),
  lalu dilepas. Dengarkan bunyi KLIK dan lihat Serial Monitor (115200 baud):
  nama GPIO yang tampil saat relay klik = pin tempat kabel IN relay tertancap.

  Biarkan kabel IN relay tetap di tempatnya sekarang. Komponen lain boleh tetap terpasang.
*/

// GPIO yang aman dipakai sebagai output (tanpa pin flash 6-11, input-only 34-39, dan pin boot 0/2/12)
const int PINS[] = { 4, 5, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33 };
const int N = sizeof(PINS) / sizeof(PINS[0]);

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < N; i++) pinMode(PINS[i], INPUT);   // semua dilepas dulu (relay OFF)
  delay(1000);
  Serial.println("\n=== CARI PIN RELAY ===");
  Serial.println("Dengarkan bunyi KLIK. Catat GPIO yang tampil saat relay klik.\n");
}

void loop() {
  for (int i = 0; i < N; i++) {
    int p = PINS[i];
    Serial.printf("Mencoba GPIO%-2d (D%d) ... ", p, p);
    digitalWrite(p, LOW);
    pinMode(p, OUTPUT);          // tarik LOW -> relay ON bila IN ada di pin ini
    delay(1500);
    pinMode(p, INPUT);           // lepas -> relay OFF
    Serial.println("selesai");
    delay(700);
  }
  Serial.println("\n--- Satu putaran selesai, mengulang dari awal ---\n");
  delay(2000);
}
