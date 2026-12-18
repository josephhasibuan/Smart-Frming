/*
  Tes LED & Buzzer - ESP32
  Otomatis berulang (lihat Serial Monitor 115200 baud):
    1. LED hijau  (GPIO27) menyala 2 detik
    2. LED merah  (GPIO25) menyala 2 detik
    3. Buzzer     (GPIO23) mode PASIF : nada 2000 Hz selama 2 detik
    4. Buzzer     (GPIO23) mode AKTIF : HIGH biasa selama 2 detik
  Dari langkah 3 & 4 ketahuan jenis buzzer kalian:
    - Bunyi di langkah 3 saja / bunyi jelas di 3     -> buzzer PASIF  (BUZZER_PASSIVE = true)
    - Bunyi di langkah 4 (berdengung tetap)          -> buzzer AKTIF  (BUZZER_PASSIVE = false)

  Sambungan:
    LED hijau : kaki panjang -> resistor 220 ohm -> D27, kaki pendek -> GND
    LED merah : kaki panjang -> resistor 220 ohm -> D25, kaki pendek -> GND
    Buzzer    : (+) -> D23, (-) -> GND
*/

const int PIN_LED_GRN = 27;
const int PIN_LED_RED = 25;
const int PIN_BUZZER  = 23;
const int PIN_LED_BOARD = 2;   // LED biru bawaan ESP32: berkedip = program berjalan

void semuaMati() {
  digitalWrite(PIN_LED_GRN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
  noTone(PIN_BUZZER);
  digitalWrite(PIN_BUZZER, LOW);
}

void setup() {
  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_BOARD, OUTPUT);
  semuaMati();
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== TES LED & BUZZER ===");
}

void langkah(const char* teks) {
  Serial.println(teks);
  digitalWrite(PIN_LED_BOARD, !digitalRead(PIN_LED_BOARD));
}

void loop() {
  langkah("1. LED HIJAU menyala (D27)");
  digitalWrite(PIN_LED_GRN, HIGH);
  delay(2000);
  semuaMati();

  langkah("2. LED MERAH menyala (D25)");
  digitalWrite(PIN_LED_RED, HIGH);
  delay(2000);
  semuaMati();

  langkah("3. BUZZER mode PASIF: nada 2000 Hz (D23)");
  tone(PIN_BUZZER, 2000);
  delay(2000);
  semuaMati();
  delay(500);

  langkah("4. BUZZER mode AKTIF: HIGH (D23)");
  digitalWrite(PIN_BUZZER, HIGH);
  delay(2000);
  semuaMati();

  langkah("--- jeda 2 detik, lalu ulang ---\n");
  delay(2000);
}
