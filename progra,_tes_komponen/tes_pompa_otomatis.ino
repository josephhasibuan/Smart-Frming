/*
  Tes Pompa Otomatis - ESP32 + Relay SRD-05VDC-SL-C (aktif HIGH)
  Tanpa perlu mengetik apa pun: pompa NYALA 3 detik, MATI 5 detik, berulang terus.

  Sambungan:
    Relay S -> D26, Relay + -> VIN (5V), Relay - -> GND
    Adaptor 5V (+) -> COM relay (tengah)
    NO relay (kiri) -> pompa merah (+)
    Pompa hitam (-) -> adaptor (-) -> GND ESP32

  Serial Monitor 115200 baud menampilkan status.
  LED biru ESP32 dan LED D2 di relay ikut menyala saat pompa NYALA.
*/

const int  PIN_RELAY     = 26;
const int  PIN_LED_BOARD = 2;
const bool RELAY_ACTIVE_HIGH = true;    // relay SRD-05VDC-SL-C (S/+/-) = aktif HIGH

const unsigned long NYALA_MS = 3000;    // lama pompa nyala
const unsigned long MATI_MS  = 5000;    // lama pompa mati

int siklus = 0;

void setPompa(bool nyala) {
  digitalWrite(PIN_RELAY, (nyala == RELAY_ACTIVE_HIGH) ? HIGH : LOW);
  digitalWrite(PIN_LED_BOARD, nyala ? HIGH : LOW);
}

void setup() {
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_LED_BOARD, OUTPUT);
  setPompa(false);
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== TES POMPA OTOMATIS ===");
  Serial.println("Pompa nyala 3 detik, mati 5 detik, berulang.");
}

void loop() {
  siklus++;
  Serial.printf("Siklus %d: POMPA NYALA\n", siklus);
  setPompa(true);
  delay(NYALA_MS);

  Serial.printf("Siklus %d: POMPA MATI\n", siklus);
  setPompa(false);
  delay(MATI_MS);
}
