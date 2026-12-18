/*
  Tes Pompa v3 - ESP32 + Relay SRD-05VDC-SL-C (modul aktif HIGH, pin S / + / -)

  Sambungan:
    Relay S  -> GPIO26 (D26)      Relay COM -> catu pompa (+)
    Relay +  -> VIN / 5V          Relay NO  -> pompa (+)
    Relay -  -> GND               Pompa (-) -> catu pompa (-), GND disatukan dengan ESP32

  Ketik di Serial Monitor (115200 baud, akhiran "New Line"):
    nyala   atau  pompa nyala  -> pompa ON
    mati    atau  pompa mati   -> pompa OFF
    status                     -> tampilkan status pompa
    tes                        -> relay ON/OFF otomatis 5x (tiap 2 detik) untuk cek bunyi klik

  LED biru bawaan ESP32 (GPIO2) ikut menyala saat pompa NYALA: bukti program berjalan.
*/

const int  PIN_RELAY = 26;
const bool RELAY_ACTIVE_HIGH = true;          // modul SRD-05VDC-SL-C (S/+/-) = aktif HIGH
const unsigned long BATAS_NYALA_MS = 60000;   // pengaman: pompa mati otomatis setelah 60 detik
const int  PIN_LED_BOARD = 2;                 // LED biru bawaan ESP32 DevKit

bool pompaNyala = false;
unsigned long waktuNyala = 0;

void writeRelay(bool on) {
  if (RELAY_ACTIVE_HIGH) {
    pinMode(PIN_RELAY, OUTPUT);
    digitalWrite(PIN_RELAY, on ? HIGH : LOW);
  } else if (on) {                            // untuk modul aktif LOW (cadangan)
    digitalWrite(PIN_RELAY, LOW);
    pinMode(PIN_RELAY, OUTPUT);
  } else {
    pinMode(PIN_RELAY, INPUT);
  }
}

void setPompa(bool nyala) {
  pompaNyala = nyala;
  writeRelay(nyala);
  digitalWrite(PIN_LED_BOARD, nyala ? HIGH : LOW);
  if (nyala) waktuNyala = millis();
  Serial.println(nyala ? ">> POMPA NYALA" : ">> POMPA MATI");
}

void setup() {
  pinMode(PIN_LED_BOARD, OUTPUT);
  Serial.begin(115200);
  setPompa(false);                            // pompa dipastikan mati saat mulai
  delay(500);
  Serial.println("\n=== TES POMPA v3 ===");
  Serial.println(RELAY_ACTIVE_HIGH ? "Mode relay: aktif HIGH" : "Mode relay: aktif LOW");
  Serial.printf("Pin relay: GPIO%d\n", PIN_RELAY);
  Serial.println("Ketik: nyala | mati | status | tes");
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toLowerCase();
    if (cmd.length() == 0) return;

    if (cmd == "tes") {
      Serial.println("Tes otomatis: relay ON/OFF 5x. Dengarkan bunyi klik...");
      for (int i = 1; i <= 5; i++) {
        Serial.printf("  %d/5 ", i); setPompa(true);  delay(2000);
        Serial.printf("  %d/5 ", i); setPompa(false); delay(2000);
      }
      Serial.println("Tes selesai.");
    } else if (cmd.indexOf("nyala") >= 0) {
      setPompa(true);
    } else if (cmd.indexOf("mati") >= 0) {
      setPompa(false);
    } else if (cmd == "status") {
      Serial.println(pompaNyala ? "Status: pompa NYALA" : "Status: pompa MATI");
    } else {
      Serial.print("Perintah tidak dikenal: ");
      Serial.println(cmd);
      Serial.println("Ketik: nyala | mati | status | tes");
    }
  }

  // Pengaman agar pompa tidak jalan kering terlalu lama
  if (pompaNyala && millis() - waktuNyala >= BATAS_NYALA_MS) {
    Serial.println("Pengaman: pompa sudah 60 detik menyala.");
    setPompa(false);
  }
}
