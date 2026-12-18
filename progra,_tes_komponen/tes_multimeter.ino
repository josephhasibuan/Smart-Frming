/*
  Tes Multimeter - ESP32
  LED hijau (D27), LED merah (D25), dan buzzer (D23) diberi HIGH terus-menerus
  supaya tegangan bisa diukur dengan multimeter (mode DC Volt, 20V).

  Yang diharapkan (probe hitam ke GND ESP32):
    - Di pin D27 / D25 / D23 langsung          : ~3.3 V
    - Di kaki panjang LED (setelah resistor)    : ~1.8-2.2 V (LED menyala)
    - Di kaki (+) buzzer                        : ~3.3 V
  Buzzer pasif hanya berbunyi "klik" sekali karena diberi DC (bukan nada) - itu normal.
*/

const int PIN_LED_GRN = 27;
const int PIN_LED_RED = 25;
const int PIN_BUZZER  = 23;

void setup() {
  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED_GRN, HIGH);
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_BUZZER, HIGH);

  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== TES MULTIMETER ===");
  Serial.println("D27 (LED hijau), D25 (LED merah), D23 (buzzer) = HIGH terus.");
  Serial.println("Ukur tegangan tiap pin terhadap GND: harus ~3.3 V.");
}

void loop() {
  // tetap HIGH; cetak pengingat tiap 5 detik
  Serial.println("D27=HIGH  D25=HIGH  D23=HIGH");
  delay(5000);
}
