// ============================================================
// ROBOT RODA INKLUSIF - FIRMWARE ESP32 (Board Core v3.3.12)
// Protokol Serial 115200 bps:
// '0'=Berhenti, '1'=Maju, '2'=Kiri, '3'=Kanan, '4'=Mundur, '5'=Putar Balik
// ============================================================

// Pin Driver L298N - Motor Kiri
const int MOTOR_KIRI_IN1 = 22;
const int MOTOR_KIRI_IN2 = 23;
const int MOTOR_KIRI_ENA = 21;

// Pin Driver L298N - Motor Kanan
const int MOTOR_KANAN_IN1 = 17;
const int MOTOR_KANAN_IN2 = 18;
const int MOTOR_KANAN_ENB = 16;

// Parameter PWM (ESP32 v3.x)
const int PWM_FREQ = 30000;
const int PWM_RES = 8;
const int KECEPATAN = 215;          // Rentang 0 - 255

// Kalibrasi durasi manuver sesaat (milidetik)
// Sesuaikan angka ini jika gesekan lantai atau tegangan baterai berubah
const int DURASI_BELOK = 250;
const int DURASI_PUTAR_BALIK = 900;

void berhenti() {
  digitalWrite(MOTOR_KIRI_IN1, LOW);
  digitalWrite(MOTOR_KIRI_IN2, LOW);
  digitalWrite(MOTOR_KANAN_IN1, LOW);
  digitalWrite(MOTOR_KANAN_IN2, LOW);
  ledcWrite(MOTOR_KIRI_ENA, 0);
  ledcWrite(MOTOR_KANAN_ENB, 0);
}

void bersihkanBufferSerial() {
  while (Serial.available() > 0) {
    Serial.read();
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(MOTOR_KIRI_IN1, OUTPUT);
  pinMode(MOTOR_KIRI_IN2, OUTPUT);
  pinMode(MOTOR_KANAN_IN1, OUTPUT);
  pinMode(MOTOR_KANAN_IN2, OUTPUT);

  // Inisialisasi kanal PWM untuk ESP32 Core v3.3.12
  ledcAttach(MOTOR_KIRI_ENA, PWM_FREQ, PWM_RES);
  ledcAttach(MOTOR_KANAN_ENB, PWM_FREQ, PWM_RES);

  berhenti();
}

void loop() {
  if (Serial.available() > 0) {
    char perintah = static_cast<char>(Serial.read());

    if (perintah == '1') {
      Serial.println("MAJU");
      digitalWrite(MOTOR_KIRI_IN1, HIGH);
      digitalWrite(MOTOR_KIRI_IN2, LOW);
      digitalWrite(MOTOR_KANAN_IN1, HIGH);
      digitalWrite(MOTOR_KANAN_IN2, LOW);
      ledcWrite(MOTOR_KIRI_ENA, KECEPATAN);
      ledcWrite(MOTOR_KANAN_ENB, KECEPATAN);
    }
    else if (perintah == '2') {
      Serial.println("BELOK KIRI");
      digitalWrite(MOTOR_KIRI_IN1, LOW);
      digitalWrite(MOTOR_KIRI_IN2, HIGH);
      digitalWrite(MOTOR_KANAN_IN1, HIGH);
      digitalWrite(MOTOR_KANAN_IN2, LOW);
      ledcWrite(MOTOR_KIRI_ENA, KECEPATAN);
      ledcWrite(MOTOR_KANAN_ENB, KECEPATAN);
      delay(DURASI_BELOK);
      berhenti();
      bersihkanBufferSerial();
    }
    else if (perintah == '3') {
      Serial.println("BELOK KANAN");
      digitalWrite(MOTOR_KIRI_IN1, HIGH);
      digitalWrite(MOTOR_KIRI_IN2, LOW);
      digitalWrite(MOTOR_KANAN_IN1, LOW);
      digitalWrite(MOTOR_KANAN_IN2, HIGH);
      ledcWrite(MOTOR_KIRI_ENA, KECEPATAN);
      ledcWrite(MOTOR_KANAN_ENB, KECEPATAN);
      delay(DURASI_BELOK);
      berhenti();
      bersihkanBufferSerial();
    }
    else if (perintah == '4') {
      Serial.println("MUNDUR");
      digitalWrite(MOTOR_KIRI_IN1, LOW);
      digitalWrite(MOTOR_KIRI_IN2, HIGH);
      digitalWrite(MOTOR_KANAN_IN1, LOW);
      digitalWrite(MOTOR_KANAN_IN2, HIGH);
      ledcWrite(MOTOR_KIRI_ENA, KECEPATAN);
      ledcWrite(MOTOR_KANAN_ENB, KECEPATAN);
    }
    else if (perintah == '5') {
      Serial.println("PUTAR BALIK");
      digitalWrite(MOTOR_KIRI_IN1, LOW);
      digitalWrite(MOTOR_KIRI_IN2, HIGH);
      digitalWrite(MOTOR_KANAN_IN1, HIGH);
      digitalWrite(MOTOR_KANAN_IN2, LOW);
      ledcWrite(MOTOR_KIRI_ENA, KECEPATAN);
      ledcWrite(MOTOR_KANAN_ENB, KECEPATAN);
      delay(DURASI_PUTAR_BALIK);
      berhenti();
      bersihkanBufferSerial();
    }
    else if (perintah == '0') {
      Serial.println("BERHENTI");
      berhenti();
    }
  }
}