//**************************************
// ROBOT BELA NEGARA BNU GEN 2
//**************************************

char myData = 0;

// Motor Kiri
int motor1Pin1 = 22; 
int motor1Pin2 = 23; 
int enable1Pin = 21; 

// Motor Kanan
int motor2Pin1 = 17; 
int motor2Pin2 = 18; 
int enable2Pin = 16; 

// Setting PWM properties (ESP32 Arduino Core 3.x)
const int freq = 30000;
const int resolution = 8;
const int dutyCycle = 215;

void setup() {
  Serial.begin(115200);
  // sets the pins as outputs:
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(enable1Pin, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  pinMode(enable2Pin, OUTPUT);
  
  // Konfigurasikan fungsi PWM langsung ke pin GPIO (ESP32 Core 3.x)
  ledcAttach(enable1Pin, freq, resolution);
  ledcAttach(enable2Pin, freq, resolution);

  // Pastikan motor berhenti saat baru menyala
  ledcWrite(enable1Pin, 0);
  ledcWrite(enable2Pin, 0);
}

void loop()
{
myData = int(Serial.read());

if (myData == '1'){  
  Serial.println("Robot Maju !!!");  
  // Maju
  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
  ledcWrite(enable1Pin, dutyCycle);
  ledcWrite(enable2Pin, dutyCycle);
}

else if (myData == '2'){  
  Serial.println("Robot belok Kiri !!!");  
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);
  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
  ledcWrite(enable1Pin, dutyCycle);
  ledcWrite(enable2Pin, dutyCycle);
  delay(200);
}

else if (myData == '3'){  
  Serial.println("Robot Belok Kanan !!!");  
  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, HIGH);
  ledcWrite(enable1Pin, dutyCycle);
  ledcWrite(enable2Pin, dutyCycle);
  delay(200);
}

else if (myData == '4'){  
  Serial.println("Robot Mundur !!!");  
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, HIGH);
  ledcWrite(enable1Pin, dutyCycle);
  ledcWrite(enable2Pin, dutyCycle);
}

else if (myData == '5'){  
  Serial.println("Robot Berhenti lalu belok kiri !!!");  
  // Berhenti
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, LOW);
  ledcWrite(enable1Pin, 0);
  ledcWrite(enable2Pin, 0);
  delay(200);

  // Belok kiri
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);
  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
  ledcWrite(enable1Pin, dutyCycle);
  ledcWrite(enable2Pin, dutyCycle);
  delay(200);
}

else if (myData == '0'){  
  Serial.println("Robot Berhenti !!!");  
  // Berhenti
  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, LOW);
  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, LOW);
  ledcWrite(enable1Pin, 0);
  ledcWrite(enable2Pin, 0);
}
}
