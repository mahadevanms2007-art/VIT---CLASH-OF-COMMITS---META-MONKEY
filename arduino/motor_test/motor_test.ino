// 4WD Motor & polarity test. Pins: ENA=5 IN1=7 IN2=8 IN3=9 IN4=10 ENB=6

constexpr int ENA = 5;
constexpr int ENB = 6;
constexpr int IN1 = 7;
constexpr int IN2 = 8;
constexpr int IN3 = 9;
constexpr int IN4 = 10;
constexpr int TEST_PWM = 175;  // Matches MAX_PWM_ABS to protect 6V BO motors on 3S 18650 rail

void stopMotorBank(int a, int b, int en) {
  analogWrite(en, 0);
  digitalWrite(a, LOW);
  digitalWrite(b, LOW);
}

void runBank(int a, int b, int en, int pwm, const char* label) {
  Serial.println(label);
  digitalWrite(a, pwm > 0 ? HIGH : LOW);
  digitalWrite(b, pwm < 0 ? HIGH : LOW);
  analogWrite(en, abs(pwm));
  delay(2000);
  stopMotorBank(a, b, en);
  delay(1000);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  Serial.begin(115200);
  stopMotorBank(IN1, IN2, ENA);
  stopMotorBank(IN3, IN4, ENB);
}

void loop() {
  runBank(IN1, IN2, ENA, TEST_PWM, "LEFT pair forward");
  runBank(IN1, IN2, ENA, -TEST_PWM, "LEFT pair backward");
  runBank(IN3, IN4, ENB, TEST_PWM, "RIGHT pair forward");
  runBank(IN3, IN4, ENB, -TEST_PWM, "RIGHT pair backward");

  Serial.println("--- all 4 wheels forward ---");
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  analogWrite(ENA, TEST_PWM);
  analogWrite(ENB, TEST_PWM);
  delay(2000);
  stopMotorBank(IN1, IN2, ENA);
  stopMotorBank(IN3, IN4, ENB);
  delay(2000);
}
