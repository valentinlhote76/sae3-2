// Tumbller : equilibrage autonome et redressement par balancier avec S2
#include <Arduino.h>
#include <Wire.h>
#include <avr/interrupt.h>

// Broches moteurs, encodeur, bouton S2 et adresse I2C du MPU6050
#define AIN1 7
#define PWMA_LEFT 5
#define BIN1 12
#define PWMB_RIGHT 6
#define STBY_PIN 8
#define ENCODER_LEFT_A_PIN 2
#define S2_BUTTON_PIN 10
#define MPU_ADDR 0x68

// Etats de fonctionnement du robot
enum MOTION_MODE {
  STANDBY,      // Equilibre actif
  STOP,         // Moteurs arretes
  START,        // Demarrage
  RECOVER_WAIT, // Attente avant le balancier
  RECOVER       // Balancier de redressement
};

volatile MOTION_MODE motion_mode = STOP;
volatile bool startupLock = true;

// Parametres de redressement par balancier
unsigned long recoveryStartTime = 0;
unsigned long recoveryPhaseTime = 0;
const unsigned long recoveryWaitMs = 1500;
const unsigned long recoveryPhaseMs = 300;
const int recoverySpeed = 25;
int recoveryDirection = 1;

// Ecriture d'un registre du MPU6050 en I2C
void mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

// Initialisation du MPU6050 (+/- 250 deg/s et +/- 2 g)
void mpuInit() {
  mpuWrite(0x6B, 0x01);
  mpuWrite(0x1B, 0x00);
  mpuWrite(0x1C, 0x00);
}

// Lecture des mesures brutes du MPU6050
bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14)
    return false;

  int16_t v[7];
  for (uint8_t i = 0; i < 7; ++i) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((uint16_t)hi << 8 | lo);
  }

  ax = v[0];
  ay = v[1];
  az = v[2];
  gx = v[4];
  gy = v[5];
  gz = v[6];
  return true;
}

// Filtre complementaire (dt = 5 ms, alpha = 0.98)
class ComplementaryFilter {
public:
  float gyroX = 0.0f;
  float gyroZ = 0.0f;
  float angle = 0.0f;

  void update(int16_t ayVal, int16_t azVal,
              int16_t gxVal, int16_t gzVal) {
    const float dt = 0.005f;
    const float alpha = 0.99f;
    float accelAngle = atan2((float)ayVal, (float)azVal) * 57.2958f;
    gyroX = (gxVal - 128.1f) / 131.0f;
    gyroZ = -gzVal / 131.0f;
    angle = alpha * (angle + gyroX * dt) + (1.0f - alpha) * accelAngle;
  }
};

ComplementaryFilter compFilter;
int16_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;

// Encodeurs et calcul de vitesse
volatile unsigned long encL = 0;
volatile unsigned long encR = 0;
int encSpeedL = 0;
int encSpeedR = 0;
int speedPeriod = 0;

// Gains et variables des regulateurs
double kp_balance = 55;
double kd_balance = 0.75;
double kp_speed = 10;
double ki_speed = 0.26;
double kd_turn = 0.5;
double angle_zero = 0;
double angular_velocity_zero = 0;
double speedOutput = 0;
double turnOutput = 0;
double speedIntegral = 0;
double speedFilter = 0;
double oldSpeedFilter = 0;
int targetSpeed = 0;
int targetTurn = 0;
double pwmL = 0;
double pwmR = 0;
float balanceAngle = 0;
const int8_t angleMin = -22;
const int8_t angleMax = 22;

// Coupure des moteurs
void carStop() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// Boucle d'asservissement executee toutes les 5 ms
void balanceCar() {
  sei();
  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;
  encL = 0;
  encR = 0;

  if (!mpuRead(ax, ay, az, gx, gy, gz)) {
    carStop();
    return;
  }

  compFilter.update(ay, az, gx, gz);
  balanceAngle = compFilter.angle;

  // Passage en STANDBY si le robot reste entre -8 et +8 deg pendant 100 cycles (500 ms)
  static uint8_t uprightTicks = 0;
  if (motion_mode == STOP && startupLock) {
    if (balanceAngle >= -8 && balanceAngle <= 8) {
      if (uprightTicks < 100)
        ++uprightTicks;
      if (uprightTicks >= 100) {
        uprightTicks = 0;
        startupLock = false;
        speedIntegral = 0;
        speedFilter = 0;
        oldSpeedFilter = 0;
        speedOutput = 0;
        turnOutput = 0;
        targetSpeed = 0;
        targetTurn = 0;
        encSpeedL = 0;
        encSpeedR = 0;
        motion_mode = STANDBY;
      }
    } else {
      uprightTicks = 0;
    }
    if (motion_mode == STOP) {
      carStop();
      return;
    }
  }

  if (motion_mode == RECOVER_WAIT) {
    carStop();
    return;
  }

  // Detection du retour a la verticale apres redressement
  if (motion_mode == RECOVER ||
      (motion_mode == STOP && !startupLock)) {
    if (balanceAngle >= -8 && balanceAngle <= 8) {
      if (uprightTicks < 100)
        ++uprightTicks;
      if (uprightTicks >= 100) {
        speedIntegral = 0;
        speedFilter = 0;
        oldSpeedFilter = 0;
        speedOutput = 0;
        turnOutput = 0;
        targetSpeed = 0;
        targetTurn = 0;
        encSpeedL = 0;
        encSpeedR = 0;
        uprightTicks = 0;
        motion_mode = STANDBY;
      }
    } else {
      uprightTicks = 0;
    }
  } else {
    uprightTicks = 0;
  }

  // Correcteur PD d'equilibre
  double balanceOutput =
      kp_balance * (balanceAngle - angle_zero)
    + kd_balance * (compFilter.gyroX - angular_velocity_zero);

  // Correcteur PI de vitesse et rotation (toutes les 8 boucles = 40 ms)
  if (++speedPeriod >= 8) {
    speedPeriod = 0;
    double carSpeed = (encSpeedL + encSpeedR) * 0.5;
    encSpeedL = 0;
    encSpeedR = 0;
    speedFilter = oldSpeedFilter * 0.7 + carSpeed * 0.3;
    oldSpeedFilter = speedFilter;
    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000, 3000
    );
    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;
    turnOutput = targetTurn + kd_turn * compFilter.gyroZ;
  }

  // Calcul et bornage des commandes PWM
  pwmL = constrain(balanceOutput - speedOutput - turnOutput, -255, 255);
  pwmR = constrain(balanceOutput - speedOutput + turnOutput, -255, 255);

  // Securite en cas de chute hors phases de relevage
  if (motion_mode != START &&
      motion_mode != STOP &&
      motion_mode != RECOVER_WAIT &&
      motion_mode != RECOVER &&
      (balanceAngle < angleMin || balanceAngle > angleMax)) {
    motion_mode = STOP;
    carStop();
  }

  if (motion_mode == STOP) {
    speedIntegral = 0;
    targetSpeed = 0;
    pwmL = 0;
    pwmR = 0;
    carStop();
    return;
  }

  // Application du sens et de la PWM aux moteurs
  digitalWrite(AIN1, pwmL < 0);
  analogWrite(PWMA_LEFT, (int)(pwmL < 0 ? -pwmL : pwmL));
  digitalWrite(BIN1, pwmR < 0);
  analogWrite(PWMB_RIGHT, (int)(pwmR < 0 ? -pwmR : pwmR));
}

// Interruption encodeur gauche
void encoderLeft() {
  ++encL;
}

// Timer 2 : debordement toutes les 1 ms, appel de balanceCar() toutes les 5 ms
volatile uint8_t timerTicks = 0;
void setupBalanceTimer() {
  TCCR2A = 0;
  TCCR2B = _BV(CS22);
  TCNT2 = 6;
  TIMSK2 |= _BV(TOIE2);
}

ISR(TIMER2_OVF_vect) {
  TCNT2 = 6;
  if (++timerTicks >= 5) {
    timerTicks = 0;
    balanceCar();
  }
}

// Interruption encodeur droit (PD4)
ISR(PCINT2_vect) {
  static uint8_t previous = 0;
  uint8_t current = PIND & _BV(PD4);
  if (current != previous) {
    ++encR;
    previous = current;
  }
}

void setup() {
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  pinMode(S2_BUTTON_PIN, INPUT_PULLUP);

  motion_mode = STOP;
  startupLock = true;
  carStop();

  Wire.begin();
  mpuInit();

  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderLeft, CHANGE);
  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);

  setupBalanceTimer();
}

void loop() {
  // Anti-rebond du bouton S2 (30 ms)
  static bool lastReading = HIGH;
  static bool stableState = HIGH;
  static unsigned long debounceTime = 0;
  bool reading = digitalRead(S2_BUTTON_PIN);

  if (reading != lastReading) {
    lastReading = reading;
    debounceTime = millis();
  }

  if (millis() - debounceTime >= 30 && reading != stableState) {
    stableState = reading;

    if (stableState == LOW && motion_mode == STOP) {
      startupLock = false;
      recoveryStartTime = millis();
      speedIntegral = 0;
      speedFilter = 0;
      oldSpeedFilter = 0;
      speedOutput = 0;
      turnOutput = 0;
      targetSpeed = 0;
      targetTurn = 0;
      encSpeedL = 0;
      encSpeedR = 0;
      motion_mode = RECOVER_WAIT;
      carStop();
    }
  }

  // Fin de l'attente de 1500 ms : lancement du balancier
  if (motion_mode == RECOVER_WAIT &&
      millis() - recoveryStartTime >= recoveryWaitMs) {
    recoveryStartTime = millis();
    recoveryPhaseTime = millis();
    recoveryDirection = 1;
    speedIntegral = 0;
    targetSpeed = recoverySpeed;
    motion_mode = RECOVER;
  }

  // Inversion du sens toutes les 300 ms en mode RECOVER
  if (motion_mode == RECOVER) {
    if (millis() - recoveryPhaseTime >= recoveryPhaseMs) {
      recoveryPhaseTime = millis();
      recoveryDirection = -recoveryDirection;
      targetSpeed = recoveryDirection * recoverySpeed;
      speedIntegral = 0;
    }
  }
}
