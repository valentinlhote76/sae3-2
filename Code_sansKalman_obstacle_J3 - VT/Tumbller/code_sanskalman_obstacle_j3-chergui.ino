
/*
=========================================================
 ELEGoo TUMBLLER
 EQUILIBRAGE AUTONOME + REDRESSEMENT S2
 + EVITEMENT AUTOMATIQUE DES OBSTACLES

 Capteurs :
 - MPU6050
 - Encodeur gauche et droit
 - Ultrason frontal
 - Infrarouge gauche et droit

 Carte cible : Arduino Uno / Nano ATmega328P
=========================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>

// =======================================================
// 1. CONFIGURATION DES BROCHES
// =======================================================

// Moteurs
#define AIN1 7
#define PWMA_LEFT 5
#define BIN1 12
#define PWMB_RIGHT 6
#define STBY_PIN 8

// Encodeurs
#define ENCODER_LEFT_A_PIN 2

// Bouton de redressement
#define S2_BUTTON_PIN 10

// MPU6050
#define MPU_ADDR 0x68

// Capteurs ultrason et infrarouges
#define ECHO_PIN A3
#define TRIG_PIN 11
#define IR_SEND_PIN 9
#define LEFT_RECEIVE_PIN A0
#define RIGHT_RECEIVE_PIN A1

// =======================================================
// 2. ETATS DE FONCTIONNEMENT
// =======================================================

enum MOTION_MODE {
  STANDBY,
  STOP,
  START,
  RECOVER_WAIT,
  RECOVER,
  FORWARD,
  BACKWARD,
  TURNLEFT,
  TURNRIGHT
};

volatile MOTION_MODE motion_mode = STOP;
volatile bool startupLock = true;

// =======================================================
// 3. PARAMETRES DE REDRESSEMENT
// =======================================================

unsigned long recoveryStartTime = 0;
unsigned long recoveryPhaseTime = 0;

const unsigned long recoveryWaitMs = 1500;
const unsigned long recoveryPhaseMs = 300;

const int recoverySpeed = 25;

int recoveryDirection = 1;

// =======================================================
// 4. MPU6050 ET FILTRE COMPLEMENTAIRE
// =======================================================

void mpuWrite(uint8_t reg, uint8_t value)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void mpuInit()
{
  mpuWrite(0x6B, 0x01);
  mpuWrite(0x1B, 0x00);
  mpuWrite(0x1C, 0x00);
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz)
{
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR,
                       (uint8_t)14) != 14)
    return false;

  int16_t v[7];

  for (uint8_t i = 0; i < 7; ++i)
  {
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

class ComplementaryFilter
{
public:

  float gyroX = 0.0f;
  float gyroZ = 0.0f;
  float angle = 0.0f;

  void update(int16_t ayVal, int16_t azVal,
              int16_t gxVal, int16_t gzVal)
  {
    const float dt = 0.005f;
    const float alpha = 0.98f;

    float accelAngle =
      atan2((float)ayVal, (float)azVal) * 57.2958f;

    gyroX = (gxVal - 128.1f) / 131.0f;
    gyroZ = -gzVal / 131.0f;

    angle = alpha * (angle + gyroX * dt)
          + (1.0f - alpha) * accelAngle;
  }
};

ComplementaryFilter compFilter;

int16_t ax = 0, ay = 0, az = 0;
int16_t gx = 0, gy = 0, gz = 0;

// =======================================================
// 5. ENCODEURS ET REGULATEURS
// =======================================================

volatile unsigned long encL = 0;
volatile unsigned long encR = 0;

int encSpeedL = 0;
int encSpeedR = 0;

int speedPeriod = 0;

// Parametres PID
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

volatile int targetSpeed = 0;
volatile int targetTurn = 0;

double pwmL = 0;
double pwmR = 0;

float balanceAngle = 0;

const int8_t angleMin = -22;
const int8_t angleMax = 22;

// =======================================================
// 6. DETECTION DES OBSTACLES
// =======================================================

// Distance ultrasonore
volatile float distanceValue = 401.0f;
volatile bool distanceValid = false;

volatile unsigned long echoRiseTime = 0;
volatile bool echoMeasuring = false;

// Reception infrarouge
volatile unsigned int leftCount = 0;
volatile unsigned int rightCount = 0;

volatile bool leftReceiveFlag = false;
volatile bool rightReceiveFlag = false;

// Etats des obstacles
bool leftIsObstacle = false;
bool rightIsObstacle = false;

// Filtres sur 10 mesures
bool leftFilterArray[10] = {false};
bool rightFilterArray[10] = {false};

uint8_t leftIndex = 0;
uint8_t rightIndex = 0;

uint8_t leftCountFlag = 0;
uint8_t rightCountFlag = 0;

// Temporisations
unsigned long irSendTime = 0;
unsigned long leftCountTime = 0;
unsigned long rightCountTime = 0;
unsigned long distanceTime = 0;

// Alternance des rotations
bool nextTurnRight = true;

// Etat de l'algorithme
uint8_t obstacleAvoidanceFlag = 0;

// =======================================================
// 7. INTERRUPTION DES CAPTEURS A0, A1 ET A3
// =======================================================

volatile uint8_t previousPortC = 0;

ISR(PCINT1_vect)
{
  uint8_t currentPortC = PINC;
  uint8_t changed = currentPortC ^ previousPortC;

  // Capteur infrarouge gauche
  if (changed & _BV(PCINT8))
  {
    if (!(currentPortC & _BV(PCINT8)))
    {
      leftReceiveFlag = true;
    }
    else if (leftReceiveFlag)
    {
      leftCount++;
      leftReceiveFlag = false;
    }
  }

  // Capteur infrarouge droit
  if (changed & _BV(PCINT9))
  {
    if (!(currentPortC & _BV(PCINT9)))
    {
      rightReceiveFlag = true;
    }
    else if (rightReceiveFlag)
    {
      rightCount++;
      rightReceiveFlag = false;
    }
  }

  // Echo ultrason
  if (changed & _BV(PCINT11))
  {
    if (currentPortC & _BV(PCINT11))
    {
      echoRiseTime = micros();
      echoMeasuring = true;
    }
    else if (echoMeasuring)
    {
      distanceValue =
        (micros() - echoRiseTime) * 0.017f;

      distanceValid = true;
      echoMeasuring = false;
    }
  }

  previousPortC = currentPortC;
}

// =======================================================
// 8. INITIALISATION DES CAPTEURS
// =======================================================

void ultrasonicInit()
{
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);

  pinMode(IR_SEND_PIN, OUTPUT);

  pinMode(LEFT_RECEIVE_PIN, INPUT_PULLUP);
  pinMode(RIGHT_RECEIVE_PIN, INPUT_PULLUP);

  digitalWrite(TRIG_PIN, LOW);

  previousPortC = PINC;

  PCICR |= _BV(PCIE1);

  PCMSK1 |= _BV(PCINT8);
  PCMSK1 |= _BV(PCINT9);
  PCMSK1 |= _BV(PCINT11);
}

// =======================================================
// 9. EMISSION INFRAROUGE 38 KHZ
// =======================================================

void send38K(int pin)
{
  for (int i = 0; i < 39; i++)
  {
    digitalWrite(pin, LOW);
    delayMicroseconds(9);

    digitalWrite(pin, HIGH);
    delayMicroseconds(9);
  }
}

// =======================================================
// 10. FILTRAGE INFRAROUGE
// =======================================================

void leftFilter(bool value)
{
  if (leftFilterArray[leftIndex])
    leftCountFlag--;

  if (value)
    leftCountFlag++;

  leftFilterArray[leftIndex] = value;

  leftIndex++;

  if (leftIndex >= 10)
    leftIndex = 0;
}

void rightFilter(bool value)
{
  if (rightFilterArray[rightIndex])
    rightCountFlag--;

  if (value)
    rightCountFlag++;

  rightFilterArray[rightIndex] = value;

  rightIndex++;

  if (rightIndex >= 10)
    rightIndex = 0;
}

// =======================================================
// 11. MESURE ULTRASONORE
// =======================================================

void getDistance()
{
  unsigned long now = millis();

  if (now - distanceTime >= 50)
  {
    // Declenchement de la mesure
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
      distanceValid = false;
      echoMeasuring = false;
    }

    distanceTime = now;

    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIG_PIN, LOW);
  }

  // Timeout de mesure
  if (now - distanceTime >= 35)
  {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
      if (!distanceValid)
      {
        distanceValue = 401.0f;
      }
    }
  }
}

float getObstacleDistance()
{
  float result;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    result = distanceValue;
  }

  return result;
}

bool isDistanceValid()
{
  bool result;

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    result = distanceValid;
  }

  return result;
}

// =======================================================
// 12. DETECTION INFRAROUGE LATERALE
// =======================================================

void checkObstacle()
{
  unsigned long now = millis();

  // Emission infrarouge
  if (now - irSendTime >= 15)
  {
    send38K(IR_SEND_PIN);
    irSendTime = millis();
  }

  // Detection gauche
  if (now - leftCountTime >= 50)
  {
    unsigned int localCount;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
      localCount = leftCount;
      leftCount = 0;
    }

    leftFilter(localCount >= 3);

    leftIsObstacle = (leftCountFlag >= 5);

    leftCountTime = now;
  }

  // Detection droite
  if (now - rightCountTime >= 50)
  {
    unsigned int localCount;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
      localCount = rightCount;
      rightCount = 0;
    }

    rightFilter(localCount >= 3);

    rightIsObstacle = (rightCountFlag >= 5);

    rightCountTime = now;
  }
}

// =======================================================
// 13. CHOIX DU SENS DE ROTATION
// =======================================================

void chooseTurnDirection()
{
  if (nextTurnRight)
  {
    motion_mode = TURNRIGHT;
  }
  else
  {
    motion_mode = TURNLEFT;
  }

  nextTurnRight = !nextTurnRight;
}

// =======================================================
// 14. ALGORITHME D'EVITEMENT
// =======================================================

void obstacleAvoidanceMode()
{
  const float distanceMin = 10.0f;
  const float distanceMax = 45.0f;
  const float superMin = 3.0f;
  const float superMax = 400.0f;

  float distance = getObstacleDistance();

  // Mesure ultrason indisponible :
  // ne pas avancer sans information fiable.
  if (!isDistanceValid())
  {
    motion_mode = STANDBY;
    return;
  }

  // Obstacles des deux cotes
  if (leftIsObstacle && rightIsObstacle)
  {
    if (distance >= distanceMin &&
        distance <= distanceMax)
    {
      chooseTurnDirection();
    }
    else
    {
      motion_mode = BACKWARD;
    }
  }

  // Obstacle a gauche
  else if (leftIsObstacle && !rightIsObstacle)
  {
    motion_mode = TURNRIGHT;
  }

  // Obstacle a droite
  else if (!leftIsObstacle && rightIsObstacle)
  {
    motion_mode = TURNLEFT;
  }

  // Aucun obstacle lateral
  else
  {
    switch (obstacleAvoidanceFlag)
    {
      case 0:

        if (distance < distanceMax ||
            distance > superMax)
        {
          obstacleAvoidanceFlag = 1;
          motion_mode = STANDBY;
        }
        else
        {
          motion_mode = FORWARD;
        }

        break;

      case 1:

        if (distance >= distanceMax &&
            distance <= superMax)
        {
          obstacleAvoidanceFlag = 0;
          motion_mode = FORWARD;
        }

        else if (distance >= superMin &&
                 distance <= distanceMin)
        {
          motion_mode = BACKWARD;
        }

        else
        {
          chooseTurnDirection();
        }

        break;
    }
  }
}

// =======================================================
// 15. TRANSMISSION DES CONSIGNES AUX REGULATEURS
// =======================================================

void setObstacleMotion()
{
  int newSpeed = 0;
  int newTurn = 0;

  switch (motion_mode)
  {
    case FORWARD:
      newSpeed = 40;
      newTurn = 0;
      break;

    case BACKWARD:
      newSpeed = -40;
      newTurn = 0;
      break;

    case TURNLEFT:
      newSpeed = 0;
      newTurn = 50;
      break;

    case TURNRIGHT:
      newSpeed = 0;
      newTurn = -50;
      break;

    case STANDBY:
    case STOP:
      newSpeed = 0;
      newTurn = 0;
      break;

    default:
      return;
  }

  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    targetSpeed = newSpeed;
    targetTurn = newTurn;
  }
}

// =======================================================
// 16. ARRET DES MOTEURS
// =======================================================

void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);

  digitalWrite(STBY_PIN, HIGH);

  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// =======================================================
// 17. STABILISATION DU ROBOT
// =======================================================

void balanceCar()
{
  sei();

  encSpeedL += pwmL < 0 ? -(long)encL : (long)encL;
  encSpeedR += pwmR < 0 ? -(long)encR : (long)encR;

  encL = 0;
  encR = 0;

  if (!mpuRead(ax, ay, az, gx, gy, gz))
  {
    carStop();
    return;
  }

  compFilter.update(ay, az, gx, gz);

  balanceAngle = compFilter.angle;

  // Detection de la position verticale
  static uint8_t uprightTicks = 0;

  if (motion_mode == STOP && startupLock)
  {
    if (balanceAngle >= -8 && balanceAngle <= 8)
    {
      if (uprightTicks < 100)
        ++uprightTicks;

      if (uprightTicks >= 100)
      {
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
    }
    else
    {
      uprightTicks = 0;
    }

    if (motion_mode == STOP)
    {
      carStop();
      return;
    }
  }

  if (motion_mode == RECOVER_WAIT)
  {
    carStop();
    return;
  }

  // Detection du retour a la verticale
  if (motion_mode == RECOVER ||
      (motion_mode == STOP && !startupLock))
  {
    if (balanceAngle >= -8 && balanceAngle <= 8)
    {
      if (uprightTicks < 100)
        ++uprightTicks;

      if (uprightTicks >= 100)
      {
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
    }
    else
    {
      uprightTicks = 0;
    }
  }
  else
  {
    uprightTicks = 0;
  }

  // Correcteur PD d'equilibre
  double balanceOutput =
      kp_balance * (balanceAngle - angle_zero)
    + kd_balance * (compFilter.gyroX - angular_velocity_zero);

  // Correcteur PI de vitesse et rotation
  if (++speedPeriod >= 8)
  {
    speedPeriod = 0;

    double carSpeed = (encSpeedL + encSpeedR) * 0.5;

    encSpeedL = 0;
    encSpeedR = 0;

    speedFilter =
      oldSpeedFilter * 0.7 + carSpeed * 0.3;

    oldSpeedFilter = speedFilter;

    speedIntegral = constrain(
      speedIntegral + speedFilter - targetSpeed,
      -3000, 3000
    );

    speedOutput =
      -kp_speed * speedFilter
      -ki_speed * speedIntegral;

    turnOutput =
      targetTurn + kd_turn * compFilter.gyroZ;
  }

  // Calcul PWM
  pwmL = constrain(
    balanceOutput - speedOutput - turnOutput,
    -255, 255
  );

  pwmR = constrain(
    balanceOutput - speedOutput + turnOutput,
    -255, 255
  );

  // Securite en cas de chute
  if (motion_mode != START &&
      motion_mode != STOP &&
      motion_mode != RECOVER_WAIT &&
      motion_mode != RECOVER &&
      (balanceAngle < angleMin ||
       balanceAngle > angleMax))
  {
    motion_mode = STOP;
    carStop();
  }

  if (motion_mode == STOP)
  {
    speedIntegral = 0;
    targetSpeed = 0;
    targetTurn = 0;

    pwmL = 0;
    pwmR = 0;

    carStop();
    return;
  }

  // Commande des moteurs
  digitalWrite(AIN1, pwmL < 0);
  analogWrite(PWMA_LEFT,
              (int)(pwmL < 0 ? -pwmL : pwmL));

  digitalWrite(BIN1, pwmR < 0);
  analogWrite(PWMB_RIGHT,
              (int)(pwmR < 0 ? -pwmR : pwmR));
}

// =======================================================
// 18. ENCODEURS
// =======================================================

void encoderLeft()
{
  ++encL;
}

// Interruption encodeur droit
ISR(PCINT2_vect)
{
  static uint8_t previous = 0;

  uint8_t current = PIND & _BV(PD4);

  if (current != previous)
  {
    ++encR;
    previous = current;
  }
}

// =======================================================
// 19. TIMER 2 : STABILISATION TOUTES LES 5 MS
// =======================================================

volatile uint8_t timerTicks = 0;

void setupBalanceTimer()
{
  TCCR2A = 0;
  TCCR2B = _BV(CS22);

  TCNT2 = 6;

  TIMSK2 |= _BV(TOIE2);
}

ISR(TIMER2_OVF_vect)
{
  TCNT2 = 6;

  if (++timerTicks >= 5)
  {
    timerTicks = 0;
    balanceCar();
  }
}

// =======================================================
// 20. INITIALISATION GENERALE
// =======================================================

void setup()
{
  // Broches moteurs
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);

  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);

  pinMode(STBY_PIN, OUTPUT);

  // Bouton S2
  pinMode(S2_BUTTON_PIN, INPUT_PULLUP);

  motion_mode = STOP;
  startupLock = true;

  carStop();

  // MPU6050
  Wire.begin();
  mpuInit();

  // Encodeur gauche
  attachInterrupt(
    digitalPinToInterrupt(ENCODER_LEFT_A_PIN),
    encoderLeft,
    CHANGE
  );

  // Encodeur droit
  PCICR |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);

  // Capteurs d'obstacles
  ultrasonicInit();

  // Timer de stabilisation
  setupBalanceTimer();
}

// =======================================================
// 21. BOUCLE PRINCIPALE
// =======================================================

void loop()
{
  // ---------------------------------------------------
  // ANTI-REBOND DU BOUTON S2
  // ---------------------------------------------------

  static bool lastReading = HIGH;
  static bool stableState = HIGH;

  static unsigned long debounceTime = 0;

  bool reading = digitalRead(S2_BUTTON_PIN);

  if (reading != lastReading)
  {
    lastReading = reading;
    debounceTime = millis();
  }

  if (millis() - debounceTime >= 30 &&
      reading != stableState)
  {
    stableState = reading;

    if (stableState == LOW && motion_mode == STOP)
    {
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

  // ---------------------------------------------------
  // ATTENTE AVANT LE REDRESSEMENT
  // ---------------------------------------------------

  if (motion_mode == RECOVER_WAIT &&
      millis() - recoveryStartTime >= recoveryWaitMs)
  {
    recoveryStartTime = millis();
    recoveryPhaseTime = millis();

    recoveryDirection = 1;

    speedIntegral = 0;

    targetSpeed = recoverySpeed;

    motion_mode = RECOVER;
  }

  // ---------------------------------------------------
  // BALANCIER DE REDRESSEMENT
  // ---------------------------------------------------

  if (motion_mode == RECOVER)
  {
    if (millis() - recoveryPhaseTime >= recoveryPhaseMs)
    {
      recoveryPhaseTime = millis();

      recoveryDirection = -recoveryDirection;

      targetSpeed = recoveryDirection * recoverySpeed;

      speedIntegral = 0;
    }
  }

  // ---------------------------------------------------
  // DETECTION DES OBSTACLES
  // ---------------------------------------------------

  getDistance();

  checkObstacle();

  // ---------------------------------------------------
  // NAVIGATION AUTONOME
  // ---------------------------------------------------

  if (!startupLock &&
      motion_mode != STOP &&
      motion_mode != RECOVER_WAIT &&
      motion_mode != RECOVER &&
      motion_mode != START)
  {
    obstacleAvoidanceMode();

    setObstacleMotion();
  }
}
