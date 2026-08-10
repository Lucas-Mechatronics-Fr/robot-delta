/*
  Test de vitesse AVEC acceleration/deceleration, en pilotage manuel (SANS
  AccelStepper) - 1 tour de pignon de sortie (115 dents) dans un sens, puis
  1 tour dans l'autre, en boucle. Vitesse ET acceleration ajustables en
  direct (prises en compte au debut du tour SUIVANT, pas en cours de tour).
  ---------------------------------------------------------------------------
  PRINCIPE (algorithme de type Austin/Eiderman, utilise dans grbl/Marlin) :
  Plutot que de recalculer une racine carree a CHAQUE pas (ce que fait
  AccelStepper et qui plombe la vitesse max atteignable sur un Uno), on ne
  calcule qu'UNE SEULE racine carree en debut de rampe d'acceleration et
  UNE SEULE en debut de rampe de deceleration. Ensuite, le delai entre pas
  est mis a jour par une simple relation de recurrence (une multiplication
  et une division), beaucoup moins couteuse en temps CPU.

  Cela doit permettre de sustenir des frequences de pas nettement plus
  elevees qu'avec AccelStepper, tout en gardant une vraie rampe (pas de
  a-coup de depart/arret comme dans la toute premiere version sans rampe).

  LIMITE ASSUMEE : le changement de vitesse/acceleration en direct (+/-/a/z)
  ne s'applique qu'au PROCHAIN tour, pas en cours de tour - recalculer une
  rampe en plein milieu ajouterait de la complexite sans benefice ici.

  Pins utilisees (CNC Shield V3, axe X) :
    STEP = D2 (PORTD bit 2 - ecriture directe de port)
    DIR  = D5
    EN   = D8 (LOW = driver actif)
*/

#include <math.h>

// ---- Configuration mecanique ----
const float STEP_ANGLE_DEG      = 1.8;
const int   MICROSTEPS          = 16;
const long  STEPS_PER_MOTOR_REV = (long)(360.0 / STEP_ANGLE_DEG) * MICROSTEPS; // 3200

const int   TEETH_MOTOR  = 11;
const int   TEETH_OUTPUT = 115;

const long STEPS_PER_OUTPUT_REV =
    (long)round((float)STEPS_PER_MOTOR_REV * TEETH_OUTPUT / TEETH_MOTOR); // ~33455

// ---- Pins CNC Shield V3, axe X ----
const int STEP_PIN   = 2;
const int DIR_PIN    = 5;
const int ENABLE_PIN = 8;

#define STEP_HIGH() (PORTD |= 0x04)
#define STEP_LOW()  (PORTD &= ~0x04)

// ---- Parametres ajustables en direct (appliques au tour suivant) ----
float maxSpeedStepsPerSec = 33455;
float accelStepsPerSec2   = 1000000;
bool  running = false;
bool  directionForward = true;
long  revCount = 0;

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);

  Serial.println(F("=== Test vitesse+rampe (pilotage manuel, sans AccelStepper) ==="));
  Serial.print(F("Pas pour 1 tour de sortie : "));
  Serial.println(STEPS_PER_OUTPUT_REV);
  Serial.println(F("Commandes :"));
  Serial.println(F("  s = start/stop"));
  Serial.println(F("  + / - = vitesse max +/-500 pas/s (prend effet au prochain tour)"));
  Serial.println(F("  a / z = acceleration +/-500 pas/s^2 (prend effet au prochain tour)"));
  Serial.println(F("  d / e = desactiver / reactiver le driver"));
  printStatus();
}

void loop() {
  handleSerialIdle();

  if (running) {
    doOneRevolution(directionForward);
    if (!running) return;

    directionForward = !directionForward;
    revCount++;
    Serial.print(F(">> Tour "));
    Serial.print(revCount);
    Serial.println(F(" termine, inversion."));
  }
}

void doOneRevolution(bool forward) {
  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  delayMicroseconds(5);

  long totalSteps = 2*STEPS_PER_OUTPUT_REV;
  float accel = accelStepsPerSec2;
  float vmax  = maxSpeedStepsPerSec;

  // Nombre de pas necessaires pour atteindre vmax : d = v^2 / (2a)
  long accelSteps = (long)((vmax * vmax) / (2.0 * accel));
  long decelSteps, cruiseSteps;

  if (2 * accelSteps >= totalSteps) {
    // Profil triangulaire : jamais de palier a vitesse constante
    accelSteps  = totalSteps / 2;
    decelSteps  = totalSteps - accelSteps; // absorbe l'arrondi si totalSteps impair
    cruiseSteps = 0;
  } else {
    decelSteps  = accelSteps;
    cruiseSteps = totalSteps - accelSteps - decelSteps;
  }

  Serial.print(F("Profil : accel="));
  Serial.print(accelSteps);
  Serial.print(F(" cruise="));
  Serial.print(cruiseSteps);
  Serial.print(F(" decel="));
  Serial.println(decelSteps);

  // ---- Phase d'acceleration : 1 seule sqrt, puis recurrence ----
  float c = 0.676 * 1000000.0 * sqrt(2.0 / accel); // delai (us) du tout premier pas
  for (long n = 1; n <= accelSteps; n++) {
    pulseStep((unsigned long)c);
    if ((n % 50) == 0 && checkSerialAbort()) return;
    c = c - (2.0 * c) / (4.0 * n + 1.0); // recurrence Austin : delai suivant, sans sqrt
  }

  // ---- Phase de palier a vitesse constante ----
  unsigned long cruiseDelay = (unsigned long)(1000000.0 / vmax);
  for (long n = 0; n < cruiseSteps; n++) {
    pulseStep(cruiseDelay);
    if ((n % 50) == 0 && checkSerialAbort()) return;
  }

  // ---- Phase de deceleration : 1 seule sqrt, puis recurrence inverse ----
  if (decelSteps > 0) {
    float cd = 1000000.0 / sqrt(2.0 * accel * decelSteps); // delai au point le plus rapide du freinage
    long n = decelSteps;
    for (long i = 0; i < decelSteps; i++) {
      pulseStep((unsigned long)cd);
      if ((i % 50) == 0 && checkSerialAbort()) return;
      n--;
      if (n >= 1) {
        cd = cd * (4.0 * n + 1.0) / (4.0 * n - 1.0); // recurrence inverse : delai suivant (plus lent)
      }
    }
  }
}

inline void pulseStep(unsigned long delayUs) {
  STEP_HIGH();
  delayMicroseconds(2);
  STEP_LOW();
  if (delayUs > 2) {
    delayMicroseconds(delayUs - 2);
  }
}

// Verifie la commande serie pendant le mouvement ; retourne true si un arret a ete demande
bool checkSerialAbort() {
  if (!Serial.available()) return false;
  char c = Serial.read();
  if (c == 's') {
    running = false;
    digitalWrite(ENABLE_PIN, HIGH) ; // pas de coupure - laisser actif, juste marquer l'arret
    digitalWrite(ENABLE_PIN, LOW);
    Serial.println(F(">> Arret demande (en cours de tour, coupure au prochain pas de controle)"));
    return true;
  }
  handleCommand(c); // autres commandes (vitesse/accel) traitees normalement, prises en compte au prochain tour
  return false;
}

// Lecture serie hors mouvement (loop principal)
void handleSerialIdle() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 's') {
    running = !running;
    Serial.println(running ? F(">> Demarrage") : F(">> Arret"));
    return;
  }
  handleCommand(c);
}

void handleCommand(char c) {
  switch (c) {
    case '+':
      maxSpeedStepsPerSec += 5000;
      printStatus();
      break;
    case '-':
      maxSpeedStepsPerSec = maxSpeedStepsPerSec > 5000 ? maxSpeedStepsPerSec - 5000 : 5000;
      printStatus();
      break;
    case 'a':
      accelStepsPerSec2 += 5000;
      printStatus();
      break;
    case 'z':
      accelStepsPerSec2 = accelStepsPerSec2 > 5000 ? accelStepsPerSec2 - 5000 : 5000;
      printStatus();
      Serial.println(F(">>ok"));
      break;
    case 'd':
      digitalWrite(ENABLE_PIN, HIGH);
      running = false;
      Serial.println(F(">> Driver desactive"));
      break;
    case 'e':
      digitalWrite(ENABLE_PIN, LOW);
      Serial.println(F(">> Driver reactive"));
      break;
  }
}

void printStatus() {
  Serial.print(F("Vitesse max : "));
  Serial.print(maxSpeedStepsPerSec);
  Serial.print(F(" pas/s   Acceleration : "));
  Serial.print(accelStepsPerSec2);
  Serial.println(F(" pas/s^2  (pris en compte au prochain tour)"));
}
