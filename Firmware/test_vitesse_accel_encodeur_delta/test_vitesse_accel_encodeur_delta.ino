/*
  Test vitesse + rampe d'acceleration (pilotage manuel) AVEC verification
  de position par encodeur AS5147U (sortie quadrature A/B), monte sur
  l'arbre de sortie (poulie 115 dents), en aval de la reduction poulie/
  courroie GT2 (11 dents moteur -> 115 dents sortie).
  ---------------------------------------------------------------------------
  Base : test_vitesse_accel_manuel_delta.ino (rampe trapezoidale/triangulaire
  type Austin/Eiderman, sans sqrt a chaque pas).

  AJOUT : lecture en temps reel du quadrature A/B de l'AS5147U via
  interruption "pin change" (PCINT1, pins A0-A5), independante du timing
  des pas moteur -> permet de comparer le nombre de pas envoyes au moteur
  et le deplacement reellement mesure par l'encodeur, pour detecter une
  perte de pas reelle (vs limite logicielle vs resonance mecanique).

  Cablage encodeur (CNC Shield V3, tete I2C - point 3.6, valide 2026-08-07) :
    A (quad)   -> A4 (SDA)
    B (quad)   -> A5 (SCL)
    VCC        -> 5V  (rail 5V/3.3V a cote des pins serie RX/TX)
    GND        -> GND (meme rail)

  Chemin pour arriver a ce mapping : D9/D10 (tetes X-limit/Y-limit) avait
  d'abord semble filtre en RC (meme symptome qu'au point 3.3, position
  quasi plate) ; A4/A5 valide via stream_position_as5147u.ino +
  Firmware/tools/capture_position.py (angle correct et coherent avec le
  mouvement reel de l'arbre), confirme par diag_as5147u_shield_i2c
  (comptage brut de fronts, sans decodage - milliers de fronts coherents
  sur A4/A5). D8 (EN, activation driver) reste cable en dur sur le shield
  et n'est de toute facon pas reutilisable pour l'encodeur.

  Resolution ABI configuree sur l'AS5147U : 4096 pas/tour (reglage usine).
  Ce chiffre est deja le nombre de comptes quadrature par tour (confirme au
  banc : voir ENCODER_COUNTS_PER_REV plus bas) -> pas de x4 supplementaire,
  le decodage X4 du code est deja inclus dans les 4096.

  Pins moteur (CNC Shield V3, axe X) :
    STEP = D2 (PORTD bit 2 - ecriture directe de port)
    DIR  = D5
    EN   = D8   <-- cable en dur sur le shield (tete EN/GND), sur PORTB,
                     groupe d'interruption different (PCINT0) de celui de
                     l'encodeur (PCINT1/PORTC) : pas de conflit.

  Commandes serie :
    s     = start/stop
    + / - = vitesse max +/-5000 pas/s (prend effet au prochain tour)
    a / z = acceleration +/-5000 pas/s^2 (prend effet au prochain tour)
    d / e = desactiver / reactiver le driver
    p     = affiche la position actuelle (commandee vs mesuree par encodeur)
    r     = remet a zero les compteurs de position (commandee + encodeur)
    b     = balayage vitesse max (point 3.8) : SWEEP_START->SWEEP_END pas/s
            par pas de SWEEP_INCR (constantes ajustables, cf. plus bas),
            accel fixe, 1 mouvement/palier, CSV commandee vs mesuree

  IMPORTANT (retour banc) : le Serial.print() pendant le pilotage des pas
  perturbait le timing precis des impulsions (formatage flottant + ecriture
  serie = 1-3 ms, contre ~30 us entre deux pas a vitesse max) -> vibrations
  audibles du moteur des que le streaming etait actif pendant un mouvement.
  Desormais, pendant un mouvement, aucun Serial n'est emis dans la boucle
  de pas : seule la vitesse instantanee (echantillonnee a 50 Hz, sans
  impression) est suivie en RAM pour en garder le maximum, imprime en une
  seule ligne (point 3.8, validation vitesse max) une fois le mouvement
  termine.

  Point 3.6 : A/B recables sur A4/A5 (tete I2C du shield), mapping valide
  (voir cablage encodeur ci-dessus). A confirmer au banc avec le moteur en
  mouvement (ce fichier) en plus de la validation deja faite en statique
  avec stream_position_as5147u.
*/

#include <math.h>
#include <avr/interrupt.h>

// ---- Configuration mecanique ----
const float STEP_ANGLE_DEG      = 1.8;
// MICROSTEPS = 8 retenu apres balayage (point 3.8) : meilleur compromis
// trouve entre bande passante driver (1/16 plafonnait plus tot) et
// resonance mecanique (1/4 decrochait a une vitesse encore plus basse).
// Vitesse sure validee au banc : ~61-62 RPM sortie (~637 RPM moteur).
// DOIT correspondre aux cavaliers MS1/MS2/MS3 sur le shield.
const int   MICROSTEPS          = 8;
const long  STEPS_PER_MOTOR_REV = (long)(360.0 / STEP_ANGLE_DEG) * MICROSTEPS; // 1600

const int   TEETH_MOTOR  = 11;
const int   TEETH_OUTPUT = 115;

const long STEPS_PER_OUTPUT_REV =
    (long)round((float)STEPS_PER_MOTOR_REV * TEETH_OUTPUT / TEETH_MOTOR); // ~16727 pas/tour de sortie, soit ~0.0215 deg/pas

// ---- Encodeur AS5147U (quadrature A/B sur A4/A5, decodage X4) ----
// reglage ABI de l'AS5147U (usine) : 4096 est deja le nombre de comptes
// quadrature par tour (verifie au banc, tour 16/18 : mesure=-8190 pour un
// aller-retour de 2 tours, soit ~4096/tour) -> PAS de x4 supplementaire,
// le decodage X4 du code est deja inclus dans ce chiffre.
const long ENCODER_COUNTS_PER_REV = 4096;
const int  ENCODER_DIR_SIGN       = 1;  // mettre -1 si le signe mesure est inverse du sens moteur (a verifier au 1er test)

// A4 = PC4 (PCINT12), A5 = PC5 (PCINT13) -> registres PINC / PCMSK1
volatile long   encoderCount  = 0;
volatile uint8_t lastEncState = 0;

// Table de decodage quadrature X4 (etat precedent<<2 | etat courant -> +1/-1/0)
const int8_t QDEC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

ISR(PCINT1_vect) {
  uint8_t pinc = PINC;
  uint8_t a = (pinc >> 4) & 0x01;   // A4
  uint8_t b = (pinc >> 5) & 0x01;   // A5
  uint8_t newState = (a << 1) | b;
  uint8_t idx = (lastEncState << 2) | newState;
  encoderCount += QDEC_TABLE[idx];
  lastEncState = newState;
}

long readEncoderCount() {
  long val;
  noInterrupts();
  val = encoderCount;
  interrupts();
  return val;
}

uint8_t currentEncState() {
  uint8_t pinc = PINC;
  uint8_t a = (pinc >> 4) & 0x01;
  uint8_t b = (pinc >> 5) & 0x01;
  return (a << 1) | b;
}

void setupEncoder() {
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);
  lastEncState = currentEncState();
  PCMSK1 |= (1 << PCINT12) | (1 << PCINT13); // active PCINT sur A4 et A5
  PCICR  |= (1 << PCIE1);
}

// ---- Pins CNC Shield V3, axe X ----
const int STEP_PIN   = 2;
const int DIR_PIN    = 5;
const int ENABLE_PIN = 8;

#define STEP_HIGH() (PORTD |= 0x04)
#define STEP_LOW()  (PORTD &= ~0x04)

// ---- Parametres ajustables en direct (appliques au tour suivant) ----
// Vmax de fonctionnement retenue (point 3.8) : 50 RPM sortie, avec marge
// de securite sous la limite dure mesuree au banc (~61 RPM sortie, 1/8
// micropas, Vref 0.8V/1.0A). Reste ajustable en direct via +/- si besoin.
float maxSpeedStepsPerSec = STEPS_PER_OUTPUT_REV * 50.0 / 60.0;
float accelStepsPerSec2   = 1000000;
bool  running = false;
bool  directionForward = true;
long  revCount = 0;

// ---- Position cumulee (commandee vs mesuree) ----
long commandedSteps = 0; // signe : + = sens "forward"

// ---- Balayage vitesse max (point 3.8) ----
// Acceleration fixee (valeur courante de accelStepsPerSec2), Vmax balayee
// par pas croissants ; 1 mouvement de 2 tours par palier, commandee vs
// mesuree imprimees en CSV pour reperer ou la mesure decroche de la
// consigne (limite reelle, mecanique ou logicielle selon le cas).
// Plage centree sur le seuil retenu (1/8, ~17000-17250 pas/s = ~61 RPM
// sortie = meilleur point trouve entre 1/16 et 1/4, cf. commentaire
// MICROSTEPS plus haut) : sert desormais a re-verifier la marge de
// securite, pas a explorer une nouvelle config.
const long SWEEP_START_STEPS_PER_SEC = 14000;
const long SWEEP_END_STEPS_PER_SEC   = 19000;
const long SWEEP_INCR_STEPS_PER_SEC  = 250;

// ---- Vitesse max mesuree pendant le mouvement ----
// Aucun Serial ici : juste un delta comptes + delta temps, pour ne pas
// perturber le timing des impulsions. Le pic est imprime apres coup par
// reportMaxSpeed() une fois le mouvement termine (point 3.8 : validation
// de la vitesse max atteinte).
const unsigned long SAMPLE_PERIOD_US = 20000; // 20 ms -> 50 Hz, assez fin pour capter le palier de croisiere

unsigned long lastSampleUs   = 0;
long          lastSampleEnc  = 0;
float         measuredVmaxRPM = 0;

void resetMaxSpeedTracking(long encStart) {
  lastSampleUs    = micros();
  lastSampleEnc   = encStart;
  measuredVmaxRPM = 0;
}

void recordMotionSample() {
  unsigned long now = micros();
  unsigned long dt  = now - lastSampleUs;
  if (dt < SAMPLE_PERIOD_US) return;

  long enc   = readEncoderCount();
  long delta = enc - lastSampleEnc;

  float rpm = fabs(60.0 * delta / ENCODER_COUNTS_PER_REV / (dt / 1000000.0));
  if (rpm > measuredVmaxRPM) measuredVmaxRPM = rpm;

  lastSampleUs  = now;
  lastSampleEnc = enc;
}

void reportMaxSpeed() {
  float commandedVmaxRPM = 60.0 * maxSpeedStepsPerSec / STEPS_PER_OUTPUT_REV;
  Serial.print(F(">> Vitesse max mesuree (encodeur) : "));
  Serial.print(measuredVmaxRPM, 2);
  Serial.print(F(" RPM   |   commandee : "));
  Serial.print(commandedVmaxRPM, 2);
  Serial.println(F(" RPM"));
}

void runSpeedSweep() {
  float savedVmax = maxSpeedStepsPerSec;

  Serial.println(F(">> Balayage vitesse max : debut (s pour interrompre)"));
  Serial.println(F("VmaxCommandee_pas_s;VmaxCommandee_RPM;VmaxMesuree_RPM;Ecart_pct"));

  running = true; // active checkSerialAbort() dans doOneRevolution (arret via 's')
  for (long v = SWEEP_START_STEPS_PER_SEC; v <= SWEEP_END_STEPS_PER_SEC; v += SWEEP_INCR_STEPS_PER_SEC) {
    maxSpeedStepsPerSec = v;

    long encStart = readEncoderCount();
    resetMaxSpeedTracking(encStart);
    doOneRevolution(directionForward);
    directionForward = !directionForward;

    if (!running) break; // arret demande pendant ce palier

    float commandedRPM = 60.0 * v / STEPS_PER_OUTPUT_REV;
    float errorPct = (measuredVmaxRPM - commandedRPM) / commandedRPM * 100.0;

    Serial.print(v);
    Serial.print(F(";"));
    Serial.print(commandedRPM, 2);
    Serial.print(F(";"));
    Serial.print(measuredVmaxRPM, 2);
    Serial.print(F(";"));
    Serial.println(errorPct, 1);
  }
  running = false;

  maxSpeedStepsPerSec = savedVmax;
  Serial.println(F(">> Balayage termine (vitesse max restauree)"));
}

void setup() {
  Serial.begin(115200);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);

  setupEncoder();

  Serial.println(F("=== Test vitesse+rampe avec verification encodeur AS5147U ==="));
  Serial.print(F("Pas pour 1 tour de sortie : "));
  Serial.println(STEPS_PER_OUTPUT_REV);
  Serial.print(F("Comptes encodeur pour 1 tour de sortie : "));
  Serial.println(ENCODER_COUNTS_PER_REV);
  Serial.println(F("Commandes :"));
  Serial.println(F("  s = start/stop"));
  Serial.println(F("  + / - = vitesse max +/-5000 pas/s (prend effet au prochain tour)"));
  Serial.println(F("  a / z = acceleration +/-5000 pas/s^2 (prend effet au prochain tour)"));
  Serial.println(F("  d / e = desactiver / reactiver le driver"));
  Serial.println(F("  p = position actuelle (commandee vs encodeur)"));
  Serial.println(F("  r = remise a zero des compteurs de position"));
  Serial.print(F("  b = balayage vitesse max ("));
  Serial.print(SWEEP_START_STEPS_PER_SEC);
  Serial.print(F(" a "));
  Serial.print(SWEEP_END_STEPS_PER_SEC);
  Serial.print(F(" pas/s par pas de "));
  Serial.print(SWEEP_INCR_STEPS_PER_SEC);
  Serial.println(F(", CSV commandee/mesuree)"));
  printStatus();
}

void loop() {
  handleSerialIdle();

  if (running) {
    long encStart = readEncoderCount();
    resetMaxSpeedTracking(encStart);
    doOneRevolution(directionForward);
    reportMaxSpeed();
    if (!running) return;
    long encEnd = readEncoderCount();

    long stepsThisMove = 2 * STEPS_PER_OUTPUT_REV; // cf. doOneRevolution
    commandedSteps += directionForward ? stepsThisMove : -stepsThisMove;

    reportRevolution(directionForward, stepsThisMove, encStart, encEnd);
    printPosition(); // ecart cumule commande vs encodeur, pour suivre la derive sur plusieurs tours

    directionForward = !directionForward;
    revCount++;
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

  // Compteur de controle (sampling/abort) : incrementation+comparaison au
  // lieu d'un modulo (n % 50). Le modulo est une division 32 bits, geree
  // en logiciel sur AVR (pas de diviseur materiel) - couteuse (~200+
  // cycles) et executee a CHAQUE pas meme quand la condition est fausse.
  // A vitesse max (~16-30 us/pas), ce cout depassait le delai demande
  // lui-meme -> plafond logiciel sur le taux de pas reel, mesure au banc
  // (balayage b : Vmax mesuree plafonnant bien en-dessous de la commandee
  // aux vitesses elevees alors que la position cumulee restait juste).
  uint8_t checkCounter = 0;

  // ---- Phase d'acceleration : 1 seule sqrt, puis recurrence ----
  float c = 0.676 * 1000000.0 * sqrt(2.0 / accel); // delai (us) du tout premier pas
  for (long n = 1; n <= accelSteps; n++) {
    pulseStep((unsigned long)c);
    if (++checkCounter >= 50) {
      checkCounter = 0;
      recordMotionSample();
      if (checkSerialAbort()) return;
    }
    c = c - (2.0 * c) / (4.0 * n + 1.0); // recurrence Austin : delai suivant, sans sqrt
  }

  // ---- Phase de palier a vitesse constante ----
  unsigned long cruiseDelay = (unsigned long)(1000000.0 / vmax);
  for (long n = 0; n < cruiseSteps; n++) {
    pulseStep(cruiseDelay);
    if (++checkCounter >= 50) {
      checkCounter = 0;
      recordMotionSample();
      if (checkSerialAbort()) return;
    }
  }

  // ---- Phase de deceleration : 1 seule sqrt, puis recurrence inverse ----
  if (decelSteps > 0) {
    float cd = 1000000.0 / sqrt(2.0 * accel * decelSteps); // delai au point le plus rapide du freinage
    long n = decelSteps;
    for (long i = 0; i < decelSteps; i++) {
      pulseStep((unsigned long)cd);
      if (++checkCounter >= 50) {
        checkCounter = 0;
        recordMotionSample();
        if (checkSerialAbort()) return;
      }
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
    digitalWrite(ENABLE_PIN, HIGH); // pas de coupure - laisser actif, juste marquer l'arret
    digitalWrite(ENABLE_PIN, LOW);
    Serial.println(F(">> Arret demande (en cours de tour, coupure au prochain pas de controle)"));
    return true;
  }
  handleCommand(c); // autres commandes traitees normalement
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
    case 'p':
      printPosition();
      break;
    case 'r':
      commandedSteps = 0;
      noInterrupts();
      encoderCount = 0;
      interrupts();
      lastEncState = currentEncState();
      Serial.println(F(">> Compteurs de position remis a zero"));
      break;
    case 'b':
      if (running) {
        Serial.println(F(">> Arrete d'abord le mouvement en cours (s) avant de lancer le balayage"));
      } else {
        runSpeedSweep();
      }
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

void printPosition() {
  long enc = readEncoderCount();
  float posCommandedDeg = 360.0 * commandedSteps / STEPS_PER_OUTPUT_REV;
  float posEncoderDeg   = 360.0 * enc * ENCODER_DIR_SIGN / ENCODER_COUNTS_PER_REV;
  Serial.print(F("Position commandee : "));
  Serial.print(posCommandedDeg, 2);
  Serial.print(F(" deg   |   Position encodeur : "));
  Serial.print(posEncoderDeg, 2);
  Serial.print(F(" deg   |   Ecart : "));
  Serial.print(posEncoderDeg - posCommandedDeg, 2);
  Serial.println(F(" deg"));
}

void reportRevolution(bool forward, long stepsThisMove, long encStart, long encEnd) {
  long encDelta = encEnd - encStart;

  long expectedDelta = (long)round((double)stepsThisMove * ENCODER_COUNTS_PER_REV / (double)STEPS_PER_OUTPUT_REV);
  expectedDelta *= (forward ? ENCODER_DIR_SIGN : -ENCODER_DIR_SIGN);

  long errorCounts = encDelta - expectedDelta;
  float errorStepsEquiv = (float)errorCounts * STEPS_PER_OUTPUT_REV / (float)ENCODER_COUNTS_PER_REV;
  float errorDeg = (float)errorCounts * 360.0 / (float)ENCODER_COUNTS_PER_REV;

  Serial.print(F(">> Tour "));
  Serial.print(revCount + 1);
  Serial.print(forward ? F(" (avant)") : F(" (arriere)"));
  Serial.print(F(" termine | pas envoyes="));
  Serial.print(stepsThisMove);
  Serial.print(F(" encodeur mesure="));
  Serial.print(encDelta);
  Serial.print(F(" attendu="));
  Serial.print(expectedDelta);
  Serial.print(F(" | ecart="));
  Serial.print(errorCounts);
  Serial.print(F(" comptes (~"));
  Serial.print(errorStepsEquiv, 1);
  Serial.print(F(" pas, "));
  Serial.print(errorDeg, 2);
  Serial.println(F(" deg)"));
}
