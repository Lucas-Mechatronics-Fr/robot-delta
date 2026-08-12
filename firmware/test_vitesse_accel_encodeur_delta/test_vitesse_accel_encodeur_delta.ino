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
  firmware/tools/capture_position.py (angle correct et coherent avec le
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

  AJOUT (2026-08-09) : essais SOUS CHARGE, avec un bras de levier portant
  une masse variable monte sur l'arbre de sortie (points 3.10 et 3.11).
  Deux commandes nouvelles, 'c' et 'B' - voir plus bas. Le principe est
  que le couple applique est CONNU : une masse m a un rayon r, bras
  horizontal, impose tau = m*g*r a l'arbre de sortie. Le banc cesse d'etre
  un instrument de vitesse pour devenir un instrument de couple.

  CE QUE L'ENCODEUR NE PEUT PAS DIRE. Il est monte sur la poulie 115
  dents, donc EN AVAL de la courroie. Un decrochage moteur et un saut de
  dents de la courroie produisent le meme symptome : la sortie retarde sur
  la consigne. Aucun code ne peut les distinguer avec ce seul capteur. Le
  discriminant est un trait de feutre trace en travers courroie/poulie,
  a inspecter apres chaque palier en echec.

  SECURITE, une fois une masse installee :
    - la commande 'd' (desactiver le driver) LAISSE TOMBER le bras. Ne
      l'utiliser que bras en bas ou masse retiree.
    - un decrochage en montee laisse retomber la masse librement. Mains
      degagees, masse solidement fixee (pas simplement posee).
    - apres un decrochage, la position est perdue : le balayage s'arrete
      de lui-meme au-dela de ECART_ARRET_DEG.

  Commandes serie :
    s     = start/stop
    + / - = vitesse max +/-5000 pas/s (prend effet au prochain tour)
    a / z = acceleration +/-5000 pas/s^2 (prend effet au prochain tour)
    d / e = desactiver / reactiver le driver  (cf. SECURITE ci-dessus)
    p     = affiche la position actuelle (commandee vs mesuree par encodeur)
    r     = remet a zero les compteurs de position (commandee + encodeur)
    b     = balayage vitesse max (point 3.8) : SWEEP_START->SWEEP_END pas/s
            par pas de SWEEP_INCR (constantes ajustables, cf. plus bas),
            accel fixe, 1 mouvement/palier, CSV commandee vs mesuree
    m<n>  = declare la masse posee sur le bras, en grammes (ex : m1200)
    l<n>  = declare le rayon d'accrochage de la masse, en mm (ex : l100)
    u     = petit deplacement d'essai (10 deg en sens "avant", lent) pour
            verifier que "avant" = MONTEE avant de charger le bras
    c     = essai de COUPLE (point 3.10) : traverse l'horizontale a vitesse
            rampante puis a vitesse nominale, et dit si l'axe a tenu.
            Repeter en augmentant la masse jusqu'au decrochage.
    B     = balayage d'ACCELERATION (point 3.11, question Q2) : montee de
            ACCEL_TEST_SPAN_DEG depuis l'horizontale, accel croissante
            geometriquement, retour a zero recale sur l'encodeur entre
            chaque palier. CSV accel/ecart/verdict.

  PROTOCOLE pour 'c' et 'B' : amener le bras a l'HORIZONTALE a la main
  (driver desactive, masse retiree), reactiver ('e'), poser la masse,
  declarer masse et rayon ('m', 'l'), remettre les compteurs a zero ('r'),
  verifier le sens avec 'u', puis lancer. Le zero encodeur EST
  l'horizontale : c'est de lui que tout le reste se deduit.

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

// ---- Essais sous charge (points 3.10 / 3.11) ----------------------------
// Masse et rayon ne servent QU'AU RAPPORT : le firmware n'en a pas besoin
// pour bouger, mais un CSV qui porte le couple applique evite d'avoir a
// recoller les fichiers a un cahier de manip apres coup.
float loadMassG   = 0;     // masse ajoutee sur le bras, en g   ('m')
float leverArmMm  = 110.0; // rayon d'accrochage, en mm         ('l')

// Le bras de levier NU pese aussi, et son couple ne disparait pas quand on
// retire la masse ajoutee.
// TRANCHE (2026-08-09) : bras imprime en 3D a faible remplissage, ~15 g,
// CG vers 55 mm -> 0.008 N.m, soit 0.7 % du pire cas robot (1.22 N.m).
// Negligeable en couple, on laisse a 0. Cote inertie la part est plus
// grande (m*L^2/3 ~ 0.0006 kg.m^2, ~5 % de la cible) mais reste dans le
// bruit du modele a parametres localises qui fournit la cible.
// A reprendre si le bras est refait en metal ou en remplissage plein.
const float LEVER_MASS_G = 0.0;
const float LEVER_CG_MM  = 0.0;

const float GRAVITY = 9.81;

// Vitesse "rampante" : assez lente pour que le couple d'inertie soit
// negligeable devant le couple de gravite. C'est le regime ou le moteur
// donne son maximum (le couple de decrochage s'effondre avec la vitesse) ;
// l'essai 'c' compare justement ce regime au regime nominal.
const float CREEP_RPM_OUTPUT   = 5.0;
const float CREEP_ACCEL_STEPS  = 20000.0;

// Essai de couple 'c' : on part sous l'horizontale et on la traverse en
// regime etabli, pour que le point le plus dur (cos(theta) = 1) ne soit pas
// masque par la phase d'acceleration.
//
// Les valeurs ci-dessous ne sont pas libres, elles decoulent de la rampe.
// A 50 000 pas/s^2, atteindre 13 939 pas/s demande 1 943 pas, soit 41,8 deg.
// Partir de -50 deg place donc la fin de rampe a -8 deg : le palier a
// vitesse constante s'etend de -8 a +8 deg, centre sur l'horizontale.
// Une premiere version partait de -25 deg sur 90 deg avec l'acceleration
// rampante : le profil devenait triangulaire et la vitesse nominale
// n'etait JAMAIS atteinte (32,8 RPM au lieu de 50) -- la passe qui compte
// ne mesurait pas ce qu'elle annoncait.
const float TORQUE_TEST_BELOW_DEG = 50.0;  // descente prealable sous l'horizontale
const float TORQUE_TEST_SPAN_DEG  = 100.0; // montee de -50 deg a +50 deg

// Acceleration de la passe nominale. Assez haute pour atteindre la vitesse
// nominale avant l'horizontale, assez basse pour ne pas transformer l'essai
// de couple en essai d'acceleration (c'est l'objet de 'B'). A 423 g / 110 mm
// le couple dynamique qu'elle demande vaut ~21 % du couple statique.
const float TORQUE_TEST_NOMINAL_ACCEL = 50000.0;

// Balayage d'acceleration 'B' : montee depuis l'horizontale, la ou le
// couple de gravite est maximal. Progression geometrique : une progression
// lineaire gaspillerait la moitie des paliers dans le bas de la plage, sans
// interet.
// Reperes : 92 928 pas/s^2 = 2 000 deg/s^2 = la valeur d'attente de la
// config ; 1 000 000 pas/s^2 = 21 520 deg/s^2 = le defaut actuel de ce
// firmware, qui passe A VIDE mais n'a jamais ete eprouve en charge.
const float ACCEL_TEST_SPAN_DEG   = 30.0; // reduit de 70 (2026-08-10) : la masse ne tient pas sur le banc au-dela de +/-30 deg

// ZOOM (2026-08-10) : plage resserree a 300 g/110 mm, pas fin (x1.05).
// Premier zoom (605 733-787 452, cf. historique git) invalide : le palier
// de depart, pourtant tenu 4/4 en balayage large (x1.3), ne tenait plus une
// fois reteste isole -- reproductibilite douteuse pres du seuil, la plage
// est donc rouverte plus bas (8 000-15 000 deg/s^2) pour relocaliser la
// rupture au lieu de la supposer connue. Balayage large d'origine, a
// restaurer pour tester une autre masse : START=20000 (~430 deg/s^2),
// END=1000000 (~21 520 deg/s^2), NUM/DEN=13/10 (x1.3).
const long  ACCEL_SWEEP_START     = 371711;  // ~8 000 deg/s^2
const long  ACCEL_SWEEP_END       = 696958;  // ~15 000 deg/s^2
const long  ACCEL_SWEEP_NUM       = 21;      // numerateur du facteur (21/20 = x1.05)
const long  ACCEL_SWEEP_DEN       = 20;

// Seuils de verdict. La resolution encodeur est de 360/4096 = 0.088 deg :
// 2 deg valent 23 comptes, tres au-dessus du bruit, et bien en-dessous de
// ce que produit un vrai decrochage (des dizaines de degres).
const float ECART_DECROCHAGE_DEG = 2.0;  // au-dela : palier declare en echec
const float ECART_ARRET_DEG      = 10.0; // au-dela : balayage interrompu

// Butee logicielle, comptee depuis le zero encodeur (l'horizontale). Le banc
// n'ayant pas de fin de course, c'est la seule chose qui empeche un essai de
// partir dans le decor. Large devant les besoins reels (l'essai de couple va
// de -25 a +65 deg, le balayage d'acceleration de 0 a +30 deg) mais assez
// serre pour arreter un mouvement aberrant.
const float TRAVEL_LIMIT_DEG = 120.0;

bool motionActive = false;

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

// ===========================================================================
//  Essais sous charge (points 3.10 et 3.11)
// ===========================================================================

long stepsForDeg(float deg)  { return (long)round(deg / 360.0 * STEPS_PER_OUTPUT_REV); }
long countsForDeg(float deg) { return (long)round(deg / 360.0 * ENCODER_COUNTS_PER_REV); }
float degForCounts(long c)   { return (float)c * 360.0 / (float)ENCODER_COUNTS_PER_REV; }

float creepStepsPerSec() { return STEPS_PER_OUTPUT_REV * CREEP_RPM_OUTPUT / 60.0; }

// Angle vu par l'encodeur, compte depuis le zero pose par 'r'. Par
// convention de protocole, ce zero est l'HORIZONTALE.
float encoderDeg() { return degForCounts(readEncoderCount() * ENCODER_DIR_SIGN); }

// Couple de gravite applique a l'arbre de sortie, bras horizontal.
// tau = m*g*r, somme de la masse ajoutee et du bras nu.
float appliedTorqueNm() {
  float t_load  = (loadMassG / 1000.0) * GRAVITY * (leverArmMm / 1000.0);
  float t_lever = (LEVER_MASS_G / 1000.0) * GRAVITY * (LEVER_CG_MM / 1000.0);
  return t_load + t_lever;
}

// Deplacement en degres, qui tient a jour la position commandee (pour que
// 'p' reste lisible entre deux essais).
//
// BUTEE LOGICIELLE. Le banc n'a aucune fin de course : rien, materiellement,
// n'arrete un mouvement qui part dans le decor. La seule protection est donc
// ici, et elle est rapportee au zero encodeur, c'est-a-dire a l'horizontale.
// Elle ne s'applique qu'aux essais en charge : doOneRevolution (points 3.8 /
// 3.9) fait deux tours complets et passe par moveSteps sans passer par ici,
// ce qui reste voulu -- a vide, l'arbre tourne librement.
bool moveDeg(float deg, bool forward, float vmax, float accel) {
  float cible = encoderDeg() + (forward ? deg : -deg);
  if (fabs(cible) > TRAVEL_LIMIT_DEG) {
    Serial.print(F("!! Mouvement refuse : irait a "));
    Serial.print(cible, 1);
    Serial.print(F(" deg, hors butee logicielle +/-"));
    Serial.print(TRAVEL_LIMIT_DEG, 0);
    Serial.println(F(" deg. Ramener le bras et refaire 'r' a l'horizontale."));
    return false;
  }
  long n = stepsForDeg(deg);
  bool ok = moveSteps(n, forward, vmax, accel, false);
  commandedSteps += forward ? n : -n;
  return ok;
}

// Retour a l'horizontale RECALE SUR L'ENCODEUR, et non sur le compte de
// pas. C'est ce qui rend un balayage exploitable : si un palier a perdu des
// pas, revenir du meme nombre de pas qu'a l'aller reporterait l'erreur sur
// tous les paliers suivants, et on ne saurait plus lequel a decroche.
bool returnToHorizontal() {
  float err = encoderDeg();
  if (fabs(err) < 0.2) return true; // deja au zero, a la resolution pres
  bool up = (err < 0);              // en dessous de l'horizontale -> remonter
  return moveDeg(fabs(err), up, creepStepsPerSec(), CREEP_ACCEL_STEPS);
}

void printLoadConditions() {
  Serial.print(F("# masse "));
  Serial.print(loadMassG, 0);
  Serial.print(F(" g a "));
  Serial.print(leverArmMm, 0);
  Serial.print(F(" mm"));
  if (LEVER_MASS_G > 0) {
    Serial.print(F(" + bras nu "));
    Serial.print(LEVER_MASS_G, 0);
    Serial.print(F(" g a "));
    Serial.print(LEVER_CG_MM, 0);
    Serial.print(F(" mm"));
  } else {
    Serial.print(F(" (bras nu neglige, cf. LEVER_MASS_G)"));
  }
  Serial.print(F("  ->  couple sortie "));
  Serial.print(appliedTorqueNm(), 3);
  Serial.println(F(" N.m"));
}

// --- 'c' : essai de couple -------------------------------------------------
// Traverse l'horizontale en regime etabli, une fois a vitesse rampante, une
// fois a vitesse nominale. La comparaison des deux est le vrai resultat : le
// couple de decrochage d'un pas-a-pas s'effondre avec la vitesse, et c'est
// en mouvement, pas a l'arret, que le robot doit tenir sa charge.
void runTorqueTest() {
  Serial.println(F(">> Essai de couple (point 3.10)"));
  printLoadConditions();
  Serial.println(F("Regime;Vmax_pas_s;Vmax_RPM;Ecart_comptes;Ecart_deg;Verdict"));

  float vitesses[2] = { creepStepsPerSec(), maxSpeedStepsPerSec };
  float accels[2]   = { CREEP_ACCEL_STEPS, TORQUE_TEST_NOMINAL_ACCEL };
  const __FlashStringHelper* noms[2] = { F("rampant"), F("nominal") };

  running = true; // permet l'arret par 's' pendant les mouvements
  for (uint8_t i = 0; i < 2; i++) {
    if (!returnToHorizontal() || !running) break;

    // Se placer sous l'horizontale : la gravite aide, ce trajet ne teste rien.
    if (!moveDeg(TORQUE_TEST_BELOW_DEG, false, creepStepsPerSec(), CREEP_ACCEL_STEPS)) break;

    // La montee, elle, traverse cos(theta) = 1 a vitesse etablie.
    long encStart = readEncoderCount();
    if (!moveDeg(TORQUE_TEST_SPAN_DEG, true, vitesses[i], accels[i])) break;
    long encEnd = readEncoderCount();

    long mesure   = (encEnd - encStart) * ENCODER_DIR_SIGN;
    long attendu  = countsForDeg(TORQUE_TEST_SPAN_DEG);
    long ecart    = mesure - attendu;
    float ecartDeg = degForCounts(ecart);

    Serial.print(noms[i]);
    Serial.print(F(";"));
    Serial.print(vitesses[i], 0);
    Serial.print(F(";"));
    Serial.print(60.0 * vitesses[i] / STEPS_PER_OUTPUT_REV, 2);
    Serial.print(F(";"));
    Serial.print(ecart);
    Serial.print(F(";"));
    Serial.print(ecartDeg, 2);
    Serial.print(F(";"));
    Serial.println(fabs(ecartDeg) > ECART_DECROCHAGE_DEG ? F("DECROCHE") : F("tenu"));

    if (fabs(ecartDeg) > ECART_ARRET_DEG) {
      Serial.println(F("# ecart majeur : position perdue, essai interrompu."));
      Serial.println(F("# Verifier le trait de feutre courroie/poulie AVANT de relancer."));
      break;
    }
  }
  returnToHorizontal();
  running = false;
  Serial.println(F(">> Essai de couple termine (bras ramene a l'horizontale)"));
}

// --- 'B' : balayage d'acceleration ----------------------------------------
// Montee depuis l'horizontale, la ou le couple de gravite est maximal, avec
// une acceleration croissante. Repond a Q2 -- mais la reponse est une COURBE
// en fonction de la charge, pas un nombre : refaire le balayage pour chaque
// masse et c'est la pente qui se transpose au robot, pas le point.
void runAccelSweep() {
  Serial.println(F(">> Balayage d'acceleration (point 3.11, question Q2)"));
  printLoadConditions();
  Serial.print(F("# montee de "));
  Serial.print(ACCEL_TEST_SPAN_DEG, 0);
  Serial.print(F(" deg, Vmax fixee a "));
  Serial.print(maxSpeedStepsPerSec, 0);
  Serial.println(F(" pas/s ('s' pour interrompre)"));
  Serial.println(F("Accel_pas_s2;Accel_deg_s2;Triangulaire;Ecart_comptes;Ecart_deg;Verdict"));

  long totalSteps = stepsForDeg(ACCEL_TEST_SPAN_DEG);

  running = true;
  for (long a = ACCEL_SWEEP_START; a <= ACCEL_SWEEP_END; a = (a * ACCEL_SWEEP_NUM) / ACCEL_SWEEP_DEN) {
    if (!returnToHorizontal() || !running) break;

    // Profil reellement obtenu : a faible acceleration, la rampe mange tout
    // le trajet et Vmax n'est jamais atteinte. Ce n'est pas un defaut -- on
    // teste l'acceleration -- mais il faut savoir lire le CSV en le sachant.
    long accelSteps = (long)((maxSpeedStepsPerSec * maxSpeedStepsPerSec) / (2.0 * (float)a));
    bool triangulaire = (2 * accelSteps >= totalSteps);

    long encStart = readEncoderCount();
    if (!moveSteps(totalSteps, true, maxSpeedStepsPerSec, (float)a, false)) break;
    commandedSteps += totalSteps;
    long encEnd = readEncoderCount();

    long mesure    = (encEnd - encStart) * ENCODER_DIR_SIGN;
    long ecart     = mesure - countsForDeg(ACCEL_TEST_SPAN_DEG);
    float ecartDeg = degForCounts(ecart);

    Serial.print(a);
    Serial.print(F(";"));
    Serial.print((float)a * 360.0 / STEPS_PER_OUTPUT_REV, 0);
    Serial.print(F(";"));
    Serial.print(triangulaire ? 1 : 0);
    Serial.print(F(";"));
    Serial.print(ecart);
    Serial.print(F(";"));
    Serial.print(ecartDeg, 2);
    Serial.print(F(";"));
    Serial.println(fabs(ecartDeg) > ECART_DECROCHAGE_DEG ? F("DECROCHE") : F("tenu"));

    if (fabs(ecartDeg) > ECART_ARRET_DEG) {
      Serial.println(F("# ecart majeur : position perdue, balayage interrompu."));
      Serial.println(F("# Verifier le trait de feutre courroie/poulie AVANT de relancer."));
      break;
    }
  }
  returnToHorizontal();
  running = false;
  Serial.println(F(">> Balayage termine (bras ramene a l'horizontale)"));
}

// --- 'o' : va-et-vient +/-30 deg autour du zero ---------------------------
// L'essai le plus simple qui teste quelque chose : on balaye la plage ou le
// couple de gravite est maximal, en aller-retour, et on regarde si l'encodeur
// decroche. Amplitude volontairement courte (60 deg de course) pour que la
// charge ne parte jamais loin de l'horizontale.
const int   OSC_CYCLES  = 20;
const float OSC_HALF_DEG = 30.0;

void runOscillation() {
  Serial.println(F(">> Va-et-vient +/-30 deg (point 3.10)"));
  printLoadConditions();
  Serial.println(F("Cycle;Ecart_cycle_deg;Ecart_cumule_deg;Verdict"));

  running = true;
  long encRef = readEncoderCount();

  // Zero -> +30 deg pour se placer a une extremite.
  if (!moveDeg(OSC_HALF_DEG, true, maxSpeedStepsPerSec, accelStepsPerSec2)) {
    running = false;
    return;
  }

  for (int c = 1; c <= OSC_CYCLES && running; c++) {
    long encAvant = readEncoderCount();

    if (!moveDeg(2 * OSC_HALF_DEG, false, maxSpeedStepsPerSec, accelStepsPerSec2)) break;
    if (!moveDeg(2 * OSC_HALF_DEG, true, maxSpeedStepsPerSec, accelStepsPerSec2)) break;

    // Un aller-retour complet doit ramener exactement au meme endroit :
    // l'ecart par cycle est donc directement la perte de pas, sans avoir a
    // modeliser quoi que ce soit.
    float ecartCycle  = degForCounts((readEncoderCount() - encAvant) * ENCODER_DIR_SIGN);
    float ecartCumule = degForCounts((readEncoderCount() - encRef) * ENCODER_DIR_SIGN) - OSC_HALF_DEG;

    Serial.print(c);
    Serial.print(F(";"));
    Serial.print(ecartCycle, 2);
    Serial.print(F(";"));
    Serial.print(ecartCumule, 2);
    Serial.print(F(";"));
    Serial.println(fabs(ecartCycle) > ECART_DECROCHAGE_DEG ? F("DECROCHE") : F("tenu"));

    if (fabs(ecartCumule) > ECART_ARRET_DEG) {
      Serial.println(F("# derive majeure : arret."));
      break;
    }
  }

  running = false;
  moveDeg(OSC_HALF_DEG, false, creepStepsPerSec(), CREEP_ACCEL_STEPS); // revenir vers le zero
  Serial.println(F(">> Va-et-vient termine"));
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
  Serial.println(F("  --- essais sous charge (bras de levier + masse) ---"));
  Serial.println(F("  m<n> = masse posee, en g (ex : m1200)"));
  Serial.println(F("  l<n> = rayon d'accrochage, en mm (ex : l110)"));
  Serial.println(F("  v<n> = vitesse max, en RPM de sortie (ex : v25)"));
  Serial.println(F("  A<n> = acceleration, en deg/s2 de sortie (ex : A200)"));
  Serial.println(F("  u = essai de sens (10 deg lents) : \"avant\" doit MONTER"));
  Serial.println(F("  o = va-et-vient +/-30 deg, 20 cycles, CSV ecart par cycle"));
  Serial.println(F("  c = essai de COUPLE (traverse l'horizontale, rampant puis nominal)"));
  Serial.println(F("  B = balayage d'ACCELERATION (Q2)"));
  Serial.println(F("  Protocole : bras a l'HORIZONTALE, 'r' pour y poser le zero,"));
  Serial.println(F("  'u' pour verifier le sens, puis 'c' ou 'B'."));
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

// Mouvement generique : N pas, dans un sens, avec sa propre vitesse max et
// sa propre acceleration. Extrait de doOneRevolution (dont le comportement
// est inchange, cf. le wrapper juste en-dessous) parce que les essais sous
// charge ont besoin de deplacements courts et de rampes choisies, pas de
// deux tours a la vitesse courante.
// Renvoie false si un arret a ete demande pendant le mouvement.
bool moveSteps(long totalSteps, bool forward, float vmax, float accel, bool verbose) {
  if (totalSteps <= 0) return true;

  digitalWrite(DIR_PIN, forward ? HIGH : LOW);
  delayMicroseconds(5);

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

  if (verbose) {
    Serial.print(F("Profil : accel="));
    Serial.print(accelSteps);
    Serial.print(F(" cruise="));
    Serial.print(cruiseSteps);
    Serial.print(F(" decel="));
    Serial.println(decelSteps);
  }

  motionActive = true;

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
      if (checkSerialAbort()) { motionActive = false; return false; }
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
      if (checkSerialAbort()) { motionActive = false; return false; }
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
        if (checkSerialAbort()) { motionActive = false; return false; }
      }
      n--;
      if (n >= 1) {
        cd = cd * (4.0 * n + 1.0) / (4.0 * n - 1.0); // recurrence inverse : delai suivant (plus lent)
      }
    }
  }

  motionActive = false;
  return true;
}

// Comportement d'origine (point 3.8/3.9) : deux tours de sortie, a la
// vitesse et a l'acceleration courantes, profil imprime avant de partir.
void doOneRevolution(bool forward) {
  moveSteps(2 * STEPS_PER_OUTPUT_REV, forward, maxSpeedStepsPerSec, accelStepsPerSec2, true);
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
      if (loadMassG > 0) {
        Serial.println(F("!! MASSE DECLAREE SUR LE BRAS : plus rien ne la retient."));
      }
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

    // --- essais sous charge (points 3.10 / 3.11) ---
    // 'm' et 'l' lisent un nombre a la suite (Serial.parseInt bloque jusqu'a
    // 1 s) : interdits en mouvement, ou ce blocage detruirait le timing des
    // impulsions.
    case 'm':
      if (motionActive) break;
      loadMassG = (float)Serial.parseInt();
      printLoadConditions();
      break;
    case 'l':
      if (motionActive) break;
      leverArmMm = (float)Serial.parseInt();
      printLoadConditions();
      break;
    // Vitesse en RPM de SORTIE, directement. '+' et '-' avancent par pas de
    // 5 000 pas/s, ce qui ne permet pas de viser une valeur ronde : depuis
    // 13 939 pas/s (50 RPM) ils donnent 32 ou 14 RPM, jamais 25. Pour
    // comparer des essais entre eux il faut choisir la vitesse, pas la subir.
    case 'v':
      if (motionActive) break;
      {
        long rpm = Serial.parseInt();
        if (rpm > 0) {
          maxSpeedStepsPerSec = STEPS_PER_OUTPUT_REV * (float)rpm / 60.0;
          printStatus();
        }
      }
      break;
    // Acceleration en deg/s^2 de SORTIE : c'est l'unite de joint_accel_max
    // dans la config du robot, donc celle dans laquelle la reponse a Q2
    // doit tomber. Evite de raisonner en pas/s^2 et de convertir a la main.
    case 'A':
      if (motionActive) break;
      {
        long degs2 = Serial.parseInt();
        if (degs2 > 0) {
          accelStepsPerSec2 = (float)degs2 * STEPS_PER_OUTPUT_REV / 360.0;
          printStatus();
        }
      }
      break;
    // 30 deg et non 10 : a 5 RPM, 10 deg passent en un tiers de seconde,
    // trop court pour trancher a l'oeil. 30 deg durent ~1 s.
    // ALLER-RETOUR, et non aller simple : une verification doit rendre le
    // banc dans l'etat ou elle l'a trouve. Un aller simple relance deux fois
    // cumule 60 deg, et comme 'r' remet a zero les COMPTEURS et non le BRAS,
    // ce cumul devient invisible dans les chiffres tout en etant bien reel
    // dans le mecanisme. Le banc n'a pas de fin de course pour rattraper ca.
    case 'u':
      if (running) break;
      Serial.println(F(">> Essai de sens : 30 deg en avant, pause, puis retour au depart."));
      if (moveDeg(30.0, true, creepStepsPerSec(), CREEP_ACCEL_STEPS)) {
        delay(1000); // le temps de voir ou le bras s'est arrete
        moveDeg(30.0, false, creepStepsPerSec(), CREEP_ACCEL_STEPS);
        Serial.println(F(">> Retour effectue, bras au point de depart."));
      }
      Serial.println(F(">> Si le bras est DESCENDU a l'aller : inverser DIR avant de charger."));
      break;
    case 'o':
      if (running) {
        Serial.println(F(">> Arrete d'abord le mouvement en cours (s)"));
      } else {
        runOscillation();
      }
      break;
    case 'c':
      if (running) {
        Serial.println(F(">> Arrete d'abord le mouvement en cours (s)"));
      } else {
        runTorqueTest();
      }
      break;
    case 'B':
      if (running) {
        Serial.println(F(">> Arrete d'abord le mouvement en cours (s)"));
      } else {
        runAccelSweep();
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
