/*
  Diagnostic AS5147U - A/B/I en direct sur Arduino Uno (bypass CNC Shield)
  ---------------------------------------------------------------------------
  Objectif : verifier A, B et I cables directement sur l'Arduino Uno, sans
  passer par le CNC Shield V3, pour ecarter un soupcon de filtrage RC sur
  le bloc "Abort/Hold/Resume" (ou sont normalement cables A/B) qui pourrait
  ecraser un signal quadrature rapide.

  Meme methode que diag_as5147u_edges (capture par interruption, comptage
  de fronts + intervalle min/max), mais sur les 3 voies A/B/I en parallele
  et dans les memes conditions electriques, pour comparer leur comportement.

  Rappel du resultat precedent (I -> A0 via le shield) : 2 fronts sur un
  tour complet, ecart ~1612us -> une seule impulsion etroite, coherente
  avec une impulsion d'Index (I), pas du PWM ni de la commutation UVW.

  Cablage (direct sur les pins Arduino Uno, shield debranche/ignore) :
    A   -> D8
    B   -> D9
    I   -> D10
    VCC -> 5V
    GND -> GND

  D8/D9/D10 sont dans le meme groupe d'interruption PCINT0 (PORTB), donc
  une seule routine d'interruption gere les 3 voies.

  Utilisation : envoyer 'r', tourner l'arbre a la main sur un tour complet,
  lire le nombre de fronts de chaque voie.
    - A/B toujours silencieux alors que I se comporte comme avant -> le
      shield n'etait pas en cause, le probleme est bien cote capteur/config
      (retour vers l'hypothese ABI/UVW, point 3.5).
    - A/B qui se reveillent avec plein de fronts (proche de 4096 x 4 sur un
      tour complet en mode ABI) -> confirme que le filtrage du CNC Shield
      etait la cause de 3.3, pas la configuration du capteur.

  Commandes serie :
    r = remet a zero tous les compteurs
*/

const uint8_t NUM_CHANNELS = 3;
const char* CHANNEL_NAMES[NUM_CHANNELS] = {"A", "B", "I"};
// Bits dans PINB : D8=PB0(PCINT0), D9=PB1(PCINT1), D10=PB2(PCINT2)
const uint8_t CHANNEL_BITS[NUM_CHANNELS] = {0, 1, 2};

volatile unsigned long edgeCount[NUM_CHANNELS]  = {0, 0, 0};
volatile unsigned long lastEdgeUs[NUM_CHANNELS] = {0, 0, 0};
volatile unsigned long minGapUs[NUM_CHANNELS]   = {0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL};
volatile unsigned long maxGapUs[NUM_CHANNELS]   = {0, 0, 0};
volatile uint8_t lastState = 0;

ISR(PCINT0_vect) {
  unsigned long now = micros();
  uint8_t pinb = PINB;
  uint8_t changed = pinb ^ lastState;

  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    uint8_t mask = (1 << CHANNEL_BITS[ch]);
    if (changed & mask) {
      if (edgeCount[ch] > 0) {
        unsigned long gap = now - lastEdgeUs[ch];
        if (gap < minGapUs[ch]) minGapUs[ch] = gap;
        if (gap > maxGapUs[ch]) maxGapUs[ch] = gap;
      }
      lastEdgeUs[ch] = now;
      edgeCount[ch]++;
    }
  }
  lastState = pinb;
}

void resetCounters() {
  noInterrupts();
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    edgeCount[ch] = 0;
    minGapUs[ch]  = 0xFFFFFFFFUL;
    maxGapUs[ch]  = 0;
  }
  lastState = PINB;
  interrupts();
  Serial.println(F(">> Compteurs remis a zero - tourne l'arbre sur un tour complet"));
}

void setup() {
  Serial.begin(115200);
  pinMode(8, INPUT_PULLUP);
  pinMode(9, INPUT_PULLUP);
  pinMode(10, INPUT_PULLUP);

  lastState = PINB;
  PCMSK0 |= (1 << PCINT0) | (1 << PCINT1) | (1 << PCINT2); // D8, D9, D10
  PCICR  |= (1 << PCIE0);

  Serial.println(F("=== Diagnostic AS5147U A/B/I - bypass CNC Shield ==="));
  Serial.println(F("Cablage : A->D8  B->D9  I->D10  VCC->5V  GND->GND"));
  Serial.println(F("Envoie 'r' puis tourne l'arbre lentement sur UN tour complet."));
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') {
    resetCounters();
  }

  static unsigned long lastPrintMs = 0;
  if (millis() - lastPrintMs >= 500) {
    lastPrintMs = millis();

    for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
      unsigned long count, minGap, maxGap;
      noInterrupts();
      count  = edgeCount[ch];
      minGap = minGapUs[ch];
      maxGap = maxGapUs[ch];
      interrupts();

      Serial.print(CHANNEL_NAMES[ch]);
      Serial.print(F(": fronts="));
      Serial.print(count);
      if (count > 1) {
        Serial.print(F("  min="));
        Serial.print(minGap);
        Serial.print(F("us max="));
        Serial.print(maxGap);
        Serial.print(F("us"));
      }
      Serial.print(F("   "));
    }
    Serial.println();
  }
}
