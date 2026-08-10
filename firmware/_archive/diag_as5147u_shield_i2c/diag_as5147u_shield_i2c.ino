/*
  Diagnostic AS5147U - comptage brut de fronts sur A4/A5 (tete I2C du CNC Shield)
  ---------------------------------------------------------------------------
  Suite du point 3.6 : stream_position_as5147u + capture_position.py ont
  donne un resultat plat (0.00 fixe, aucune variation) une fois A/B recables
  sur A4/A5. Ce resultat est different de celui obtenu sur D9/D10 (petit
  bruit 0 a -0.02deg, donc des interruptions se declenchaient bel et bien
  la-bas) : "exactement 0.00" peut vouloir dire "aucun front n'atteint la
  broche" (probleme de cablage/continuite) plutot qu'un signal filtre/
  attenue. Ce sketch tranche : il compte les fronts bruts sur A et B
  independamment, sans decodage quadrature ni conversion en angle, meme
  principe que diag_as5147u_abi_direct (qui avait fait ce diagnostic avec
  succes sur D8/D9/D10 en bypass total du shield).

  Cablage (identique au test 3.6 tentative 2) :
    A   -> A4 (SDA)
    B   -> A5 (SCL)
    VCC -> 5V
    GND -> GND

  A4/A5 sont dans le groupe d'interruption PCINT1 (PORTC), contrairement
  a D8/D9/D10 qui sont en PCINT0 (PORTB) - d'ou une routine separee.

  Interpretation :
    - 0 front sur A et B, meme en tournant l'arbre a la main -> le signal
      n'atteint vraiment pas la broche (cablage/continuite a verifier :
      connecteur, tete I2C du shield reellement reliee a A4/A5, etc.),
      pas un probleme de filtrage.
    - des fronts qui apparaissent en tournant l'arbre (meme rares/irreguliers)
      -> le signal atteint bien la broche, donc le probleme est ailleurs
      (attenuation, bruit, ou un bug dans le decodage quadrature du sketch
      stream_position_as5147u/test_vitesse_accel_encodeur_delta).

  Commandes serie :
    r = remet a zero tous les compteurs
*/

const uint8_t NUM_CHANNELS = 2;
const char* CHANNEL_NAMES[NUM_CHANNELS] = {"A(A4)", "B(A5)"};
// Bits dans PINC : A4=PC4(PCINT12), A5=PC5(PCINT13)
const uint8_t CHANNEL_BITS[NUM_CHANNELS] = {4, 5};

volatile unsigned long edgeCount[NUM_CHANNELS]  = {0, 0};
volatile unsigned long lastEdgeUs[NUM_CHANNELS] = {0, 0};
volatile unsigned long minGapUs[NUM_CHANNELS]   = {0xFFFFFFFFUL, 0xFFFFFFFFUL};
volatile unsigned long maxGapUs[NUM_CHANNELS]   = {0, 0};
volatile uint8_t lastState = 0;

ISR(PCINT1_vect) {
  unsigned long now = micros();
  uint8_t pinc = PINC;
  uint8_t changed = pinc ^ lastState;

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
  lastState = pinc;
}

void resetCounters() {
  noInterrupts();
  for (uint8_t ch = 0; ch < NUM_CHANNELS; ch++) {
    edgeCount[ch] = 0;
    minGapUs[ch]  = 0xFFFFFFFFUL;
    maxGapUs[ch]  = 0;
  }
  lastState = PINC;
  interrupts();
  Serial.println(F(">> Compteurs remis a zero - tourne l'arbre sur un tour complet"));
}

void setup() {
  Serial.begin(115200);
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);

  lastState = PINC;
  PCMSK1 |= (1 << PCINT12) | (1 << PCINT13); // A4, A5
  PCICR  |= (1 << PCIE1);

  Serial.println(F("=== Diagnostic AS5147U A/B - tete I2C du CNC Shield (A4/A5) ==="));
  Serial.println(F("Cablage : A->A4(SDA)  B->A5(SCL)  VCC->5V  GND->GND"));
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
