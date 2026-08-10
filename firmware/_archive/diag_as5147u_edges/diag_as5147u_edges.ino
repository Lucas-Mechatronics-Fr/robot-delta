/*
  Diagnostic AS5147U - capture des fronts sur la broche PWM/I (-> A0)
  ---------------------------------------------------------------------------
  Suite au diag PWM initial (diag_as5147u_pwm) : pulseIn ne voit "aucun
  signal", mais un multimetre montre de petits pics (~0.01V) uniquement
  quand on tourne l'arbre a la main. Ce n'est pas compatible avec un vrai
  PWM continu (qui, meme a l'arret, oscille en permanence a qq kHz avec
  une tension moyenne non nulle) : ca ressemble plutot a un signal rare
  et etroit (impulsion d'index une fois par tour, ou commutation UVW
  quelques fois par tour), que pulseIn en polling avec delay(200) rate
  presque a chaque fois.

  Ce sketch capture TOUS les fronts par interruption (pin change sur A0,
  meme principe que le decodage encodeur) et affiche le nombre total de
  fronts + l'intervalle min/max entre eux, pour identifier la nature
  reelle du signal :
    - 0 front, meme en tournant lentement sur un tour complet -> vraiment
      rien ne sort de cette broche (probleme plus en amont : cablage,
      pin errone sur le module, ou puce HS).
    - des milliers de fronts/seconde en continu, meme a l'arret -> vrai
      PWM (frequence typique ~1-4 kHz) -> le probleme precedent etait
      juste que pulseIn+delay(200) le ratait, pas que le signal etait
      absent.
    - ~1 a 2 fronts par tour complet -> impulsion d'index (I), pas de PWM
      actif sur cette broche actuellement.
    - quelques fronts par tour (nombre lie aux paires de poles) -> sortie
      de commutation U/V/W -> confirme la suspicion du point 3.3.

  Cablage : identique au diag PWM (broche I -> A0, VCC -> 5V, GND -> GND).

  Utilisation : envoyer 'r' pour remettre les compteurs a zero, puis
  tourner l'arbre a la main lentement sur EXACTEMENT un tour complet,
  et lire le nombre de fronts affiche.

  Commandes serie :
    r = remet a zero le compteur de fronts et les intervalles min/max
*/

const int SIGNAL_PIN = A0; // PC0 / PCINT8

volatile unsigned long edgeCount   = 0;
volatile unsigned long lastEdgeUs  = 0;
volatile unsigned long minGapUs    = 0xFFFFFFFFUL;
volatile unsigned long maxGapUs    = 0;
volatile uint8_t       lastPinState = 0;

ISR(PCINT1_vect) {
  uint8_t state = (PINC >> 0) & 0x01; // A0 = PC0
  if (state != lastPinState) {
    unsigned long now = micros();
    if (edgeCount > 0) {
      unsigned long gap = now - lastEdgeUs;
      if (gap < minGapUs) minGapUs = gap;
      if (gap > maxGapUs) maxGapUs = gap;
    }
    lastEdgeUs = now;
    edgeCount++;
    lastPinState = state;
  }
}

void resetCounters() {
  noInterrupts();
  edgeCount    = 0;
  minGapUs     = 0xFFFFFFFFUL;
  maxGapUs     = 0;
  lastPinState = (PINC >> 0) & 0x01;
  interrupts();
  Serial.println(F(">> Compteurs remis a zero - tourne l'arbre sur un tour complet"));
}

void setup() {
  Serial.begin(115200);
  pinMode(SIGNAL_PIN, INPUT);
  lastPinState = (PINC >> 0) & 0x01;
  PCMSK1 |= (1 << PCINT8); // active PCINT sur A0
  PCICR  |= (1 << PCIE1);

  Serial.println(F("=== Diagnostic AS5147U - capture de fronts sur A0 ==="));
  Serial.println(F("Envoie 'r' puis tourne l'arbre lentement sur UN tour complet."));
  Serial.println(F("Commande : r = remise a zero"));
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') {
    resetCounters();
  }

  static unsigned long lastPrintMs = 0;
  if (millis() - lastPrintMs >= 500) {
    lastPrintMs = millis();

    unsigned long count, minGap, maxGap;
    noInterrupts();
    count  = edgeCount;
    minGap = minGapUs;
    maxGap = maxGapUs;
    interrupts();

    Serial.print(F("fronts totaux="));
    Serial.print(count);
    if (count > 1) {
      Serial.print(F("  intervalle min="));
      Serial.print(minGap);
      Serial.print(F("us  max="));
      Serial.print(maxGap);
      Serial.print(F("us"));
    }
    Serial.println();
  }
}
