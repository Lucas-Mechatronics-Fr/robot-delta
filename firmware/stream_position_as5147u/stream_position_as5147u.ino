/*
  Streaming position encodeur AS5147U (quadrature A/B)
  ---------------------------------------------------------------------------
  Version minimale : uniquement la position, en streaming continu sur le
  port serie. La capture d'une fenetre de 10s et la generation du graphe
  sont faites cote PC par un script Python (firmware/tools/capture_position.py)
  qui ecoute ce flux - plus fiable que d'essayer de bufferiser/rejouer une
  capture depuis l'Uno (2 Ko de RAM seulement) ou de compter sur le Serial
  Plotter, qui n'affiche que ce qui arrive pendant qu'il est ouvert.

  Cablage (point 3.6, tentative 2 - via la tete I2C du CNC Shield) :
  Le premier essai via les tetes X-limit/Y-limit (D9/D10) a echoue avec
  le meme symptome qu'au point 3.3 (position quasi plate, non correlee
  au mouvement reel) : tout indique que les tetes "interrupteur" du
  shield (X/Y/Z-limit, Abort/Hold/Resume, SpnEn/SpnDir) sont toutes
  filtrees en RC pour l'anti-rebond, pas seulement le bloc Abort/Hold/
  Resume. La tete I2C (SDA/SCL = A4/A5) n'est a priori pas prevue pour
  du debounce -> candidate suivante.
    A   -> A4 (SDA)
    B   -> A5 (SCL)
    VCC -> 5V  (rail 5V/3.3V a cote des pins serie RX/TX)
    GND -> GND (meme rail)

  Resolution ABI de l'AS5147U : 4096 pas/tour (reglage usine), decodage
  X4 -> 16384 comptes/tour de sortie.

  Sortie serie (115200 bauds) : une ligne "Position:xx.xx" par echantillon,
  ~100 Hz, en continu.

  Commandes serie :
    r = remet la position a zero
*/

#include <avr/interrupt.h>

// reglage ABI de l'AS5147U (usine) : 4096 est deja le nombre de comptes
// quadrature par tour, PAS un nombre de lignes a multiplier par 4 (confirme
// au banc sur test_vitesse_accel_encodeur_delta.ino : mesure=-8190 pour un
// aller-retour de 2 tours, soit ~4096/tour).
const long ENCODER_COUNTS_PER_REV = 4096;
const int  ENCODER_DIR_SIGN       = 1; // mettre -1 si le signe mesure est inverse du sens attendu

// A4 = PC4 (PCINT12), A5 = PC5 (PCINT13) -> groupe PCINT1 (PORTC), pas PCINT0
volatile long    encoderCount = 0;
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
  uint8_t a = (pinc >> 4) & 0x01; // A4
  uint8_t b = (pinc >> 5) & 0x01; // A5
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

void resetPosition() {
  noInterrupts();
  encoderCount = 0;
  interrupts();
  lastEncState = currentEncState();
}

const unsigned long PERIOD_US = 10000; // 10 ms -> 100 Hz
unsigned long lastUs = 0;

void setup() {
  Serial.begin(115200);
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);
  lastEncState = currentEncState();
  PCMSK1 |= (1 << PCINT12) | (1 << PCINT13); // active PCINT sur A4 et A5
  PCICR  |= (1 << PCIE1);
  lastUs = micros();
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') {
    resetPosition();
  }

  unsigned long now = micros();
  if (now - lastUs >= PERIOD_US) {
    lastUs = now;
    long enc = readEncoderCount();
    float posDeg = 360.0 * enc * ENCODER_DIR_SIGN / ENCODER_COUNTS_PER_REV;
    Serial.print(F("Position:"));
    Serial.println(posDeg, 2);
  }
}
