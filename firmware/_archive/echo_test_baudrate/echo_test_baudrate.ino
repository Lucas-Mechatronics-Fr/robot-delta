/*
  Test d'echo pour valider le debit serie (question Q1/Q4 de
  documentations/architecture/07-questions-ouvertes.md).

  Renvoie sur le port serie, en echo, chaque octet recu - rien d'autre.
  Sert a verifier qu'un clone Arduino (pont USB-serie CH340 ou autre)
  tient un debit donne sans erreur, avant de retenir 250000 baud pour
  de bon (repli sans consequence vers 115200 sinon, voir 06-limites-
  materielles.md).

  Usage : flasher ce sketch, puis lancer
    python firmware/tools/test_baudrate_250000.py --port COMx --baud 250000
  et, en repli, avec --baud 115200.
*/

const long BAUD = 250000;

void setup() {
  Serial.begin(BAUD);
}

void loop() {
  if (Serial.available() > 0) {
    Serial.write(Serial.read());
  }
}
