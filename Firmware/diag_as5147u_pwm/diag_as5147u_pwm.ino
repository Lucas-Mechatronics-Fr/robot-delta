/*
  Diagnostic AS5147U - lecture de la sortie PWM (broche I -> A0)
  ---------------------------------------------------------------------------
  Objectif : verifier si le capteur mesure reellement un angle, independamment
  de la question du mode ABI (A/B). Si l'angle affiche suit bien la rotation
  manuelle de l'arbre, le chip et le cablage PWM sont OK -> le probleme des
  tours precedents (encodeur quasi muet sur A/B) vient bien du mode/config
  du chip (UVW vs ABI, cf. bit OTP UVW_ABI), pas d'un capteur mort ou d'un
  probleme d'aimant/alignement.

  Cablage : PWM (pin I) -> A0, VCC -> 5V, GND -> GND (pas besoin de A/B ici)

  Utilisation : ouvrir le moniteur serie (115200 bauds), tourner l'arbre de
  sortie A LA MAIN lentement, observer si "angle~=" suit le mouvement.
*/

const int PWM_PIN = A0;

void setup() {
  Serial.begin(115200);
  pinMode(PWM_PIN, INPUT);
  Serial.println(F("=== Diagnostic PWM AS5147U (broche I -> A0) ==="));
  Serial.println(F("Tourne l'arbre de sortie a la main et observe si l'angle suit."));
}

void loop() {
  unsigned long highUs = pulseIn(PWM_PIN, HIGH, 10000UL); // timeout 10 ms
  unsigned long lowUs  = pulseIn(PWM_PIN, LOW, 10000UL);
  unsigned long period = highUs + lowUs;

  if (period == 0) {
    Serial.println(F("Pas de signal PWM detecte sur A0 (timeout pulseIn) - verifier cablage/alimentation"));
  } else {
    float duty = (float)highUs / (float)period;
    float angleDeg = duty * 360.0;
    Serial.print(F("high="));
    Serial.print(highUs);
    Serial.print(F("us  low="));
    Serial.print(lowUs);
    Serial.print(F("us  periode="));
    Serial.print(period);
    Serial.print(F("us  duty="));
    Serial.print(duty * 100.0, 1);
    Serial.print(F("%  angle~="));
    Serial.print(angleDeg, 1);
    Serial.println(F(" deg"));
  }

  delay(200);
}
