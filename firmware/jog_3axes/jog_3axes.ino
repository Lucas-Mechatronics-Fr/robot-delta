/*
 * jog_3axes -- firmware de MISE EN SERVICE, 3 axes.
 *
 * Ce croquis n'est PAS le firmware de la phase 7. Il en implemente le
 * strict sous-ensemble qui permet de degrossir la mecanique :
 *
 *   PING, GET_INFO, GET_STATUS, MOTORS, JOG, SET_POS
 *
 * Il n'a NI buffer de segments, NI interpolation Bresenham, NI prise
 * d'origine. SEGMENT et START sont refuses par un NAK explicite : le
 * PC le verra tout de suite, plutot que d'executer une trajectoire a
 * moitie. `delta run` ne fonctionnera donc pas contre ce croquis --
 * c'est voulu.
 *
 * A quoi il sert : bouger les axes a la main (`delta jog`), les mener
 * de front pour rejoindre une position (`tools/jog_console.py`, `g`),
 * et poser un zero arbitraire (`delta setzero`) quand il n'y a pas
 * encore de fins de course.
 *
 * Ce qu'il ne sait toujours pas faire, et qui n'est PAS un detail :
 * trois jogs simultanes suivent chacun leur rampe, donc la droite
 * articulaire n'est exacte qu'au demarrage et a l'arrivee, jamais
 * imposee entre les deux. Une trajectoire cartesienne maitrisee
 * demande SEGMENT/START, c'est-a-dire la phase 7.
 *
 * Format des trames, machine d'etat et charges utiles : voir
 * documentations/architecture/05-communication-robot.md. Tout ecart
 * ici casse la poignee de main cote PC.
 *
 * ------------------------------------------------------------------
 * DEUX POINTS QUI ONT DICTE LA CONCEPTION
 *
 * 1. Le jog est NON BLOQUANT. Cote PC, `_command()` attend l'ACK
 *    pendant `io.timeout_s` (1,0 s dans configs/delta_v1.yaml). Un
 *    jog bloquant de plus d'une seconde ferait donc echouer la
 *    commande alors que le moteur tourne correctement. On acquitte
 *    des l'acceptation, et on emet les pas depuis loop().
 *
 * 2. La position est engagee A L'ACCEPTATION, pas a la fin du
 *    mouvement -- exactement la semantique de delta/robot/fake.py
 *    (`self._position[axis] += steps`). GET_STATUS renvoie donc la
 *    position COMMANDEE. Les deux implementations repondent pareil,
 *    ce qui est le seul moyen de garder fake.py utile comme
 *    reference.
 *
 * ------------------------------------------------------------------
 * ATTENTION -- CE QUE CE CROQUIS NE PROTEGE PAS
 *
 * Sans fins de course, RIEN ne borne la course. Les butees -20/+90
 * de la config ne sont verifiees que par le planificateur cote PC ;
 * un `--steps` trop grand ecrasera un bras contre sa butee mecanique
 * sans que le firmware s'y oppose. Petits increments, et zero pose
 * avant tout.
 *
 * Cible : Arduino Uno + CNC Shield V3 + A4988. 250 000 baud.
 */

// --- Brochage CNC Shield V3, mapping d'usine ---------------------
static const uint8_t STEP_PIN[3] = {2, 3, 4};   // X, Y, Z
static const uint8_t DIR_PIN[3]  = {5, 6, 7};
static const uint8_t EN_PIN      = 8;           // actif a l'etat BAS

// D2, D3, D4 sont PD2, PD3, PD4 : les trois broches STEP vivent dans
// le MEME port. C'est ce qui permet, depuis la 0.6, d'envoyer les
// trois impulsions par une seule ecriture -- donc au meme instant.
// Si le brochage change, verifier que les trois broches restent sur
// PORTD, sinon `serviceJog` devient faux en silence.
static const uint8_t STEP_MASK[3] = {1 << PD2, 1 << PD3, 1 << PD4};

// --- Identite annoncee dans INFO ---------------------------------
static const uint8_t PROTOCOL_VERSION = 1;
static const uint8_t FW_MAJOR = 0;   // 0.x = build partiel, pas la phase 7
// 0.2 : ajout du bit FLAG_JOG_ACTIVE dans STATUS. Le numero est monte
// parce que le 0.1 rendait un STATUS de MEME TAILLE avec drapeaux = 0 :
// rien, dans la trame, ne distinguait « pas de jog en cours » de « ce
// firmware ne sait pas repondre a la question ». Le PC croyait l'axe
// arrete, enchainait, et se faisait refuser le jog suivant par un
// BAD_STATE. Un changement de semantique sans changement de version est
// invisible jusqu'a ce qu'il coute une seance.
// 0.3 : un jog par axe, menes de front. Le blocage etait une seule
// variable -- une structure `JogMove` unique, donc un seul mouvement a
// la fois, donc des axes qui ne pouvaient que se suivre. Trois
// structures, et le PC peut lancer les trois axes a des cadences
// proportionnelles a leurs courses : ils partent et arrivent ensemble.
// La trame JOG de la doc 05 est INCHANGEE ; c'est le firmware qui
// cessait d'en accepter une deuxieme, pas le protocole qui l'interdisait.
// 0.4 : rampe de longueur PROPORTIONNELLE a la course de l'axe.
// Trois axes lances ensemble recevaient des cadences proportionnelles a
// leurs courses, mais tous la meme rampe de 300 pas : leurs profils de
// vitesse n'etaient donc pas semblables, ils derivaient les uns par
// rapport aux autres en cours de route et le chemin s'ecartait de la
// droite articulaire (jusqu'a 15 mm mesures en simulation a 12 000
// pas/s). Une rampe qui vaut toujours le cinquieme de la course rend
// les profils semblables : l'ecart tombe a 4,6 mm au pire.
//
// La cadence de DEPART, elle, reste absolue. Elle n'est pas un reglage
// mais la limite d'accrochage du moteur : la rendre proportionnelle
// ferait demarrer l'axe rapide a 3 000 pas/s d'un coup, tres au-dessus
// du couple disponible a l'arret. C'est ce qui empeche l'ecart de
// tomber a zero, et ce qui ne changera pas sans SEGMENT/START.
// 0.5 : rampe a ACCELERATION CONSTANTE (Austin/Leib, AVR446).
// La 0.4 faisait croitre la vitesse lineairement en NOMBRE DE PAS.
// Comme a = v.dv/ds, l'acceleration y montait avec la vitesse et
// valait le double de sa moyenne en fin de rampe : a 12 000 pas/s le
// pic atteignait 9 800 deg/s2 pour 8 100 admis. Et le debut de rampe,
// passe a 120 pas/s, mangeait les trois quarts du temps du mouvement.
// A acceleration constante, le meme trajet prend 0,181 s au lieu de
// 0,319 s ET redescend a 4 800 deg/s2. Le gain vient du fait qu'on ne
// s'attarde plus a basse vitesse.
// 0.6 : impulsions GROUPEES et division 16 bits. La 0.5 servait les
// trois axes l'un APRES l'autre dans loop(), chacun payant son
// impulsion (~11 us) et son calcul de delai (~17 us) avant que le
// suivant soit servi. Le dernier de la file encaissait le cumul.
//
// Ce retard ne se voyait NULLE PART : `nextStepUs += c` avance depuis
// l'echeance PREVUE, jamais depuis l'instant reel, donc la boucle
// rattrape et la duree totale reste exacte -- meme a 37 600 imp/s, ou
// la gigue simulee atteint pourtant 11 ms. Seule la REGULARITE des
// intervalles se degrade, et c'est elle qui desynchronise le moteur.
//
// Mesure sur le delta assemble, 2026-09-03 : un axe seul a 12 545
// pas/s est parfait, trois axes a la MEME cadence sautent. Meme
// regime moteur, meme courant : seul le total d'impulsions change.
// Seuil observe vers 20 000 imp/s.
//
// Deux corrections, aucune ne touche a la suite des delais :
//   - une seule ecriture de PORTD envoie les impulsions des axes dus,
//     donc plus de mise en file ; la comptabilite se fait apres coup ;
//   - `nextDelay` prend un chemin 16 bits quand les bornes le
//     permettent (~4 us au lieu de ~17).
// Gigue simulee a 3 axes / 27 000 imp/s : 67 % de l'intervalle -> 16 %.
static const uint8_t FW_MINOR = 6;
static const uint8_t N_AXES = 3;

// Doit correspondre a `io.buffer_slots` de la config, sinon la
// poignee de main refuse la connexion (client.py, HandshakeError).
// On n'a aucun buffer ; annoncer 32 est un mensonge ASSUME, rendu
// inoffensif par le fait que SEGMENT est toujours refuse.
static const uint8_t BUFFER_SLOTS = 32;

static const uint8_t MAX_PAYLOAD = 64;

// --- Types de messages (doc 05) ----------------------------------
enum : uint8_t {
  MSG_PING = 0x01, MSG_GET_INFO = 0x02,
  MSG_SEGMENT = 0x10, MSG_START = 0x11, MSG_ABORT = 0x12,
  MSG_HOLD = 0x13, MSG_RESUME = 0x14, MSG_FLUSH = 0x15,
  MSG_HOME = 0x20, MSG_SET_POS = 0x21, MSG_JOG = 0x22,
  MSG_MOTORS = 0x30, MSG_GET_STATUS = 0x31, MSG_GRIPPER = 0x32,
  MSG_ACK = 0x80, MSG_NAK = 0x81, MSG_STATUS = 0x82,
  MSG_EVENT = 0x83, MSG_INFO = 0x84, MSG_LOG = 0x85
};

enum : uint8_t {
  ST_BOOT = 0, ST_IDLE = 1, ST_HOMING = 2, ST_READY = 3,
  ST_RUNNING = 4, ST_HOLD = 5, ST_ALARM = 6
};

enum : uint8_t {
  NAK_BAD_LENGTH = 1, NAK_UNKNOWN_TYPE = 2, NAK_BUFFER_FULL = 3,
  NAK_BAD_STATE = 4, NAK_BAD_PARAM = 5
};

// --- Rampe du jog -------------------------------------------------
// Rampe trapezoidale a acceleration constante, methode d'Austin :
//
//   c0 = 0,676 . F . sqrt(2/a)          (delai du premier pas)
//   c_n = c_{n-1} - (2.c_{n-1} + reste) / (4n + 1)
//
// Trois details sans lesquels ca ne marche pas, tous verifies en
// simulant l'arithmetique ENTIERE avant d'ecrire ces lignes :
//
//  1. Le REPORT DU RESTE de la division. Sans lui, (2.c)/(4n+1) tombe
//     a zero des que c devient petit : la rampe se fige -- mesure au
//     pas 118 sur 312, a 4 274 pas/s au lieu de 12 000.
//  2. Le facteur 0,676 sur c0. La recurrence n'est exacte
//     qu'asymptotiquement ; son premier pas vaut 0,6.c0 quand la
//     solution exacte vaut 0,414.c0, et l'erreur se propage en
//     PROPORTION -- rampe 1,5x trop lente d'un bout a l'autre.
//  3. `cmin` arrondi au SUPERIEUR : la periode etant un entier de
//     microsecondes, l'arrondi au plus proche ferait depasser la
//     cadence demandee, donc la vitesse max mesuree au banc.
//
// L'acceleration n'est pas un reglage : elle decoule de la longueur
// de rampe, a = cadence^2 / (2 . rampe). C'est ce que la console
// calcule de son cote pour la comparer a la limite du banc.
static const uint8_t JOG_RAMP_DIV = 5;        // rampe = course / 5

// --- Etat ---------------------------------------------------------
static uint8_t  state = ST_BOOT;
static bool     motorsOn = false;
static int32_t  position[3] = {0, 0, 0};   // pas, position COMMANDEE
static uint16_t crcErrors = 0;

struct JogMove {
  bool     active;
  uint32_t remaining;
  uint32_t total;
  uint32_t nextStepUs;
  uint32_t c;             // delai du prochain pas, us
  uint32_t cmin;          // delai au palier = 1e6 / cadence
  uint32_t rest;          // reste reporte de la division
  uint32_t ramp;          // longueur de rampe, en pas
  uint32_t n;             // rang dans la rampe
};
// Un par axe : l'indice EST le numero d'axe, il n'y a plus de champ
// `axis` a tenir a jour.
static JogMove jog[3] = {{false, 0, 0, 0, 0, 0, 0, 0, 0},
                         {false, 0, 0, 0, 0, 0, 0, 0, 0},
                         {false, 0, 0, 0, 0, 0, 0, 0, 0}};

static bool anyJogActive() {
  return jog[0].active || jog[1].active || jog[2].active;
}

// ==================================================================
//  CRC-8, polynome 0x07, init 0x00 -- identique a protocol.crc8()
// ==================================================================
static uint8_t crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0x00;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
  }
  return crc;
}

// ==================================================================
//  Emission
// ==================================================================
static void sendFrame(uint8_t type, uint8_t seq,
                      const uint8_t *payload, uint8_t len) {
  uint8_t body[4 + MAX_PAYLOAD];
  body[0] = type;
  body[1] = seq;
  body[2] = len;
  for (uint8_t i = 0; i < len; i++) body[3 + i] = payload[i];

  Serial.write(0xA5);
  Serial.write(body, (size_t)(3 + len));
  Serial.write(crc8(body, (uint8_t)(3 + len)));
}

static void sendAck(uint8_t seq) {
  uint8_t p[3] = {seq, BUFFER_SLOTS, state};
  sendFrame(MSG_ACK, seq, p, 3);
}

static void sendNak(uint8_t seq, uint8_t code) {
  uint8_t p[2] = {seq, code};
  sendFrame(MSG_NAK, seq, p, 2);
}

static void sendInfo(uint8_t seq) {
  uint8_t p[5] = {PROTOCOL_VERSION, FW_MAJOR, FW_MINOR, N_AXES, BUFFER_SLOTS};
  sendFrame(MSG_INFO, seq, p, 5);
}

// Bit 0 du champ `drapeaux` de STATUS : un jog est en cours.
//
// Necessaire parce qu'un jog n'est PAS un etat de la machine d'etat --
// on reste en IDLE pendant le mouvement. Sans ce bit, le PC n'a aucun
// moyen de savoir que l'axe bouge encore, envoie le jog suivant trop
// tot, et recolte un BAD_STATE dont le message designe l'etat IDLE,
// qui lui allait tres bien. Doit rester aligne sur FLAG_JOG_ACTIVE
// dans delta/robot/protocol.py.
static const uint16_t FLAG_JOG_ACTIVE = 0x0001;

// STATUS : <BHiiiBH> = etat(1) drapeaux(2) position(12) libres(1) seg(2)
static void sendStatus(uint8_t seq) {
  uint8_t p[18];
  uint16_t flags = anyJogActive() ? FLAG_JOG_ACTIVE : 0;
  uint16_t seg = 0;
  p[0] = state;
  memcpy(p + 1, &flags, 2);
  memcpy(p + 3, &position[0], 4);
  memcpy(p + 7, &position[1], 4);
  memcpy(p + 11, &position[2], 4);
  p[15] = BUFFER_SLOTS;
  memcpy(p + 16, &seg, 2);
  sendFrame(MSG_STATUS, seq, p, 18);
}

// ==================================================================
//  Moteurs
// ==================================================================
static void setMotors(bool on) {
  motorsOn = on;
  digitalWrite(EN_PIN, on ? LOW : HIGH);   // EN actif bas
  if (on) {
    if (state == ST_BOOT) state = ST_IDLE;
  } else {
    // Moteurs relaches : le plateau tombe, la position n'a plus de
    // sens. Retour a la case depart, comme fake.py.
    for (uint8_t i = 0; i < 3; i++) jog[i].active = false;
    state = ST_BOOT;
  }
}

// Borne du chemin rapide de `nextDelay`. Avec c < 16384 ET den < 16384
// on a num = 2c + rest < 49152, donc aucun debordement d'uint16.
//
// Le 16 bits INCONDITIONNEL serait FAUX : c0 vaut
// 0,676 x 2e6 x sqrt(rampe) / cadence, soit 191 000 us pour 4 000 pas
// a 200 pas/s -- la cadence par defaut de la console. Verifie par
// tools/sim_jog_firmware.py, qui rejoue les deux versions cote a cote.
static const uint32_t SEUIL_16 = 16384UL;

// Cadence courante, rampe trapezoidale en fonction du nombre de pas
// deja faits et de ceux qui restent.
// Avance le delai du pas suivant. Trois regimes : montee, palier,
// descente. La descente rejoue la meme suite a l'envers, indexee par
// le nombre de pas restants -- c'est ce qui la rend exactement
// symetrique de la montee sans avoir a memoriser quoi que ce soit.
static void nextDelay(JogMove &m) {
  if (m.ramp == 0) return;                    // course trop courte

  uint32_t done = m.total - m.remaining;
  if (done <= m.ramp && m.c > m.cmin) {
    m.n++;
    uint32_t den = 4 * m.n + 1;
    if (m.c < SEUIL_16 && den < SEUIL_16) {
      // `2u * c16` se calcule en unsigned int (16 bits sur AVR) : le
      // `u` n'est pas decoratif, en signe on deborderait a 32 767.
      uint16_t c16 = (uint16_t)m.c;
      uint16_t num16 = (uint16_t)(2u * c16 + (uint16_t)m.rest);
      uint16_t den16 = (uint16_t)den;
      m.c -= num16 / den16;
      m.rest = num16 % den16;
    } else {
      uint32_t num = 2 * m.c + m.rest;
      m.c -= num / den;
      m.rest = num % den;
    }
    if (m.c < m.cmin) { m.c = m.cmin; m.rest = 0; }
  } else if (m.remaining <= m.ramp) {
    uint32_t den = 4 * m.remaining - 1;       // remaining >= 1 ici
    if (m.c < SEUIL_16 && den < SEUIL_16) {
      uint16_t c16 = (uint16_t)m.c;
      uint16_t num16 = (uint16_t)(2u * c16 + (uint16_t)m.rest);
      uint16_t den16 = (uint16_t)den;
      m.c += num16 / den16;
      m.rest = num16 % den16;
    } else {
      uint32_t num = 2 * m.c + m.rest;
      m.c += num / den;
      m.rest = num % den;
    }
  } else {
    m.c = m.cmin;
    m.rest = 0;
  }
}

// Les trois axes sont servis a chaque tour de loop(). Chacun a sa
// propre echeance, donc ses pas s'intercalent avec ceux des autres
// sans qu'aucun ordonnancement soit necessaire : c'est le temps qui
// les separe, pas un tour de role.
//
// Depuis la 0.6, en TROIS temps au lieu d'un seul. La 0.5 pulsait
// l'axe 0, calculait son delai, puis seulement s'occupait de l'axe 1 :
// l'axe servi en dernier arrivait ~28 us apres celui servi en premier,
// alors que leurs echeances etaient identiques. A 12 545 pas/s
// l'intervalle nominal ne fait que 80 us.
static void serviceJog() {
  uint32_t now = micros();

  // 1. QUI est du. On decide sans rien emettre : tous les axes dus
  //    sont ainsi juges sur le MEME `now`.
  uint8_t masque = 0;
  for (uint8_t i = 0; i < 3; i++) {
    JogMove &m = jog[i];
    if (!m.active) continue;
    if ((int32_t)(now - m.nextStepUs) < 0) continue;
    masque |= STEP_MASK[i];
  }
  if (masque == 0) return;

  // 2. UNE seule ecriture : les impulsions partent ensemble, et le
  //    cout ne depend plus du nombre d'axes. Lecture-modification-
  //    ecriture non atomique, mais seuls les bits 2-4 sont touches et
  //    aucune interruption n'ecrit PORTD (PD0/PD1 sont pilotes par
  //    l'UART, pas par le registre de port).
  PORTD |= masque;
  delayMicroseconds(2);            // A4988 : 1 us minimum
  PORTD &= ~masque;

  // 3. La comptabilite APRES coup. Elle coute toujours son temps, mais
  //    elle ne retarde plus aucune impulsion : elles sont deja parties.
  for (uint8_t i = 0; i < 3; i++) {
    if (!(masque & STEP_MASK[i])) continue;
    JogMove &m = jog[i];
    m.remaining--;
    if (m.remaining == 0) {
      m.active = false;
      continue;
    }
    nextDelay(m);
    m.nextStepUs += m.c;
  }
}

// ==================================================================
//  Traitement des commandes
// ==================================================================
static void handleJog(uint8_t seq, const uint8_t *p) {
  uint8_t  axis;
  int32_t  steps;
  uint16_t rate;
  memcpy(&axis, p, 1);
  memcpy(&steps, p + 1, 4);
  memcpy(&rate, p + 5, 2);

  if (axis >= N_AXES || rate == 0) { sendNak(seq, NAK_BAD_PARAM); return; }
  if (state != ST_IDLE || !motorsOn) { sendNak(seq, NAK_BAD_STATE); return; }
  // Un seul mouvement A LA FOIS PAR AXE. Empiler deux jogs sur le meme
  // axe a des cadences differentes n'a pas de sens ; sur des axes
  // DIFFERENTS, c'est au contraire ce qu'il faut pour qu'ils bougent
  // ensemble, et rien dans la doc 05 ne l'interdisait.
  if (jog[axis].active) { sendNak(seq, NAK_BAD_STATE); return; }

  if (steps != 0) {
    // Chaque axe a sa propre broche DIR : la poser ici ne derange
    // aucun mouvement deja en cours sur un autre axe.
    digitalWrite(DIR_PIN[axis], steps > 0 ? HIGH : LOW);
    delayMicroseconds(3);          // temps d'etablissement de DIR
    JogMove &m = jog[axis];
    m.total = (uint32_t)(steps > 0 ? steps : -steps);
    m.remaining = m.total;
    m.ramp = m.total / JOG_RAMP_DIV;
    // Arrondi au SUPERIEUR : c'est lui qui garantit qu'on ne depasse
    // jamais la cadence demandee.
    m.cmin = (1000000UL + rate - 1) / rate;
    m.n = 0;
    m.rest = 0;
    // Un seul sqrt par jog, a l'acceptation. Le flottant n'a pas sa
    // place dans la boucle de pas, il en a une ici.
    m.c = (m.ramp == 0) ? m.cmin
        : (uint32_t)(0.676 * 2000000.0 * sqrt((double)m.ramp) / rate);
    if (m.c < m.cmin) m.c = m.cmin;
    m.nextStepUs = micros();
    m.active = true;
  }
  position[axis] += steps;         // position engagee des l'acceptation
  sendAck(seq);
}

static void handleFrame(uint8_t type, uint8_t seq,
                        const uint8_t *payload, uint8_t len) {
  // Longueur attendue par type (doc 05). Un LEN faux est une erreur
  // de version, pas un parasite : le CRC est deja passe.
  int8_t expect = -1;
  switch (type) {
    case MSG_PING: case MSG_GET_INFO: case MSG_GET_STATUS:
    case MSG_START: case MSG_HOLD: case MSG_RESUME: case MSG_FLUSH:
      expect = 0; break;
    case MSG_ABORT: case MSG_HOME: case MSG_MOTORS: case MSG_GRIPPER:
      expect = 1; break;
    case MSG_JOG:     expect = 7; break;
    case MSG_SEGMENT: expect = 8; break;
    case MSG_SET_POS: expect = 12; break;
    default:
      sendNak(seq, NAK_UNKNOWN_TYPE);
      return;
  }
  if (len != (uint8_t)expect) { sendNak(seq, NAK_BAD_LENGTH); return; }

  switch (type) {
    case MSG_PING:
      sendAck(seq);
      break;

    case MSG_GET_INFO:
      sendInfo(seq);               // la reponse EST l'acquittement
      break;

    case MSG_GET_STATUS:
      sendStatus(seq);
      break;

    case MSG_MOTORS:
      if (state == ST_RUNNING) { sendNak(seq, NAK_BAD_STATE); break; }
      setMotors(payload[0] != 0);
      sendAck(seq);
      break;

    case MSG_SET_POS:
      // Le coeur de la mise en service sans fins de course : c'est
      // ici qu'on decrete « la position actuelle est le zero ».
      if (state == ST_RUNNING) { sendNak(seq, NAK_BAD_STATE); break; }
      memcpy(&position[0], payload, 4);
      memcpy(&position[1], payload + 4, 4);
      memcpy(&position[2], payload + 8, 4);
      sendAck(seq);
      break;

    case MSG_JOG:
      handleJog(seq, payload);
      break;

    default:
      // HOME, SEGMENT, START, ABORT, HOLD, RESUME, FLUSH, GRIPPER :
      // comprises par le protocole, absentes de ce build. Refus net.
      sendNak(seq, NAK_UNKNOWN_TYPE);
      break;
  }
}

// ==================================================================
//  Decodeur de trames
//
//  Resynchronisation conforme a la doc 05 : apres un CRC faux, on
//  repart a l'octet SUIVANT le 0xA5 fautif, jamais a la fin de la
//  trame supposee. Sinon une seule perturbation fait disparaitre les
//  trames d'apres (c'est ce que fige, cote PC, le test
//  test_une_trame_tronquee_ne_mange_pas_les_suivantes).
// ==================================================================
static uint8_t buf[4 + MAX_PAYLOAD + 1];
static uint8_t buflen = 0;

static void bufShift(uint8_t k) {
  if (k >= buflen) { buflen = 0; return; }
  memmove(buf, buf + k, (size_t)(buflen - k));
  buflen -= k;
}

static void tryParse() {
  while (buflen > 0) {
    if (buf[0] != 0xA5) { bufShift(1); continue; }
    if (buflen < 4) return;                       // en-tete incomplet
    uint8_t len = buf[3];
    if (len > MAX_PAYLOAD) { bufShift(1); continue; }
    if (buflen < (uint8_t)(4 + len + 1)) return;  // trame incomplete

    if (crc8(buf + 1, (uint8_t)(3 + len)) == buf[4 + len]) {
      handleFrame(buf[1], buf[2], buf + 4, len);
      bufShift((uint8_t)(4 + len + 1));
    } else {
      crcErrors++;
      bufShift(1);
    }
  }
}

static void pumpSerial() {
  while (Serial.available() > 0) {
    if (buflen >= sizeof(buf)) buflen = 0;   // garde-fou, ne doit pas arriver
    uint8_t b = (uint8_t)Serial.read();
    if (buflen == 0 && b != 0xA5) continue;  // en recherche de synchro
    buf[buflen++] = b;
    tryParse();
  }
}

// ==================================================================
void setup() {
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(STEP_PIN[i], LOW);
    digitalWrite(DIR_PIN[i], LOW);
  }
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);    // moteurs relaches au demarrage
  Serial.begin(250000);
  state = ST_BOOT;
}

void loop() {
  pumpSerial();
  serviceJog();
}
