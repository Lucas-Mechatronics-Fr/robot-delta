/*
 * segment_3axes -- firmware de TRAJECTOIRE, 3 axes. Phase 7.
 *
 * C'est le firmware que `delta run` attendait. Il implemente le
 * protocole de la doc 05 en entier, moins la prise d'origine :
 *
 *   PING, GET_INFO, GET_STATUS, MOTORS, JOG, SET_POS   (deja dans jog_3axes)
 *   SEGMENT, START, ABORT, HOLD, RESUME, FLUSH         (nouveau ici)
 *
 * HOME et GRIPPER restent refuses : le premier n'a pas de fins de
 * course en face (Q9 tranchee, capteurs pas encore montes), le second
 * pas d'electro-aimant cable.
 *
 * jog_3axes reste valable pour degrossir la mecanique. Celui-ci le
 * remplace des qu'on veut une trajectoire cartesienne maitrisee :
 * trois JOG menes de front suivent chacun leur rampe, donc la droite
 * articulaire n'est exacte qu'aux extremites ; un SEGMENT impose le
 * rapport entre les trois axes a CHAQUE pas.
 *
 * ------------------------------------------------------------------
 * L'ARCHITECTURE, EN UNE PHRASE
 *
 * Les pas sortent d'une INTERRUPTION DE TIMER, la liaison serie est
 * servie par loop(). C'est la seule repartition qui tienne : a 300
 * deg/s l'axe le plus rapide demande un pas toutes les 72 us, et
 * decoder une trame (13 octets, CRC compris) coute plus que ca. Un
 * ordonnancement en loop() -- ce que fait le jog -- ferait deriver la
 * cadence des qu'une trame arrive, c'est-a-dire 200 fois par seconde
 * pendant toute la trajectoire.
 *
 * Le jog, lui, garde son ordonnancement en loop() : il ne tourne
 * jamais en meme temps qu'une trajectoire (RUNNING refuse JOG), et sa
 * rampe demande du flottant que l'interruption ne doit pas voir.
 *
 * ------------------------------------------------------------------
 * TROIS DECISIONS PRISES ICI, ET POURQUOI
 *
 * 1. SET_POS FAIT PASSER EN READY (moteurs alimentes).
 *
 *    La doc 05 ne donnait qu'un chemin vers READY : HOMING. Or il n'y
 *    a pas de fins de course montees, donc pas de HOME -- et sans
 *    READY, START est refuse : aucune trajectoire n'est possible.
 *    SET_POS EST la prise d'origine de cette machine, c'est tout le
 *    sens de `delta setzero`. Il ouvre donc la meme porte, y compris
 *    depuis ALARM : ce que ALARM exige, c'est un re-referencement, et
 *    c'est exactement ce que SET_POS fait.
 *
 *    Ce que ca coute est assume : la repetabilite du zero devient
 *    celle de l'oeil et du repere physique. C'est deja le cas depuis
 *    que `setzero` existe ; ce firmware ne degrade rien, il cesse
 *    seulement de pretendre le contraire.
 *
 * 2. ON S'ARRETE A LA FIN DU SEGMENT COURANT, JAMAIS AU MILIEU.
 *
 *    HOLD et ABORT (mode 0) laissent finir le segment en cours puis
 *    coupent. Il n'y a PAS de rampe de deceleration : ce firmware ne
 *    sait pas en fabriquer une, et en simuler une fausse serait pire
 *    que de ne rien faire.
 *
 *    Consequence, et c'est la regle qui compte : si le segment coupe
 *    portait encore de la vitesse, l'arret est brutal, des pas sont
 *    perdus, la position n'est plus connue -> ALARM. S'il etait deja
 *    quasi a l'arret, l'arret est propre -> HOLD ou READY. Meme
 *    critere que l'assechement de buffer (STOP_RATE_STEPS_S), meme
 *    raisonnement que ABORT mode 1 dans la doc 05.
 *
 * 3. LA POSITION EST ENGAGEE PAS A PAS PENDANT UNE TRAJECTOIRE.
 *
 *    Contrairement au JOG, ou elle est engagee des l'acceptation.
 *    L'ecart est voulu : un jog dure quelques dizaines de ms et le PC
 *    attend sa fin, une trajectoire dure une seconde et le PC la
 *    surveille en marche. GET_STATUS doit donc dire ou on en est, pas
 *    ou on finira. C'est aussi ce que fait fake.py (`_apply`), qui
 *    reste la reference.
 *
 * ------------------------------------------------------------------
 * ATTENTION -- CE QUE CE CROQUIS NE PROTEGE TOUJOURS PAS
 *
 * Rien ne borne la course : pas de fins de course, et les butees
 * -20/+90 de la config ne sont verifiees que cote PC (par le
 * planificateur pour `run`, par la garde de `delta jog` pour le jog).
 * Un SEGMENT qui sort des butees sera execute sans broncher.
 *
 * Rien ne borne non plus la CADENCE demandee : un segment portant 70
 * pas en 1 000 us sera tente, le moteur decrochera. C'est au
 * planificateur de ne pas le produire, et `motion.validate()` le
 * verifie deja.
 *
 * Cible : Arduino Uno + CNC Shield V3 + A4988. 250 000 baud.
 * Format des trames et machine d'etat :
 * documentations/architecture/05-communication-robot.md
 */

// --- Brochage CNC Shield V3, mapping d'usine ---------------------
//
// Les six broches utiles tombent toutes sur PORTD, et ce n'est pas un
// hasard heureux qu'on peut ignorer : c'est ce qui permet d'emettre
// les trois impulsions d'un coup, en une ecriture de registre, au lieu
// de trois digitalWrite() a ~4 us piece. Dans une interruption qui
// tourne toutes les 72 us, l'ecart n'est pas cosmetique.
static const uint8_t STEP_PIN[3] = {2, 3, 4};   // X, Y, Z -> PORTD 2,3,4
static const uint8_t DIR_PIN[3]  = {5, 6, 7};   //         -> PORTD 5,6,7
static const uint8_t EN_PIN      = 8;           // actif a l'etat BAS

static const uint8_t STEP_BIT[3] = {1 << 2, 1 << 3, 1 << 4};
static const uint8_t DIR_BIT[3]  = {1 << 5, 1 << 6, 1 << 7};
static const uint8_t DIR_MASK    = (1 << 5) | (1 << 6) | (1 << 7);

// --- Identite annoncee dans INFO ---------------------------------
//
// La numerotation majeur.mineur est UNE SEULE LIGNE pour tous les
// croquis, pas une par croquis : c'est le seul numero que le PC voit,
// il doit pouvoir en deduire ce qui est supporte.
static const uint8_t PROTOCOL_VERSION = 1;
static const uint8_t FW_MAJOR = 0;
// 0.7 -- et pas 0.6 : la numerotation est UNE SEULE LIGNE pour tous les
// croquis (c'est le seul numero que le PC voit), et jog_3axes occupe
// deja la 0.6. 0.7 et au-dela = SEGMENT/START disponibles.
static const uint8_t FW_MINOR = 7;
static const uint8_t N_AXES = 3;

// Doit correspondre a `io.buffer_slots` de la config, sinon la
// poignee de main refuse la connexion (client.py, HandshakeError).
// Ici ce n'est plus le mensonge assume de jog_3axes : le buffer
// existe vraiment. Cout memoire : 32 x 8 = 256 octets sur les 2 048
// de l'Uno.
static const uint8_t BUFFER_SLOTS = 32;

static const uint8_t MAX_PAYLOAD = 64;

// Duree minimale d'un segment (doc 05). En dessous, NAK BAD_PARAM :
// c'est presque toujours le signe d'un residu d'echantillonnage que
// le PC aurait du fusionner, pas d'un mouvement reel.
static const uint16_t SEGMENT_DURATION_MIN_US = 1000;

// --- Seuil « fin propre ou assechement ? » ------------------------
//
// VALEUR MIROIR. Elle vaut 5 % de la vitesse articulaire max, et elle
// vit a trois endroits qui doivent rester d'accord (table de
// 09-tracabilite.md) : ici, dans `delta/robot/fake.py`
// (`stop_rate_steps_per_s`), et dans la doc 05.
//
//   300 deg/s x 0,9 (safety_factor) x 46,4646 pas/deg = 12 545 pas/s
//   5 % de 12 545                                     =    627 pas/s
//
// A quoi elle sert : la trame SEGMENT ne porte aucun drapeau de fin,
// donc un buffer vide en RUNNING est AMBIGU -- fin normale, ou PC qui
// n'a pas suivi ? On tranche par la cadence du dernier segment
// execute. Le planificateur termine toujours a l'arret ; un buffer
// qui se vide alors que ca tournait encore vite ne peut etre qu'un
// assechement.
//
// Ne pas la baisser vers 200 pas/s : un segment ne peut pas porter
// moins d'un pas, donc le dernier segment d'une trajectoire lit
// toujours au moins 1 pas / 5 ms = 200 pas/s. A ce seuil, TOUTE
// trajectoire complete finissait sur une fausse alerte (constate le
// 2026-08-09, doc 05).
static const uint16_t STOP_RATE_STEPS_S = 627;

// Chien de garde : en RUNNING seulement. A l'arret, un PC silencieux
// n'est pas un danger ; en mouvement, c'en est un.
static const uint32_t WATCHDOG_US = 250000UL;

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

enum : uint8_t {
  EV_ENDSTOP = 0x01, EV_SOFT_LIMIT = 0x02, EV_BUFFER_UNDERRUN = 0x03,
  EV_HOMED = 0x04, EV_CRC_ERROR = 0x05, EV_WATCHDOG = 0x06
};

// Bit 0 du champ `drapeaux` de STATUS. Aligne sur FLAG_JOG_ACTIVE
// dans delta/robot/protocol.py et sur la table de la doc 05.
static const uint16_t FLAG_JOG_ACTIVE = 0x0001;

// --- Etat ---------------------------------------------------------
//
// `state` et `position` sont ecrits par l'INTERRUPTION autant que par
// loop() : d'ou `volatile`. `state` tient sur un octet, sa lecture est
// atomique sur AVR ; `position` ne l'est pas, il se lit sous cli().
static volatile uint8_t state = ST_BOOT;
static bool     motorsOn = false;
static volatile int32_t position[3] = {0, 0, 0};   // pas, depuis l'origine
static uint16_t crcErrors = 0;
static uint32_t lastRxUs = 0;

// Evenement a emettre. L'interruption ne peut pas appeler Serial :
// elle pose le code ici, loop() l'expedie au tour suivant.
static volatile uint8_t pendingEvent = 0;
static volatile uint8_t pendingEventData = 0;

// ==================================================================
//  Le buffer de segments
//
//  File circulaire a un producteur (loop, sur reception d'un SEGMENT)
//  et un consommateur (l'interruption, en fin de segment). C'est le
//  seul schema qui evite un verrou : chacun ne touche qu'un indice, et
//  seul `ringCount` est partage -- modifie sous cli() cote producteur,
//  sous interruption deja masquee cote consommateur.
// ==================================================================
struct Seg {
  int16_t  d[3];
  uint16_t dur;      // us
};

static Seg ring[BUFFER_SLOTS];
static volatile uint8_t ringHead = 0;    // ou l'on ecrit
static volatile uint8_t ringTail = 0;    // ou l'on lit
static volatile uint8_t ringCount = 0;

// --- Segment en cours d'execution (propriete de l'interruption) ---
static volatile uint16_t curLeft = 0;    // pas restants a emettre
static uint16_t curN = 0;                // pas de l'axe dominant
static uint16_t curAbs[3] = {0, 0, 0};   // |d_i|
static uint16_t curErr[3] = {0, 0, 0};   // accumulateurs de Bresenham
static int8_t   curDir[3] = {1, 1, 1};
static uint16_t curBase = 0, curRem = 0, curTErr = 0;   // Bresenham du TEMPS
static bool     curIdleWait = false;     // segment sans pas : on attend
static bool     lastFast = false;        // le segment charge portait-il
                                         // encore de la vitesse ?
static volatile uint16_t segIndex = 0;   // compteur modulo 65 536

// Reste d'attente quand l'intervalle depasse ce qu'OCR1A sait tenir.
static volatile uint32_t pendingUs = 0;

// Ordre d'arret depose par loop(), lu par l'interruption a la fin du
// segment courant. On ne coupe jamais au milieu d'un segment : ce
// serait perdre des pas a un endroit dont personne ne saurait rien.
enum : uint8_t { STOP_NONE = 0, STOP_HOLD = 1, STOP_ABORT = 2 };
static volatile uint8_t stopRequest = STOP_NONE;

// --- Rampe du jog (identique a jog_3axes 0.5) ---------------------
// Rampe trapezoidale a acceleration constante, methode d'Austin :
//
//   c0 = 0,676 . F . sqrt(2/a)          (delai du premier pas)
//   c_n = c_{n-1} - (2.c_{n-1} + reste) / (4n + 1)
//
// Les trois details sans lesquels ca ne marche pas -- report du reste,
// facteur 0,676 sur c0, cmin arrondi au SUPERIEUR -- sont expliques au
// long dans jog_3axes.ino et ne sont pas reproduits ici : le code est
// le meme, mot pour mot, et deux explications divergeraient.
static const uint8_t JOG_RAMP_DIV = 5;        // rampe = course / 5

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

static uint8_t freeSlots() {
  return (uint8_t)(BUFFER_SLOTS - ringCount);
}

static void sendAck(uint8_t seq) {
  uint8_t p[3] = {seq, freeSlots(), state};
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

static void sendEvent(uint8_t code, uint8_t data) {
  uint8_t p[2] = {code, data};
  sendFrame(MSG_EVENT, 0, p, 2);
}

// STATUS : <BHiiiBH> = etat(1) drapeaux(2) position(12) libres(1) seg(2)
//
// La position est copiee sous cli() : l'interruption peut la modifier
// entre deux octets, et un int32 lu a cheval sur une incrementation
// donne un nombre qui n'a jamais existe. Trois pas de retard valent
// mieux qu'une valeur inventee.
static void sendStatus(uint8_t seq) {
  int32_t pos[3];
  uint16_t seg;
  uint8_t sr = SREG;
  cli();
  pos[0] = position[0];
  pos[1] = position[1];
  pos[2] = position[2];
  seg = segIndex;
  SREG = sr;

  uint8_t p[18];
  uint16_t flags = anyJogActive() ? FLAG_JOG_ACTIVE : 0;
  p[0] = state;
  memcpy(p + 1, &flags, 2);
  memcpy(p + 3, &pos[0], 4);
  memcpy(p + 7, &pos[1], 4);
  memcpy(p + 11, &pos[2], 4);
  p[15] = freeSlots();
  memcpy(p + 16, &seg, 2);
  sendFrame(MSG_STATUS, seq, p, 18);
}

// ==================================================================
//  Moteurs
// ==================================================================
// Coupe le generateur de pas. Sous cli() : appelee depuis loop() (un
// ABORT immediat, le chien de garde), elle peut tomber pendant que
// l'interruption emet un pas -- et laisser curLeft dans un etat que
// personne n'a voulu.
static void stopTimer() {
  uint8_t sr = SREG;
  cli();
  TIMSK1 &= ~(1 << OCIE1A);
  curLeft = 0;
  curIdleWait = false;
  pendingUs = 0;
  SREG = sr;
}

static void clearBuffer() {
  uint8_t sr = SREG;
  cli();
  ringHead = 0;
  ringTail = 0;
  ringCount = 0;
  SREG = sr;
}

static void setMotors(bool on) {
  motorsOn = on;
  digitalWrite(EN_PIN, on ? LOW : HIGH);   // EN actif bas
  if (on) {
    if (state == ST_BOOT) state = ST_IDLE;
  } else {
    // Moteurs relaches : le plateau tombe, la position n'a plus de
    // sens. Retour a la case depart, comme fake.py.
    stopTimer();
    clearBuffer();
    for (uint8_t i = 0; i < 3; i++) jog[i].active = false;
    state = ST_BOOT;
  }
}

// ==================================================================
//  Le generateur de pas
//
//  Timer1 en CTC, prescaler 8 : un pas de compteur vaut 0,5 us, et
//  OCR1A sur 16 bits porte donc jusqu'a 32,7 ms. C'est le meilleur
//  compromis disponible sur un Uno : a 72 us d'intervalle, une
//  resolution de 0,5 us est du bruit (0,7 %), alors qu'un prescaler
//  de 64 en mettrait 5,5 %.
//
//  32,7 ms ne suffit pas pour un segment d'attente, qui peut durer
//  65 ms : d'ou `pendingUs`, qui decoupe une longue attente en
//  plusieurs echeances sans que le reste du code ait a le savoir.
// ==================================================================
static const uint32_t TIMER_MAX_US = 30000UL;

static void armTimer(uint32_t us) {
  if (us > TIMER_MAX_US) {
    pendingUs = us - TIMER_MAX_US;
    us = TIMER_MAX_US;
  } else {
    pendingUs = 0;
  }
  // ON NE REMET PAS TCNT1 A ZERO -- et c'est le point important.
  //
  // En CTC, le compteur est remis a zero par le MATERIEL au moment du
  // depassement. Quand l'ISR commence a s'executer, TCNT1 compte donc
  // deja la latence d'entree (fin de l'instruction en cours, autre
  // interruption en vol, prologue de l'ISR). L'ecraser reviendrait a
  // JETER ce temps : chaque pas partirait avec ce retard, et le retard
  // s'accumulerait a chaque pas. A 7 000 pas/s pour 5 us de latence,
  // c'est 3,5 % de derive -- 36 ms sur une trajectoire d'une seconde,
  // et un decalage qui grandit entre l'horaire du robot et celui que le
  // planificateur a calcule.
  //
  // En la laissant courir, l'echeance devient ABSOLUE : un passage
  // servi en retard est suivi d'un intervalle raccourci d'autant. C'est
  // le meme principe que `m.nextStepUs += m.c` cote jog.
  //
  // Ce que ca NE corrige pas, et qu'il faut savoir : la regularite. Une
  // echeance absolue rend la duree totale exacte MEME quand les
  // intervalles sont irreguliers -- c'est precisement ce qui a rendu la
  // panne de la 0.5 invisible pendant une seance entiere (voir l'en-tete
  // de jog_3axes 0.6). Ici la gigue est structurellement faible parce
  // que l'ISR ne fait qu'UNE ecriture de PORTD quel que soit le nombre
  // d'axes dus ; ce n'est pas une mesure, c'est un argument de
  // conception, et seul le materiel tranchera.
  uint16_t ticks = (uint16_t)(us * 2UL);   // 0,5 us par pas de compteur
  uint16_t now = TCNT1;

  // Marge de securite : programmer OCR1A dans le passe ne declenche
  // RIEN en CTC -- le compteur doit alors monter jusqu'a 0xFFFF et
  // reboucler, soit 32 ms de trou au milieu d'un mouvement. On
  // declenche au plus tot a la place.
  if (ticks > (uint16_t)(now + 8)) {
    OCR1A = (uint16_t)(ticks - 1);
  } else {
    OCR1A = (uint16_t)(now + 8);
  }
}

// Intervalle jusqu'au pas suivant, en us.
//
// Bresenham sur le TEMPS, exactement comme sur les axes : la duree du
// segment est repartie en `curN` intervalles de `dur/curN` us, et le
// reste de la division est distribue un microseconde a la fois. La
// somme des intervalles vaut donc `dur` EXACTEMENT, quel que soit le
// nombre de pas. Sans ca, chaque segment perdrait jusqu'a curN
// microsecondes, et une trajectoire de 200 segments deriverait
// visiblement de son horaire.
static uint16_t nextInterval() {
  uint16_t iv = curBase;
  curTErr += curRem;
  if (curTErr >= curN) {
    curTErr -= curN;
    iv++;
  }
  return iv;
}

// Fin de mouvement : buffer vide, ou arret demande. C'est ici que se
// decide l'etat d'arrivee, et le critere est toujours le meme --
// est-ce que ca tournait encore vite ?
//
// ------------------------------------------------------------------
// ECART ASSUME AVEC LA DOC 05 ET AVEC fake.py -- A TRANCHER
//
// Sur un ASSECHEMENT a vitesse non nulle, la doc 05 et `fake.py`
// prescrivent HOLD. Leur raisonnement : « decelerer ne fait pas
// quitter le chemin, aucun pas n'est perdu ». Il suppose une rampe de
// deceleration -- que ce firmware n'a pas. Ici on s'arrete NET, donc
// l'inertie du rotor peut depasser le couple de maintien, donc des pas
// peuvent manquer : c'est mot pour mot ce qui vaut a ABORT mode 1 de
// mener en ALARM dans cette meme doc.
//
// Retenu ici : ALARM. Un HOLD annoncerait un etat reprenable apres un
// arret qui ne l'est peut-etre pas -- le mode de defaillance le plus
// couteux qui soit en boucle ouverte.
//
// En pratique la difference ne se voit pas : le PC range
// BUFFER_UNDERRUN dans STREAM_FATAL_EVENTS et abandonne dans les deux
// cas (decision du 2026-08-09, doc 05). `fake.py` et la doc n'ont donc
// PAS ete alignes -- c'est une decision a prendre, pas un oubli.
// ------------------------------------------------------------------
static void finishRun(bool requested, bool holdRequested) {
  stopTimer();
  if (lastFast) {
    // Coupure nette a vitesse non nulle : l'inertie du rotor depasse
    // le couple de maintien, des pas sont perdus sans qu'on sache
    // combien. La position devient inconnue -> ALARM.
    clearBuffer();
    state = ST_ALARM;
    // Un evenement SEULEMENT si personne ne l'avait demande. Un arret
    // demande a ete acquitte, le PC sait deja ; inventer un code pour
    // le lui redire obligerait a en detourner un (SOFT_LIMIT, par
    // exemple) pour dire autre chose que ce qu'il signifie. Le
    // passage en ALARM se lit dans le prochain ACK ou STATUS.
    if (!requested) {
      pendingEvent = EV_BUFFER_UNDERRUN;
      pendingEventData = 0;
    }
    return;
  }
  if (requested) {
    if (holdRequested) {
      state = ST_HOLD;          // le buffer est conserve : RESUME reprendra
    } else {
      clearBuffer();
      state = ST_READY;
    }
    return;
  }
  // Buffer vide sans qu'on l'ait demande, a l'arret : c'est la fin
  // normale d'une trajectoire.
  state = ST_READY;
}

// Charge le segment suivant. Appelee UNIQUEMENT depuis l'interruption.
static void loadNext() {
  uint8_t stop = stopRequest;
  if (stop != STOP_NONE) {
    stopRequest = STOP_NONE;
    finishRun(true, stop == STOP_HOLD);
    return;
  }
  if (ringCount == 0) {
    finishRun(false, false);
    return;
  }

  Seg s = ring[ringTail];
  ringTail = (uint8_t)((ringTail + 1) % BUFFER_SLOTS);
  ringCount--;
  segIndex++;

  uint8_t dirBits = 0;
  curN = 0;
  for (uint8_t i = 0; i < 3; i++) {
    int16_t d = s.d[i];
    curDir[i] = (d >= 0) ? 1 : -1;
    if (d > 0) dirBits |= DIR_BIT[i];
    curAbs[i] = (uint16_t)(d >= 0 ? d : -d);
    curErr[i] = 0;
    if (curAbs[i] > curN) curN = curAbs[i];
  }
  // Une seule ecriture pour les trois broches DIR. Le premier pas
  // n'arrivera qu'au bout de `dur/curN` us -- au moins 14 us pour un
  // segment plein --, tres au-dela des 200 ns d'etablissement que
  // demande l'A4988.
  PORTD = (uint8_t)((PORTD & ~DIR_MASK) | dirBits);

  // Ce segment portait-il encore de la vitesse ?
  //   curN / (dur/1e6) > STOP_RATE   <=>   curN * 1e6 > STOP_RATE * dur
  // La forme multipliee evite une division dans l'interruption. Le
  // garde-fou sur 4 294 est la borne au-dela de laquelle curN * 1e6
  // deborderait un uint32 -- un tel segment est de toute facon
  // largement au-dessus du seuil.
  lastFast = (curN > 4294) ||
             ((uint32_t)curN * 1000000UL >
              (uint32_t)STOP_RATE_STEPS_S * (uint32_t)s.dur);

  if (curN == 0) {
    // Segment d'attente : aucun pas, mais sa duree compte. Le
    // planificateur en produit un par temps d'arret (stepgen `_pack`),
    // et l'ignorer avancerait tout l'horaire de la suite.
    curLeft = 0;
    curIdleWait = true;
    armTimer(s.dur);
    return;
  }

  curBase = (uint16_t)(s.dur / curN);
  curRem  = (uint16_t)(s.dur % curN);
  curTErr = 0;
  curLeft = curN;
  armTimer(nextInterval());
}

// Amorce le generateur sur le premier segment du buffer.
//
// L'ORDRE DES QUATRE LIGNES EST LE POINT DELICAT, et il n'est pas
// intuitif. Timer1 tourne en continu depuis setup() : au moment ou
// l'on arrive ici, TCNT1 a deja croise OCR1A un grand nombre de fois,
// donc le drapeau OCF1A est leve. Demasquer OCIE1A en premier
// declencherait l'interruption IMMEDIATEMENT, sur un etat vide -- elle
// chargerait le premier segment, puis le loadNext() d'ici chargerait
// le deuxieme par-dessus. Le premier segment serait execute avec
// l'horaire du second, une fois par trajectoire, sans rien signaler.
static void armFirstSegment() {
  uint8_t sr = SREG;
  cli();
  curLeft = 0;
  curIdleWait = false;
  pendingUs = 0;
  // Depart de phase. C'est le SEUL endroit qui a le droit d'ecrire
  // TCNT1 : ailleurs, l'ecraser jetterait la latence d'entree dans
  // l'ISR au lieu de la rattraper (voir armTimer). Ici il n'y a rien a
  // rattraper -- le compteur tourne librement depuis setup(), sa valeur
  // ne veut rien dire, et le premier intervalle doit partir de zero.
  TCNT1 = 0;                   // 1. origine du temps de la trajectoire
  TIFR1 = (1 << OCF1A);        // 2. on jette l'echeance en attente
  loadNext();                  // 3. qui arme OCR1A sur le vrai segment
  TIMSK1 |= (1 << OCIE1A);     // 4. et seulement la, on ouvre
  SREG = sr;
}


ISR(TIMER1_COMPA_vect) {
  // 1. Suite d'une attente trop longue pour un seul OCR1A.
  if (pendingUs) {
    armTimer(pendingUs);
    return;
  }

  // 2. Fin d'un segment d'attente.
  if (curIdleWait) {
    curIdleWait = false;
    loadNext();
    return;
  }

  // 3. Un pas. Bresenham : chaque axe accumule |d_i| et franchit
  //    curN autant de fois qu'il a de pas a faire. L'axe dominant
  //    (|d_i| == curN) franchit a tous les coups ; les autres
  //    s'intercalent regulierement. Le RAPPORT entre les axes est
  //    donc tenu a chaque pas -- c'est ce qui fait qu'un ralenti ne
  //    fait pas quitter le chemin geometrique.
  if (curLeft > 0) {
    uint8_t mask = 0;
    for (uint8_t i = 0; i < 3; i++) {
      curErr[i] += curAbs[i];
      if (curErr[i] >= curN) {
        curErr[i] -= curN;
        mask |= STEP_BIT[i];
        position[i] += curDir[i];
      }
    }
    if (mask) {
      PORTD |= mask;
      delayMicroseconds(3);          // A4988 : 1 us minimum
      PORTD = (uint8_t)(PORTD & ~mask);
    }
    curLeft--;
    if (curLeft > 0) {
      armTimer(nextInterval());
      return;
    }
  }

  // 4. Segment termine : on enchaine sans laisser de trou.
  loadNext();
}

// ==================================================================
//  Le jog -- porte de jog_3axes 0.6, ordonnance par loop()
//
//  ATTENTION : ce bloc est un PORTAGE, pas une reecriture. Il doit
//  rester identique a `jog_3axes.ino` de meme version. Les segments et
//  le jog ne tournent jamais ensemble (RUNNING refuse JOG), donc les
//  deux generateurs de pas coexistent sans se gener -- mais ils se
//  perimeraient l'un l'autre en silence si l'un des deux evoluait seul.
//
//  Ce que la 0.6 corrige, et pourquoi c'est le coeur du sujet : la 0.5
//  servait les trois axes l'un APRES l'autre, chacun payant son
//  impulsion et son calcul de delai avant que le suivant soit servi.
//  L'axe servi en dernier arrivait ~28 us apres le premier pour une
//  echeance IDENTIQUE, alors qu'a 12 545 pas/s l'intervalle nominal ne
//  fait que 80 us. Mesure sur le delta assemble le 2026-09-03 : un axe
//  seul a 12 545 est parfait, trois axes a la MEME cadence sautent.
//  Seul le total d'impulsions change.
// ==================================================================

// Borne du chemin rapide de `nextDelay`. Avec c < 16384 ET den < 16384
// on a num = 2c + rest < 49152, donc aucun debordement d'uint16.
//
// Le 16 bits INCONDITIONNEL serait FAUX : c0 vaut
// 0,676 x 2e6 x sqrt(rampe) / cadence, soit 191 000 us pour 4 000 pas
// a 200 pas/s -- la cadence par defaut de la console.
static const uint32_t SEUIL_16 = 16384UL;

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

// En TROIS temps : qui est du, une seule impulsion groupee, puis la
// comptabilite. C'est l'ordre qui compte, pas le contenu.
static void serviceJog() {
  uint32_t now = micros();

  // 1. QUI est du. On decide sans rien emettre : tous les axes dus
  //    sont ainsi juges sur le MEME `now`.
  uint8_t masque = 0;
  for (uint8_t i = 0; i < 3; i++) {
    JogMove &m = jog[i];
    if (!m.active) continue;
    if ((int32_t)(now - m.nextStepUs) < 0) continue;
    masque |= STEP_BIT[i];
  }
  if (masque == 0) return;

  // 2. UNE seule ecriture : les impulsions partent ensemble, et le
  //    cout ne depend plus du nombre d'axes.
  //
  //    Lecture-modification-ecriture non atomique. Dans jog_3axes rien
  //    d'autre n'ecrit PORTD ; ICI l'interruption de Timer1 le fait.
  //    C'est sans danger parce que les deux ne tournent jamais
  //    ensemble -- le jog n'est accepte qu'en IDLE ou READY, l'ISR
  //    n'emet qu'en RUNNING -- mais c'est une garantie d'ETAT, pas de
  //    code. Autoriser un jour un jog pendant une trajectoire
  //    demanderait de passer ces trois lignes sous cli().
  PORTD |= masque;
  delayMicroseconds(2);            // A4988 : 1 us minimum
  PORTD = (uint8_t)(PORTD & ~masque);

  // 3. La comptabilite APRES coup. Elle coute toujours son temps, mais
  //    elle ne retarde plus aucune impulsion : elles sont deja parties.
  for (uint8_t i = 0; i < 3; i++) {
    if (!(masque & STEP_BIT[i])) continue;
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

static void handleJog(uint8_t seq, const uint8_t *p) {
  uint8_t  axis;
  int32_t  steps;
  uint16_t rate;
  memcpy(&axis, p, 1);
  memcpy(&steps, p + 1, 4);
  memcpy(&rate, p + 5, 2);

  if (axis >= N_AXES || rate == 0) { sendNak(seq, NAK_BAD_PARAM); return; }
  if ((state != ST_IDLE && state != ST_READY) || !motorsOn) {
    sendNak(seq, NAK_BAD_STATE);
    return;
  }
  if (jog[axis].active) { sendNak(seq, NAK_BAD_STATE); return; }

  if (steps != 0) {
    digitalWrite(DIR_PIN[axis], steps > 0 ? HIGH : LOW);
    delayMicroseconds(3);          // temps d'etablissement de DIR
    JogMove &m = jog[axis];
    m.total = (uint32_t)(steps > 0 ? steps : -steps);
    m.remaining = m.total;
    m.ramp = m.total / JOG_RAMP_DIV;
    m.cmin = (1000000UL + rate - 1) / rate;   // arrondi au SUPERIEUR
    m.n = 0;
    m.rest = 0;
    m.c = (m.ramp == 0) ? m.cmin
        : (uint32_t)(0.676 * 2000000.0 * sqrt((double)m.ramp) / rate);
    if (m.c < m.cmin) m.c = m.cmin;
    m.nextStepUs = micros();
    m.active = true;
  }
  // Position engagee des l'acceptation -- contrairement aux segments.
  // Voir la note 3 de l'en-tete.
  uint8_t sr = SREG;
  cli();
  position[axis] += steps;
  SREG = sr;
  sendAck(seq);
}

// ==================================================================
//  Le streaming
// ==================================================================
static void handleSegment(uint8_t seq, const uint8_t *p) {
  // READY (on remplit avant de demarrer), RUNNING (regime etabli) et
  // HOLD (on recharge avant de reprendre) : ce sont les trois etats ou
  // un segment a un sens. Meme liste que fake.py.
  if (state != ST_READY && state != ST_RUNNING && state != ST_HOLD) {
    sendNak(seq, NAK_BAD_STATE);
    return;
  }

  Seg s;
  memcpy(&s.d[0], p, 2);
  memcpy(&s.d[1], p + 2, 2);
  memcpy(&s.d[2], p + 4, 2);
  memcpy(&s.dur, p + 6, 2);

  if (s.dur < SEGMENT_DURATION_MIN_US) { sendNak(seq, NAK_BAD_PARAM); return; }

  if (ringCount >= BUFFER_SLOTS) {
    // Refus explicite. Un debordement silencieux perdrait des
    // segments, donc deformerait la trajectoire, sans que personne ne
    // le sache -- et un segment perdu n'est jamais rattrapable (doc
    // 05), la file etant deja avancee.
    sendNak(seq, NAK_BUFFER_FULL);
    return;
  }

  ring[ringHead] = s;
  uint8_t sr = SREG;
  cli();
  ringHead = (uint8_t)((ringHead + 1) % BUFFER_SLOTS);
  ringCount++;
  SREG = sr;
  sendAck(seq);
}

static void handleStart(uint8_t seq) {
  if (state != ST_READY || ringCount == 0 || !motorsOn) {
    sendNak(seq, NAK_BAD_STATE);
    return;
  }
  // L'ACK part AVANT que le mouvement commence : le PC compte dessus
  // pour savoir qu'il peut continuer a remplir, et l'interruption va
  // monopoliser le processeur des la ligne suivante.
  state = ST_RUNNING;
  stopRequest = STOP_NONE;
  lastFast = false;
  sendAck(seq);

  armFirstSegment();
}

static void handleAbort(uint8_t seq, uint8_t mode) {
  if (state != ST_RUNNING && state != ST_HOLD) {
    sendNak(seq, NAK_BAD_STATE);
    return;
  }
  if (mode != 0) {
    // Arret immediat : on coupe au milieu du segment. Des pas sont
    // perdus par definition -> ALARM, sans condition.
    stopTimer();
    clearBuffer();
    state = ST_ALARM;
    sendAck(seq);
    return;
  }
  if (state == ST_HOLD) {
    // Deja a l'arret : il n'y a rien a decelerer.
    clearBuffer();
    state = ST_READY;
    sendAck(seq);
    return;
  }
  // En marche : l'interruption s'arretera a la fin du segment courant
  // et choisira READY ou ALARM selon la vitesse qu'il portait.
  stopRequest = STOP_ABORT;
  sendAck(seq);
}

static void handleHold(uint8_t seq) {
  if (state != ST_RUNNING) { sendNak(seq, NAK_BAD_STATE); return; }
  stopRequest = STOP_HOLD;
  sendAck(seq);
}

static void handleResume(uint8_t seq) {
  if (state != ST_HOLD || !motorsOn) { sendNak(seq, NAK_BAD_STATE); return; }
  if (ringCount == 0) { sendNak(seq, NAK_BAD_STATE); return; }
  state = ST_RUNNING;
  stopRequest = STOP_NONE;
  sendAck(seq);

  armFirstSegment();
}

static void handleFlush(uint8_t seq) {
  if (state == ST_RUNNING) { sendNak(seq, NAK_BAD_STATE); return; }
  clearBuffer();
  sendAck(seq);
}

// ==================================================================
//  Traitement des commandes
// ==================================================================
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
      // Sert aussi de SONDE pendant le streaming : c'est par l'ACK
      // d'un PING que le PC apprend qu'une place s'est liberee quand
      // plus rien n'est en vol (doc 05, controle de flux).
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
      // La prise d'origine de cette machine, a defaut de fins de
      // course. Voir la decision 1 de l'en-tete : c'est aussi le seul
      // chemin vers READY, et la seule sortie d'ALARM.
      if (state == ST_RUNNING) { sendNak(seq, NAK_BAD_STATE); break; }
      {
        int32_t p0, p1, p2;
        memcpy(&p0, payload, 4);
        memcpy(&p1, payload + 4, 4);
        memcpy(&p2, payload + 8, 4);
        uint8_t sr = SREG;
        cli();
        position[0] = p0;
        position[1] = p1;
        position[2] = p2;
        SREG = sr;
      }
      clearBuffer();
      if (motorsOn) state = ST_READY;
      sendAck(seq);
      break;

    case MSG_JOG:
      handleJog(seq, payload);
      break;

    case MSG_SEGMENT:
      handleSegment(seq, payload);
      break;

    case MSG_START:
      handleStart(seq);
      break;

    case MSG_ABORT:
      handleAbort(seq, payload[0]);
      break;

    case MSG_HOLD:
      handleHold(seq);
      break;

    case MSG_RESUME:
      handleResume(seq);
      break;

    case MSG_FLUSH:
      handleFlush(seq);
      break;

    default:
      // HOME et GRIPPER : comprises par le protocole, absentes de ce
      // build (pas de fins de course montees, pas d'electro-aimant
      // cable). Refus net plutot qu'un ACK qui ne ferait rien.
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
      lastRxUs = micros();
      handleFrame(buf[1], buf[2], buf + 4, len);
      bufShift((uint8_t)(4 + len + 1));
    } else {
      crcErrors++;
      // Une trame abimee n'a pas de SEQ fiable : pas de NAK, mais un
      // EVENT (doc 05). En RUNNING, le PC le traite comme fatal --
      // des pas manquent peut-etre, et personne ne mesure la position.
      sendEvent(EV_CRC_ERROR, (uint8_t)(crcErrors & 0xFF));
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

  // Timer1 : CTC (WGM12), prescaler 8 -> 0,5 us par pas de compteur.
  // L'interruption de comparaison reste MASQUEE tant qu'aucune
  // trajectoire ne tourne ; c'est START qui l'arme.
  cli();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);
  TCNT1  = 0;
  OCR1A  = 0xFFFF;
  TIMSK1 = 0;
  sei();

  Serial.begin(250000);
  state = ST_BOOT;
  lastRxUs = micros();
}

void loop() {
  pumpSerial();
  serviceJog();

  // Evenement depose par l'interruption. Il part d'ici : Serial n'a
  // rien a faire dans une routine d'interruption qui tourne toutes
  // les 72 us.
  if (pendingEvent) {
    uint8_t code = pendingEvent;
    uint8_t data = pendingEventData;
    pendingEvent = 0;
    sendEvent(code, data);
  }

  // Chien de garde. En RUNNING uniquement : si le PC se tait plus de
  // 250 ms alors que la machine bouge, c'est qu'il a lache -- il ne
  // pourra plus ni corriger ni arreter. Mieux vaut couper nous-memes.
  if (state == ST_RUNNING && (uint32_t)(micros() - lastRxUs) > WATCHDOG_US) {
    stopTimer();
    clearBuffer();
    state = ST_ALARM;
    sendEvent(EV_WATCHDOG, 0);
  }
}
