#include <mcp_can.h>
#include <SPI.h>
#include <SoftwareSerial.h>

//XXXXXX
// v51 : module Bluetooth HM-10 : D8 -> RXD du HM-10 (pont 1k/2k, 3,3 V) | TXD du HM-10 -> A3 (reception)
SoftwareSerial bt(A3, 8);
char btBuf[96];
uint8_t btLen = 0, btPos = 0;
// v53 : bouton STOP du tableau de bord. Commandes "#STOP" et "#GO" (USB ou Bluetooth : TXD du HM-10 -> A3)
bool stopLogiciel = false;
// v54 : le STOP du tableau de bord doit etre repete. Sans nouvelle commande, il est relache (liaison perdue)
unsigned long dernierStop = 0;
const unsigned long DELAI_LIAISON_STOP = 2500;
char cmdUsb[8], cmdBt[8];
// v55 : tableaux de bord connectes. Chacun envoie "#HI", "#STOP" ou "#GO" environ 2 fois par seconde
unsigned long vuUsb = 0, vuBt = 0;
const unsigned long DELAI_PRESENCE = 3000;
bool present(unsigned long vu) { return vu != 0 && millis() - vu < DELAI_PRESENCE; }
uint8_t nUsb = 0, nBt = 0;

MCP_CAN CAN(9);

// Broches Seeeduino V4.2 (selecteur sur 5V)
const uint8_t PIN_POT_RPM     = A0; // Consigne regime (850 a 4000 tr/min)
const uint8_t PIN_POT_TIMING  = A1; // Pot 2 symetrique : gauche (+10 deg avance) | milieu (0 deg) | droite (-10 deg)
const uint8_t PIN_CMD_MARCHE  = A2; // SECURITE POSITIVE : +12V..14.8V via pont 100k/47k = MARCHE | Ouvert/0V = STOP
// [POT3_PHASE] const uint8_t PIN_POT_PHASE   = A3; // Potentiometre 10k : Reglage dephasage sortie D3 (0 a 45 deg vilo, 20 deg au milieu)
// [POT3_PHASE] const uint8_t PIN_SIM_PMH     = 3;  // Sortie 5V carre (4 tops/tour moteur) -> vers interface 12V -> VP44 broche 8
const uint8_t PIN_LED_DEF     = 4;  // LED Rouge D4 : Arret actif, sur-regime ou defaut CAN
const uint8_t PIN_LED_INJ     = 5;  // LED Verte D5 : Injection OK
const uint8_t PIN_JMP_FORMAT  = 6;  // Cavalier Format : Ouvert = BOITE MANUELLE (Format A) | GND = BOITE AUTO (Format B)
const uint8_t PIN_JMP_ALLOW_Q = 7;  // Cavalier Securite Debit (desactive pour le moment, voir lireEntrees())

const uint16_t SEUIL_MARCHE_MIN = 350;

// Plages de regime moteur (tr/min vilebrequin)
const uint16_t RPM_RALENTI            = 850;
const uint16_t RPM_MAX_CONSIGNE       = 5000; // v52
const uint16_t RPM_SEUIL_LANCEMENT    = 700;
const uint8_t  NB_TRAMES_CONFIRM_DEM  = XXXXXX;
const uint16_t RPM_LIMITE_ABSOLUE     = XXXXXX; // v52 : au-dessus de la consigne max
const uint16_t DASHPOT_DESCENTE_HAUT  = XXXXXX;   // Descente rapide au-dessus de 1200 tr/min (-4500 tr/min/s)
const uint16_t DASHPOT_DESCENTE_BAS   = XXXXXX;   // Atterrissage doux sous 1200 tr/min (-1000 tr/min/s) : evite la plongee au ralenti

// Plages de quantite brute (unites trame 0x100) et demarrage adaptatif selon temperature carburant
const uint16_t Q_MIN              = XXXXXX;
const uint16_t Q_DEM_CHAUD        = XXXXXX; // 1150 brut au lancement si T >= 10 C (releve DDE3.0 : ~1115)
const uint16_t Q_DEM_FROID        = XXXXXX; // 1670 brut au lancement si T < 10 C  (releve DDE3.0 a 4 C : 1670)
const uint16_t Q_MAX              = XXXXXX; // 752 brut max en regulation
const float    QI_DEPART          = XXXXXX;
const float    QI_MIN             = XXXXXX; // v44 : abaisse car les octets 2-3 ajoutent du debit a froid
const float    QI_MAX             = XXXXXX; // v44 : moteur froid (430 atteint en butee dans l'essai)
const float    Q2_FROID           = XXXXXX; // v44 : octets 2-3 de 0x100 (DDE d'origine a 4 C : 110..155)
const unsigned long DUREE_POST_DEM_MS = 700;
const float    SURPLUS_POST_DEM   = 80.0f;

// Gains du regulateur PI + soutien climatisation progressif
const float    KP_REGULATEUR      = 1.40f;   // Passe de 0.45f a 1.40f : coup de pied immediat des que la consigne monte
const float    KI_REGULATEUR      = 0.012f;  // Passe de 0.005f a 0.012f : stabilisation plus rapide au regime cible
const float    BONUS_ANTI_CALAGE  = 180.0f;  // Passe de 75.0f a 180.0f : gros surplus de gasoil lors d'une forte demande


// Parametres d'avance PSG5 (recales sur DDE3.0 d'origine : 23.5 deg ralenti -> 32.8 deg a 4000 tr/min)
const uint16_t CALAGE_CONTACT     = XXXXXX; // 24.92 deg contact mis (pompe a l'arret)
const uint16_t CALAGE_DEM_CHAUD   = XXXXXX; // 27.00 deg au lancement si T >= 10 C (releve DDE3.0 : 26..30 deg)
const uint16_t CALAGE_DEM_FROID   = XXXXXX; // 29.00 deg au lancement si T < 10 C  (releve DDE3.0 a 4 C : 29 deg)
const uint16_t CALAGE_ARRET_URG   = XXXXXX; // -6.83 deg lors d'une coupure STOP
const int16_t  CALAGE_MIN_SECUR   = 1200;   // 12.00 deg plancher securite
const int16_t  CALAGE_MAX_SECUR   = 4200;   // 42.00 deg avance max autorisee

// Identifiants CAN emis vers la pompe VP44
const uint32_t ID_316       = 0x316;
const uint32_t ID_329       = 0x329;
const uint32_t ID_700       = 0x700;
const uint32_t ID_CMD_POMPE = 0x100;

uint8_t data316[8] = {XXXXXX, 0x02, 0x00, 0x00, 0x00};
uint8_t data329[8] = {XXXXXX, 0x00, 0x0B, 0x00, 0x00};
uint8_t data700[8] = {XXXXXX0, 0x00, 0x00, 0x00, 0x00};
uint8_t data100[8] = {XXXXXX, 0x00, 0xBC, 0x09, 0x00};

// v45 : detection automatique de la pompe. 0 = inconnue | 1 = 320d (0x100/0x112) | 2 = 318d (0x101/0x113)
uint8_t typePompe = 0;
// Valeurs 318d relevees sur logs d'origine (gazole 5,4 C)
const uint16_t Q_DEM_FROID_318   = XXXXXX; // 1750
const uint16_t CALAGE_DEM_318    = XXXXXX; // 28.00 deg
const float    QI_DEPART_318     = XXXXXX;
const float    QI_MIN_318        = XXXXXX;
const float    QI_MAX_318        = XXXXXX; // v48 : 650 etait trop juste au ralenti froid
// v48 : ralenti froid 318d (DDE d'origine : environ 980 RPM a froid, Q jusqu'a 1000-1300 quand le regime plonge)
const uint16_t RPM_RAL_FROID_318 = 1000;
const unsigned long DUREE_RAL_FROID  = 45000; // maintien apres demarrage
const unsigned long DUREE_DESC_FROID = 15000; // puis retour progressif a 850
const float    Q_MAX_RAL_318     = 1100.0f;   // plafond de debit, ralenti uniquement
const float    BONUS_RAL_318     = 300.0f;
uint8_t data701[8] = {0x56, 0xF9, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

long unsigned int rxId = 0;
unsigned char len = 0;
unsigned char rxBuf[8];

unsigned long lastRx112 = 0;
unsigned long lastRx712 = 0;
uint8_t pumpFlags = 0;
uint8_t pump112[8] = {0};
uint16_t rpmPompeValide = 0;
float tempCarburantC = 20.0f;

bool formatB_Auto    = false;
bool debitAutoriseHW = true;

bool arretDemande = true;
bool etatPrecedentArret = true;
bool coupureSurRegime = false;
bool injectionActive = false;
bool demarrageTermine = false;
uint8_t compteurTramesDemarrage = 0;
unsigned long instantFinDemarrage = 0;
uint16_t lectureA2 = 0;
unsigned long debutAppuiStop = 0;

unsigned long lastSend100 = 0;
unsigned long lastSend20  = 0;
unsigned long lastPrint   = 0;

float qi = QI_DEPART;
unsigned long tPI = 0;
float qPI = QI_DEPART;

// [POT3_PHASE] float dephasageDeg = 20.0f;
// [POT3_PHASE] float precedentDephasageDeg = 20.0f;
// [POT3_PHASE] unsigned long lastToggleUs = 0;
// [POT3_PHASE] bool etatSignalPmh = false;

const unsigned long PERIODE_100       = 5;   // 5 ms pour 0x100 : >= 2 trames par injection jusqu'a 4500 tr/min
const unsigned long PERIODE_20        = 20;  // 20 ms pour 0x316, 0x329, 0x700
const unsigned long DELAI_FILTRE_A2   = 80;
const unsigned long TIMEOUT_CAN_112   = 250;

uint16_t rpmPotBrut    = RPM_RALENTI;
uint16_t rpmPotValide  = RPM_RALENTI;
uint16_t rpmCible      = RPM_RALENTI;
unsigned long debutChutePotA0 = 0;

uint16_t quantiteCalculee = 0;
int16_t  offsetCalagePot  = 0; // Symetrique : +1000 (gauche) .. 0 (milieu) .. -1000 (droite)
uint16_t calageEnvoye     = CALAGE_ARRET_URG;

// [POT3_PHASE] void genererSignalVolantD3(uint16_t rpmMoteur) {
// [POT3_PHASE]   if (rpmMoteur < 20) {
// [POT3_PHASE]     etatSignalPmh = false;
// [POT3_PHASE]     digitalWrite(PIN_SIM_PMH, LOW);
// [POT3_PHASE]     return;
// [POT3_PHASE]   }
// [POT3_PHASE]   unsigned long demiPeriodeUs = 7500000UL / (unsigned long)rpmMoteur;
// [POT3_PHASE]   long deltaDegX10 = (long)((dephasageDeg - precedentDephasageDeg) * 10.0f);
// [POT3_PHASE]   long decalageUs = (deltaDegX10 * 16667L) / (long)rpmMoteur;
// [POT3_PHASE]   precedentDephasageDeg = dephasageDeg;
// [POT3_PHASE]   unsigned long nowUs = micros();
// [POT3_PHASE]   if ((long)(nowUs - lastToggleUs) >= ((long)demiPeriodeUs + decalageUs)) {
// [POT3_PHASE]     lastToggleUs = nowUs;
// [POT3_PHASE]     etatSignalPmh = !etatSignalPmh;
// [POT3_PHASE]     digitalWrite(PIN_SIM_PMH, etatSignalPmh ? HIGH : LOW);
// [POT3_PHASE]   }
// [POT3_PHASE] }

void traiterCaractere(char c, char *cmd, uint8_t &n) {
  if (c == '#') { cmd[0] = c; n = 1; return; }
  if (n == 0) return;
  if (c == '\n' || c == '\r') {
    cmd[n] = 0;
    n = 0;
    if (strcmp(cmd, "#STOP") == 0) { stopLogiciel = true; dernierStop = millis(); }
    else if (strcmp(cmd, "#GO") == 0) stopLogiciel = false; // accepte aussi moteur tournant
    else if (strcmp(cmd, "#HI") != 0) return; // commande inconnue
    if (cmd == cmdUsb) vuUsb = millis(); else vuBt = millis();
    return;
  }
  if (n < 7) cmd[n++] = c; else n = 0;
}

void lireCommandes() {
  while (Serial.available() > 0) traiterCaractere((char)Serial.read(), cmdUsb, nUsb);
  while (bt.available() > 0) traiterCaractere((char)bt.read(), cmdBt, nBt);
  if (stopLogiciel && millis() - dernierStop > DELAI_LIAISON_STOP) stopLogiciel = false; // deconnexion
}

void lireEntrees() {
  formatB_Auto = (typePompe != 2) && (digitalRead(PIN_JMP_FORMAT) == LOW); // 318d : disposition format A, D6 ignore

  debitAutoriseHW = true;
  // debitAutoriseHW = (digitalRead(PIN_JMP_ALLOW_Q) == LOW);

  uint32_t sommeRpm = 0, sommeT = 0, sommeMarche = 0;
  // [POT3_PHASE] uint32_t sommePhase = 0;
//Dans loop(), lireEntrees() est exécuté à chaque tour, mais analogRead est appelé 27 fois d'affilée (3 potentiomètres × 9 lectures). Réduire à 4 lectures divise par deux la latence de lecture sans perdre en stabilité :
  analogRead(PIN_POT_RPM);
  for (uint8_t i = 0; i < 4; i++) sommeRpm += analogRead(PIN_POT_RPM);
  analogRead(PIN_POT_TIMING);
  for (uint8_t i = 0; i < 8; i++) sommeT += analogRead(PIN_POT_TIMING);
  analogRead(PIN_CMD_MARCHE);
  for (uint8_t i = 0; i < 8; i++) sommeMarche += analogRead(PIN_CMD_MARCHE);

  // [POT3_PHASE] analogRead(PIN_POT_PHASE);
  // [POT3_PHASE] for (uint8_t i = 0; i < 8; i++) sommePhase += analogRead(PIN_POT_PHASE);
  // [POT3_PHASE] dephasageDeg = map(sommePhase / 8, 0, 1023, 0, 450) / 10.0f;

  uint16_t adcRpm = sommeRpm / 4; // v50 : 4 lectures, donc diviser par 4
  rpmPotBrut = map(adcRpm, 0, 1023, RPM_RALENTI, RPM_MAX_CONSIGNE);

  if (rpmPotValide > rpmPotBrut && (rpmPotValide - rpmPotBrut) > 800) {
    if (debutChutePotA0 == 0) debutChutePotA0 = millis();
    if (millis() - debutChutePotA0 >= 120) {
      rpmPotValide = rpmPotBrut;
    }
  } else {
    debutChutePotA0 = 0;
    rpmPotValide = rpmPotBrut;
  }

  // Pot 2 (A1) symetrique : 0 (gauche) -> +10.00 deg | 512 (milieu) -> 0.00 deg | 1023 (droite) -> -10.00 deg
  offsetCalagePot = (int16_t)map(sommeT / 8, 0, 1023, 1000, -1000);
  if (offsetCalagePot > -100 && offsetCalagePot < 100) offsetCalagePot = 0; // v48 : zone neutre +/-1 deg au milieu
  lectureA2  = sommeMarche / 8;

  bool signalMarcheValide = (lectureA2 >= SEUIL_MARCHE_MIN);

  if (!signalMarcheValide) {
    if (debutAppuiStop == 0) debutAppuiStop = millis();
    if (millis() - debutAppuiStop >= DELAI_FILTRE_A2) arretDemande = true;
  } else {
    debutAppuiStop = 0;
    arretDemande = false;
  }

  if (stopLogiciel) arretDemande = true; // v53 : meme effet que l'interrupteur

  if (arretDemande && !etatPrecedentArret) {
    Serial.print(">>> STOP SECURITE POSITIVE (A2 ADC="); Serial.print(lectureA2); Serial.println(") <<<");
  } else if (!arretDemande && etatPrecedentArret) {
    Serial.print(">>> CONTACT MARCHE VALIDE (A2 ADC="); Serial.print(lectureA2); Serial.println(") <<<");
  }
  etatPrecedentArret = arretDemande;
}

void readCanFeedback() {
  unsigned long now = millis();
  uint8_t *p112 = pump112;
  while (CAN_MSGAVAIL == CAN.checkReceive()) {
    CAN.readMsgBuf(&rxId, &len, rxBuf);
    uint32_t id = rxId & 0x7FF;

    if (id == 0x712 || id == 0x713) {
      typePompe = (id == 0x713) ? 2 : 1;
      lastRx712 = now;
    }

    if ((id == 0x112 || id == 0x113) && len >= 8) {
      typePompe = (id == 0x113) ? 2 : 1;
      formatB_Auto = (typePompe != 2) && (digitalRead(PIN_JMP_FORMAT) == LOW);
      lastRx112 = now;
      pumpFlags = rxBuf[1];
      for (uint8_t i = 0; i < 8; i++) *(p112 + i) = rxBuf[i];

      uint16_t rpmBrut = 0;
      if (!formatB_Auto) {
        uint16_t raw45 = (uint16_t)(*(p112 + 4)) | ((uint16_t)(*(p112 + 5)) << 8);
        rpmBrut = raw45 / 4;
        uint16_t rawTemp = (uint16_t)(*(p112 + 6)) | ((uint16_t)(*(p112 + 7)) << 8);
        tempCarburantC = (rawTemp / 100.0f) - 40.0f;
      } else {
        uint16_t raw23 = (uint16_t)(*(p112 + 2)) | ((uint16_t)(*(p112 + 3)) << 8);
        rpmBrut = raw23 / 16;
        tempCarburantC = (float)(*(p112 + 6)) - 60.0f;
      }

      if (rpmBrut <= 3000) {
        rpmPompeValide = rpmBrut;
        uint16_t rpmMoteurMesure = rpmPompeValide * 2;

        if (!demarrageTermine) {
          if (rpmMoteurMesure >= RPM_SEUIL_LANCEMENT) {
            if (compteurTramesDemarrage < NB_TRAMES_CONFIRM_DEM) {
              compteurTramesDemarrage++;
            }
            if (compteurTramesDemarrage >= NB_TRAMES_CONFIRM_DEM) {
              demarrageTermine = true;
              instantFinDemarrage = now;
            }
          } else {
            compteurTramesDemarrage = 0;
          }
        }
      }
    }
  }

  if ((lastRx112 != 0) && (now - lastRx112 > 650)) {
    pumpFlags = 0;
    rpmPompeValide = 0;
    demarrageTermine = false;
    compteurTramesDemarrage = 0;
    for (uint8_t i = 0; i < 8; i++) *(p112 + i) = 0;
    lastRx112 = 0;
    lastRx712 = 0;
    Serial.println("Coupure alimentation VP44");
  }
}

// Courbe d'avance relevee sur le DDE d'origine de la 318d
int32_t avanceOrigine318(uint16_t rpm) {
  static const uint16_t R[] = { 850, 1000, 1750, 2000, 2500, 3000, 3500, 4000};
  static const uint16_t A[] = {2500, 2590, 2575, 2740, 2790, 2860, 2960, 3230};
  // v48 : quand le regime plonge sous 850, le DDE d'origine ajoute de l'avance (environ 27.5 deg)
  if (rpm <= R[0]) return map(constrain(rpm, (uint16_t)600, (uint16_t)850), 600, 850, 2750, A[0]);
  for (uint8_t i = 1; i < 8; i++) {
    if (rpm <= R[i]) return map(rpm, R[i - 1], R[i], A[i - 1], A[i]);
  }
  return A[7];
}

void majTramesModeAutonome() {
  bool est318 = (typePompe == 2);
  float qiDepart = est318 ? QI_DEPART_318 : QI_DEPART;
  float qiMin    = est318 ? QI_MIN_318 : QI_MIN;
  float qiMax    = est318 ? QI_MAX_318 : QI_MAX;
  unsigned long now = millis();
bool lienOk = (lastRx112 != 0) && (now - lastRx112 < TIMEOUT_CAN_112);
uint16_t rpmPompe = lienOk ? rpmPompeValide : 0;
uint16_t rpmMoteurReel = rpmPompe * 2;
bool demarrageAFroid = (tempCarburantC < 10.0f);
// [POT3_PHASE] genererSignalVolantD3(rpmMoteurReel);
if (rpmPompe == 0 || arretDemande || !lienOk) {
demarrageTermine = false;
compteurTramesDemarrage = 0;
rpmCible = rpmPotValide;
}
coupureSurRegime = (rpmMoteurReel > RPM_LIMITE_ABSOLUE);
injectionActive = (debitAutoriseHW && lienOk && rpmPompe > 25 && !arretDemande && !coupureSurRegime);
if (arretDemande || coupureSurRegime || !injectionActive) {
quantiteCalculee = 0x0000;
qi = qiDepart;
qPI = qiDepart;
tPI = now;
} else if (!demarrageTermine) {
// Demarrage adaptatif selon temperature carburant T : 1670 a froid (< 10 C), 1150 a chaud (>= 10 C)
quantiteCalculee = demarrageAFroid ? (est318 ? Q_DEM_FROID_318 : Q_DEM_FROID) : Q_DEM_CHAUD;
qi = qiDepart;
qPI = qiDepart;
tPI = now;
rpmCible = rpmPotValide;
} else {
// v48 : plancher de regime a froid et plafond de debit elargi au ralenti
uint16_t plancher = RPM_RALENTI;
unsigned long depuisDem = now - instantFinDemarrage;
if (est318 && tempCarburantC < 20.0f) {
if (depuisDem < DUREE_RAL_FROID) plancher = RPM_RAL_FROID_318;
else if (depuisDem < DUREE_RAL_FROID + DUREE_DESC_FROID)
plancher = map(depuisDem - DUREE_RAL_FROID, 0, DUREE_DESC_FROID, RPM_RAL_FROID_318, RPM_RALENTI);
}
bool aideRalenti = est318 && rpmMoteurReel < 1200 && rpmPotValide <= 1200;
float qPlafond = aideRalenti ? Q_MAX_RAL_318 : (float)Q_MAX;
if (now - tPI >= 20) {
tPI = now;
// Dashpot a 2 etages : rapide au-dessus de 1200 RPM, doux sous 1200 RPM pour poser le ralenti sans plonger
uint16_t pasDescente = (rpmCible > 1200) ? DASHPOT_DESCENTE_HAUT : DASHPOT_DESCENTE_BAS;
if (rpmPotValide >= rpmCible) {
rpmCible = rpmPotValide;
} else if (rpmCible - rpmPotValide > pasDescente) {
rpmCible -= pasDescente;
} else {
rpmCible = rpmPotValide;
}
float e = (float)max(rpmCible, plancher) - (float)rpmMoteurReel;
qi = constrain(qi + KI_REGULATEUR * e, qiMin, qiMax);
float renfortCharge = constrain((e - 15.0f) * 1.25f, 0.0f, aideRalenti ? BONUS_RAL_318 : BONUS_ANTI_CALAGE);
qPI = constrain(qi + (KP_REGULATEUR * e) + renfortCharge, 0.0f, qPlafond);
}
unsigned long dtPostDem = now - instantFinDemarrage;
float qFinale = qPI;
if (dtPostDem < DUREE_POST_DEM_MS) {
float ratio = (float)(DUREE_POST_DEM_MS - dtPostDem) / (float)DUREE_POST_DEM_MS;
qFinale += SURPLUS_POST_DEM * ratio;
}
// Amortisseur anti-plongee : remet un filet de gasoil des que le moteur passe sous 1100 RPM
if (rpmMoteurReel < 1100 && qFinale < 180.0f) {
qFinale = 180.0f;
}
quantiteCalculee = (uint16_t)constrain(qFinale, 0.0f, qPlafond);
}
// v45 : la 318d a sa propre courbe (avanceOrigine318)
// Avance recalee sur DDE3.0 d'origine : 23.5 deg (850 RPM) -> 32.8 deg (4000 RPM) + Pot 2 symetrique
if (arretDemande) {
calageEnvoye = CALAGE_ARRET_URG;
} else if (rpmPompe == 0) {
calageEnvoye = CALAGE_CONTACT;
} else if (!demarrageTermine) {
calageEnvoye = demarrageAFroid ? (est318 ? CALAGE_DEM_318 : CALAGE_DEM_FROID) : CALAGE_DEM_CHAUD;
} else {
int32_t calageAuto = est318 ? avanceOrigine318(rpmMoteurReel) : map((int32_t)constrain(rpmMoteurReel, (uint16_t)850, (uint16_t)4000), 850, 4000, 2350, 3280);
int32_t calageTotal = constrain(calageAuto + (int32_t)offsetCalagePot, (int32_t)CALAGE_MIN_SECUR, (int32_t)CALAGE_MAX_SECUR);
calageEnvoye = (uint16_t)calageTotal;
}
uint8_t *p100 = data100;
*(p100 + 0) = quantiteCalculee & 0xFF;
*(p100 + 1) = (quantiteCalculee >> 8) & 0xFF;
// v44 : octets 2-3 a froid : 150 jusqu'a 10 C, puis diminution jusqu'a 0 a 30 C (rampe choisie, non relevee)
// Seulement moteur lance et Q > 0
uint16_t q2 = 0;
if (!est318 && demarrageTermine && quantiteCalculee > 0) { // 318d : octets 2-3 toujours a 0 d'origine
q2 = (uint16_t)constrain(Q2_FROID * (30.0f - tempCarburantC) / 20.0f, 0.0f, Q2_FROID);
}
*(p100 + 2) = q2 & 0xFF;
*(p100 + 3) = (q2 >> 8) & 0xFF;
if (!formatB_Auto) {
uint16_t rpmMoteurX4 = rpmMoteurReel * 4;
*(p100 + 4) = calageEnvoye & 0xFF;
*(p100 + 5) = (calageEnvoye >> 8) & 0xFF;
*(p100 + 6) = rpmMoteurX4 & 0xFF;
*(p100 + 7) = (rpmMoteurX4 >> 8) & 0xFF;
} else {
*(p100 + 4) = 0x00;
*(p100 + 5) = calageEnvoye & 0xFF;
*(p100 + 6) = (calageEnvoye >> 8) & 0xFF;
*(p100 + 7) = (uint8_t)min((uint16_t)254, rpmMoteurReel / 32);
}
uint16_t rpmSimuleDde = injectionActive ? max((uint16_t)1200, rpmMoteurReel) : 0;
uint16_t rpm316Can = (uint16_t)(((uint32_t)rpmSimuleDde * 64) / 10);
uint8_t *p316 = data316;
*(p316 + 0) = 0x27;
*(p316 + 1) = injectionActive ? 0x10 : 0x00;
*(p316 + 2) = rpm316Can & 0xFF;
*(p316 + 3) = (rpm316Can >> 8) & 0xFF;
if (arretDemande || coupureSurRegime || !lienOk) {
digitalWrite(PIN_LED_DEF, HIGH);
digitalWrite(PIN_LED_INJ, LOW);
} else {
digitalWrite(PIN_LED_DEF, LOW);
if (injectionActive) digitalWrite(PIN_LED_INJ, HIGH);
else digitalWrite(PIN_LED_INJ, (millis() / 500) % 2);
}
}
void setup() {
// [POT3_PHASE] pinMode(PIN_SIM_PMH, OUTPUT);
// [POT3_PHASE] digitalWrite(PIN_SIM_PMH, LOW);
pinMode(PIN_LED_DEF, OUTPUT);
pinMode(PIN_LED_INJ, OUTPUT);
pinMode(PIN_JMP_FORMAT, INPUT_PULLUP);
pinMode(PIN_JMP_ALLOW_Q, INPUT_PULLUP);
digitalWrite(PIN_LED_DEF, HIGH);
digitalWrite(PIN_LED_INJ, LOW);
Serial.begin(115200);
bt.begin(9600);
if (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) == CAN_OK) {
Serial.println("MCP2515 OK - Controleur VP44 v55 (STOP tableau de bord + compteur de connexions)");
} else {
Serial.println("Erreur MCP2515 !");
while (1) { digitalWrite(PIN_LED_DEF, !digitalRead(PIN_LED_DEF)); delay(100); }
}
CAN.setMode(MCP_NORMAL);
lireEntrees();
}
void loop() {
lireCommandes();
lireEntrees();
readCanFeedback();
majTramesModeAutonome();
unsigned long now = millis();
uint8_t *p112 = pump112;
if (now - lastPrint >= 500) {
lastPrint = now;
uint16_t rpmMoteur = rpmPompeValide * 2;
float calageDeg = ((int16_t)calageEnvoye) / 100.0f;
bool rx712Actif = (lastRx712 != 0) && (now - lastRx712 < 100);
Serial.print(typePompe == 2 ? "318d (0x101) " : (typePompe == 1 ? "320d (0x100) " : "POMPE ? "));
Serial.print(formatB_Auto ? "BOITE:AUTO (FmtB)" : "BOITE:MANUELLE (FmtA)");
Serial.print(debitAutoriseHW ? " | [Q:ON]" : " | [Q:OFF]");
Serial.print(" | 112_Oct1:0x"); Serial.print(pumpFlags, HEX);
Serial.print(" | 712:"); Serial.print(rx712Actif ? "EMET" : "SILENCE");
Serial.print(" | Etat:");
if (arretDemande) Serial.print("STOP");
else if (coupureSurRegime) Serial.print("SUR-REGIME");
else if (injectionActive) Serial.print(!demarrageTermine ? "DEMARRAGE" : "INJ_PI");
else Serial.print("ATTENTE");
Serial.print(" | Reel:"); Serial.print(rpmMoteur);
Serial.print(" RPM (Cible:"); Serial.print(rpmCible); Serial.print(")");
Serial.print(" | Q:"); Serial.print(quantiteCalculee);
Serial.print(" (qi:"); Serial.print((int)qi); Serial.print(")");
Serial.print(" | Q2:"); Serial.print((uint16_t)data100[2] | ((uint16_t)data100[3] << 8));
Serial.print(" | Pot2:"); Serial.print(offsetCalagePot / 100.0f, 1);
Serial.print(" | Cal:"); Serial.print(calageDeg, 2);
// [POT3_PHASE] Serial.print("deg | PhaseD3:"); Serial.print(dephasageDeg, 1);
Serial.print("deg | T:"); Serial.print(tempCarburantC, 1); Serial.print("C");
Serial.print(" | BTN:"); Serial.print(stopLogiciel ? 1 : 0);
Serial.print(" | USB:"); Serial.print(present(vuUsb) ? 1 : 0);
Serial.print(" BT:"); Serial.print(present(vuBt) ? 1 : 0);
if (lastRx112 != 0) {
if (!formatB_Auto && (*(p112 + 7) == 0x00)) {
Serial.print("  <-- ALERTE: Pompe AUTO detectee sur cavalier MANUELLE (relier D6 a GND) !");
} else if (formatB_Auto && (*(p112 + 7) != 0x00)) {
Serial.print("  <-- ALERTE: Pompe MANUELLE detectee sur cavalier AUTO (ouvrir D6) !");
}
}
Serial.println();
// v51 : ligne compacte pour le Bluetooth (envoyee ensuite octet par octet)
if (btPos >= btLen) {
uint8_t etat = arretDemande ? 0 : (coupureSurRegime ? 1 : (injectionActive ? (!demarrageTermine ? 2 : 3) : 4));
int n = snprintf(btBuf, sizeof(btBuf), "D;%u;%u;%u;%u;%u;%u;%u;%u;%u;%d;%u;%d;%d;%d;%u;%u;%u\n",
(unsigned)typePompe, (unsigned)formatB_Auto, (unsigned)debitAutoriseHW, (unsigned)pumpFlags,
(unsigned)rx712Actif, (unsigned)etat, (unsigned)rpmMoteur, (unsigned)rpmCible, (unsigned)quantiteCalculee,
(int)qi, (unsigned)((uint16_t)data100[2] | ((uint16_t)data100[3] << 8)),
(int)(offsetCalagePot / 10), (int)(int16_t)calageEnvoye, (int)(tempCarburantC * 10.0f), (unsigned)stopLogiciel, (unsigned)present(vuUsb), (unsigned)present(vuBt));
btLen = (n > 0 && n < (int)sizeof(btBuf)) ? n : 0;
btPos = 0;
}
}
// v51 : un seul octet par tour de boucle (environ 1 ms) pour ne pas retarder les trames CAN
if (btPos < btLen) bt.write((uint8_t)btBuf[btPos++]);
if (now - lastSend100 >= PERIODE_100) {
lastSend100 = now;
if (typePompe != 0) CAN.sendMsgBuf(ID_CMD_POMPE + (typePompe == 2 ? 1 : 0), 0, 8, data100);
}
if (now - lastSend20 >= PERIODE_20) {
lastSend20 = now;
CAN.sendMsgBuf(ID_316, 0, 8, data316);
CAN.sendMsgBuf(ID_329, 0, 8, data329);
bool pompeEnAttenteInit = (lastRx112 == 0) || ((lastRx712 != 0) && (now - lastRx712 < 100));
if (pompeEnAttenteInit) {
if (typePompe != 2) CAN.sendMsgBuf(ID_700, 0, 8, data700);
if (typePompe != 1) CAN.sendMsgBuf(ID_700 + 1, 0, 8, data701);
}
}
}
