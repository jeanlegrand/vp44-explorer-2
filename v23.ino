#include <mcp_can.h>
#include <SPI.h>

MCP_CAN CAN(9);

// Broches Seeeduino V4.2 (selecteur sur 5V) version v 35 du 23 12 2026 OK sur ma vielle  BMW 320d 100kw de 560 000 km de 2000 boite automatique GM d origine :o)
const uint8_t PIN_POT_RPM     = A0; // Consigne regime (850 a 4000 tr/min)
const uint8_t PIN_POT_TIMING  = A1; // Consigne calage : gauche = PLUS D'AVANCE (6 deg) | droite = PLUS DE RETARD (22 deg)
const uint8_t PIN_CMD_MARCHE  = A2; // SECURITE POSITIVE : +12V..14.8V via pont 100k/47k = MARCHE | Ouvert/0V = STOP
// [POT3_PHASE] const uint8_t PIN_POT_PHASE   = A3; // Potentiometre 10k : Reglage dephasage sortie D3 (0 a 45 deg vilo, 20 deg au milieu)
// [POT3_PHASE] const uint8_t PIN_SIM_PMH     = 3;  // Sortie 5V carre (4 tops/tour moteur) -> vers interface 12V -> VP44 broche 8
const uint8_t PIN_LED_DEF     = 4;  // LED Rouge D4 : Arret actif, sur-regime ou defaut CAN
const uint8_t PIN_LED_INJ     = 5;  // LED Verte D5 : Injection OK
const uint8_t PIN_JMP_FORMAT  = 6;  // Cavalier Format : Ouvert = BOITE MANUELLE (Format A) | GND = BOITE AUTO (Format B)
const uint8_t PIN_JMP_ALLOW_Q = 7;  // Cavalier Securite Debit (desactive pour le moment, voir lireEntrees())

// Seuil securite positive sur A2 (pont 100k serie + 47k vers GND : 0V si fil coupe, > 350 ADC si +12V present)
const uint16_t SEUIL_MARCHE_MIN = 350;

// Plages de regime moteur (tr/min vilebrequin)
const uint16_t RPM_RALENTI            = 850;
const uint16_t RPM_MAX_CONSIGNE       = 4000;
const uint16_t RPM_SEUIL_LANCEMENT    = 700;  // Au-dessus de 700 tr/min (confirme sur 3 trames), fin de lancement
const uint8_t  NB_TRAMES_CONFIRM_DEM  = 3;    // 3 trames 0x112 consecutives (~100 ms) requises pour valider le lancement
const uint16_t RPM_LIMITE_ABSOLUE     = 4300; // Plafond absolu de securite moteur (coupure franche)
const uint16_t DASHPOT_MAX_DESCENTE   = 90;   // Lacher de gaz vif : -90 tr/min toutes les 20 ms (-4500 tr/min/s)

// Plages de quantite brute (unites trame 0x100)
const uint16_t Q_MIN              = 0x0000; // 0
const uint16_t Q_DEMARRAGE        = 0x0496; // 1174 brut (quantite demarrage reelle observee)
const uint16_t Q_MAX              = 0x02F0; // 752 brut max en regulation
const float    QI_DEPART          = 285.0f; // Dose de base ralenti
const float    QI_MIN             = 250.0f; // Plancher integral : ralenti chaud a 850 tr/min
const float    QI_MAX             = 430.0f; // Plafond integral borne
const unsigned long DUREE_POST_DEM_MS = 700;  // Rampe courte de 0,7 s apres lancement
const float    SURPLUS_POST_DEM   = 80.0f;  // Surplus leger (+80) decroissant sur 0,7 s

// Gains du regulateur PI stable + soutien climatisation
const float    KP_REGULATEUR      = 0.45f;
const float    KI_REGULATEUR      = 0.005f;
const float    BONUS_ANTI_CALAGE  = 75.0f;

// Plage de calage PSG5 (valeur basse = PLUS D'AVANCE | valeur haute = PLUS DE RETARD)
const uint16_t CALAGE_CONTACT     = 0x09BC; // 24.92 deg contact mis (pompe a l'arret)
const uint16_t CALAGE_DEMARRAGE   = 0x04B0; // 12.00 deg : forte avance automatique au lancement pour demarrage franc
const uint16_t CALAGE_ARRET_URG   = 0xFD55; // -6.83 deg (int16_t) lors d'une coupure STOP
const uint16_t CALAGE_POT_AVANCE  = 0x0258; //  6.00 deg (Pot 2 a gauche = forte avance pour haut regime > 2800 tr/min)
const uint16_t CALAGE_POT_RETARD  = 0x0898; // 22.00 deg (Pot 2 a droite = retard max sans butee ni fumee excessive)

// Identifiants CAN emis vers la pompe VP44
const uint32_t ID_316       = 0x316;
const uint32_t ID_329       = 0x329;
const uint32_t ID_700       = 0x700;
const uint32_t ID_CMD_POMPE = 0x100;

uint8_t data316[8] = {0x27, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00};
uint8_t data329[8] = {0x40, 0x76, 0xFF, 0x00, 0x00, 0x0B, 0x00, 0x00};
uint8_t data700[8] = {0x56, 0xF9, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00};
uint8_t data100[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0xBC, 0x09, 0x00};

long unsigned int rxId = 0;
unsigned char len = 0;
unsigned char rxBuf[8];

unsigned long lastRx112 = 0;
unsigned long lastRx712 = 0;
uint8_t pumpFlags = 0;
uint8_t pump112[8] = {0};
uint16_t rpmPompeValide = 0;
float tempCarburantC = 0.0f;

bool formatB_Auto    = false; // false = Boite Manuelle Format A (0470504005/004) | true = Boite Auto Format B (0470504020)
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

unsigned long lastSend20  = 0;
unsigned long lastPrint   = 0;

// Variables du regulateur PI
float qi = QI_DEPART;
unsigned long tPI = 0;
float qPI = QI_DEPART;

// [POT3_PHASE] Variables pour le 3eme potentiometre (A3) et le signal volant moteur (D3)
// [POT3_PHASE] float dephasageDeg = 20.0f;
// [POT3_PHASE] float precedentDephasageDeg = 20.0f;
// [POT3_PHASE] unsigned long lastToggleUs = 0;
// [POT3_PHASE] bool etatSignalPmh = false;

const unsigned long PERIODE_20        = 20;  // 20 ms exacts pour 0x100, 0x316, 0x329, 0x700
const unsigned long DELAI_FILTRE_A2   = 80;  // Anti-rebond 80 ms sur coupure A2
const unsigned long TIMEOUT_CAN_112   = 250; // Perte liaison CAN : 250 ms

uint16_t rpmPotBrut    = RPM_RALENTI;
uint16_t rpmPotValide  = RPM_RALENTI;
uint16_t rpmCible      = RPM_RALENTI;
unsigned long debutChutePotA0 = 0;

uint16_t quantiteCalculee = 0;
uint16_t calagePot = CALAGE_DEMARRAGE;
uint16_t calageEnvoye = CALAGE_ARRET_URG;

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

void lireEntrees() {
  formatB_Auto = (digitalRead(PIN_JMP_FORMAT) == LOW);

  debitAutoriseHW = true;
  // debitAutoriseHW = (digitalRead(PIN_JMP_ALLOW_Q) == LOW);

  uint32_t sommeRpm = 0, sommeT = 0, sommeMarche = 0;
  // [POT3_PHASE] uint32_t sommePhase = 0;

  analogRead(PIN_POT_RPM);
  for (uint8_t i = 0; i < 8; i++) sommeRpm += analogRead(PIN_POT_RPM);
  analogRead(PIN_POT_TIMING);
  for (uint8_t i = 0; i < 8; i++) sommeT += analogRead(PIN_POT_TIMING);
  analogRead(PIN_CMD_MARCHE);
  for (uint8_t i = 0; i < 8; i++) sommeMarche += analogRead(PIN_CMD_MARCHE);

  // [POT3_PHASE] analogRead(PIN_POT_PHASE);
  // [POT3_PHASE] for (uint8_t i = 0; i < 8; i++) sommePhase += analogRead(PIN_POT_PHASE);
  // [POT3_PHASE] dephasageDeg = map(sommePhase / 8, 0, 1023, 0, 450) / 10.0f;

  uint16_t adcRpm = sommeRpm / 8;
  rpmPotBrut = map(adcRpm, 0, 1023, RPM_RALENTI, RPM_MAX_CONSIGNE);

  // Filtre anti-vibration sur Pot 1 (A0)
  if (rpmPotValide > rpmPotBrut && (rpmPotValide - rpmPotBrut) > 800) {
    if (debutChutePotA0 == 0) debutChutePotA0 = millis();
    if (millis() - debutChutePotA0 >= 120) {
      rpmPotValide = rpmPotBrut;
    }
  } else {
    debutChutePotA0 = 0;
    rpmPotValide = rpmPotBrut;
  }

  // Pot 2 (A1) : 0V (gauche) = 6.00 deg (avance) -> 5V (droite) = 22.00 deg (retard)
  calagePot  = map(sommeT / 8, 0, 1023, CALAGE_POT_AVANCE, CALAGE_POT_RETARD);
  lectureA2  = sommeMarche / 8;

  bool signalMarcheValide = (lectureA2 >= SEUIL_MARCHE_MIN);

  if (!signalMarcheValide) {
    if (debutAppuiStop == 0) debutAppuiStop = millis();
    if (millis() - debutAppuiStop >= DELAI_FILTRE_A2) arretDemande = true;
  } else {
    debutAppuiStop = 0;
    arretDemande = false;
  }

  if (arretDemande && !etatPrecedentArret) {
    Serial.print(">>> STOP SECURITE POSITIVE (A2 ADC="); Serial.print(lectureA2); Serial.println(") <<<");
  } else if (!arretDemande && etatPrecedentArret) {
    Serial.print(">>> CONTACT MARCHE VALIDE (A2 ADC="); Serial.print(lectureA2); Serial.println(") <<<");
  }
  etatPrecedentArret = arretDemande;
}

void readCanFeedback() {
  unsigned long now = millis();
  while (CAN_MSGAVAIL == CAN.checkReceive()) {
    CAN.readMsgBuf(&rxId, &len, rxBuf);
    uint32_t id = rxId & 0x7FF;

    if (id == 0x712) {
      lastRx712 = now;
    }

    if (id == 0x112 && len >= 8) {
      lastRx112 = now;
      pumpFlags = rxBuf[1];
      for (uint8_t i = 0; i < 8; i++) pump112[i] = rxBuf[i];

      uint16_t rpmBrut = 0;
      if (!formatB_Auto) {
        // Format A (0470504005 / 004) : octets 4-5 / 4 ; temperature : (octets 6-7 / 100) - 40
        uint16_t raw45 = (uint16_t)pump112[4] | ((uint16_t)pump112[5] << 8);
        rpmBrut = raw45 / 4;
        uint16_t rawTemp = (uint16_t)pump112[6] | ((uint16_t)pump112[7] << 8);
        tempCarburantC = (rawTemp / 100.0f) - 40.0f;
      } else {
        // Format B (0470504020) : octets 2-3 / 16 ; octet 6 = temp + 60
        uint16_t raw23 = (uint16_t)pump112[2] | ((uint16_t)pump112[3] << 8);
        rpmBrut = raw23 / 16;
        tempCarburantC = (float)pump112[6] - 60.0f;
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
for (uint8_t i = 0; i < 8; i++) pump112[i] = 0;
lastRx112 = 0;
lastRx712 = 0;
Serial.println("Coupure alimentation VP44");
}
}
void majTramesModeAutonome() {
unsigned long now = millis();
bool lienOk = (lastRx112 != 0) && (now - lastRx112 < TIMEOUT_CAN_112);
uint16_t rpmPompe = lienOk ? rpmPompeValide : 0;
uint16_t rpmMoteurReel = rpmPompe * 2;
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
qi = QI_DEPART;
qPI = QI_DEPART;
tPI = now;
} else if (!demarrageTermine) {
quantiteCalculee = Q_DEMARRAGE; // 1174 brut
qi = QI_DEPART;
qPI = QI_DEPART;
tPI = now;
rpmCible = rpmPotValide;
} else {
if (now - tPI >= 20) {
tPI = now;
if (rpmPotValide >= rpmCible) {
rpmCible = rpmPotValide;
} else if (rpmCible - rpmPotValide > DASHPOT_MAX_DESCENTE) {
rpmCible -= DASHPOT_MAX_DESCENTE;
} else {
rpmCible = rpmPotValide;
}
float e = (float)rpmCible - (float)rpmMoteurReel;
qi = constrain(qi + KI_REGULATEUR * e, QI_MIN, QI_MAX);
float renfortCharge = (e > 45.0f) ? BONUS_ANTI_CALAGE : 0.0f;
qPI = constrain(qi + (KP_REGULATEUR * e) + renfortCharge, 0.0f, (float)Q_MAX);
}
unsigned long dtPostDem = now - instantFinDemarrage;
if (dtPostDem < DUREE_POST_DEM_MS) {
float ratio = (float)(DUREE_POST_DEM_MS - dtPostDem) / (float)DUREE_POST_DEM_MS;
float surplusPostDem = SURPLUS_POST_DEM * ratio;
quantiteCalculee = (uint16_t)constrain(qPI + surplusPostDem, 0.0f, (float)Q_MAX);
} else {
quantiteCalculee = (uint16_t)qPI;
}
}
// Gestion du calage : STOP (-6.83 deg) | Arret (24.92 deg) | Lancement (12.00 deg avance) | Rotation (Pot 2)
if (arretDemande) {
calageEnvoye = CALAGE_ARRET_URG;
} else if (rpmPompe == 0) {
calageEnvoye = CALAGE_CONTACT;
} else if (!demarrageTermine) {
calageEnvoye = CALAGE_DEMARRAGE;
} else {
calageEnvoye = calagePot;
}
data100[0] = quantiteCalculee & 0xFF;
data100[1] = (quantiteCalculee >> 8) & 0xFF;
data100[2] = 0x00;
data100[3] = 0x00;
if (!formatB_Auto) {
uint16_t rpmMoteurX4 = rpmMoteurReel * 4;
data100[4] = calageEnvoye & 0xFF;
data100[5] = (calageEnvoye >> 8) & 0xFF;
data100[6] = rpmMoteurX4 & 0xFF;
data100[7] = (rpmMoteurX4 >> 8) & 0xFF;
} else {
data100[4] = 0x00;
data100[5] = calageEnvoye & 0xFF;
data100[6] = (calageEnvoye >> 8) & 0xFF;
data100[7] = (uint8_t)min((uint16_t)254, rpmMoteurReel / 32);
}
uint16_t rpmSimuleDde = injectionActive ? max((uint16_t)1200, rpmMoteurReel) : 0;
uint16_t rpm316Can = (uint16_t)(((uint32_t)rpmSimuleDde * 64) / 10);
data316[0] = 0x27;
data316[1] = injectionActive ? 0x10 : 0x00;
data316[2] = rpm316Can & 0xFF;
data316[3] = (rpm316Can >> 8) & 0xFF;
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
if (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) == CAN_OK) {
Serial.println("MCP2515 OK - Controleur VP44 v35 (Plage Avance 6..22 deg + Avance Demarrage 12 deg)");
} else {
Serial.println("Erreur MCP2515 !");
while (1) { digitalWrite(PIN_LED_DEF, !digitalRead(PIN_LED_DEF)); delay(100); }
}
CAN.setMode(MCP_NORMAL);
lireEntrees();
}
void loop() {
lireEntrees();
readCanFeedback();
majTramesModeAutonome();
unsigned long now = millis();
if (now - lastPrint >= 500) {
lastPrint = now;
uint16_t rpmMoteur = rpmPompeValide * 2;
float calageDeg = ((int16_t)calageEnvoye) / 100.0f;
bool rx712Actif = (lastRx712 != 0) && (now - lastRx712 < 100);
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
Serial.print(" | Cal:"); Serial.print(calageDeg, 2);
// [POT3_PHASE] Serial.print("deg | PhaseD3:"); Serial.print(dephasageDeg, 1);
Serial.print("deg | T:"); Serial.print(tempCarburantC, 1); Serial.print("C");
if (lastRx112 != 0) {
if (!formatB_Auto && pump112[7] == 0x00) {
Serial.print("  <-- ALERTE: Pompe AUTO detectee sur cavalier MANUELLE (relier D6 a GND) !");
} else if (formatB_Auto && pump112[7] != 0x00) {
Serial.print("  <-- ALERTE: Pompe MANUELLE detectee sur cavalier AUTO (ouvrir D6) !");
}
}
Serial.println();
}
if (now - lastSend20 >= PERIODE_20) {
lastSend20 = now;
CAN.sendMsgBuf(ID_CMD_POMPE, 0, 8, data100);
CAN.sendMsgBuf(ID_316, 0, 8, data316);
CAN.sendMsgBuf(ID_329, 0, 8, data329);
bool pompeEnAttenteInit = (lastRx112 == 0) || ((lastRx712 != 0) && (now - lastRx712 < 100));
if (pompeEnAttenteInit) {
CAN.sendMsgBuf(ID_700, 0, 8, data700);
}
}
}
