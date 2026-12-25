/*
  PANNES A DISTANCE - carte ESP32 8 relais (type ESP32_Relay_X8)
  Version 1.0

  Relais au repos  = COM relie a NC = le vehicule fonctionne.
  Relais active    = COM coupe de NC = la panne est presente.
  A chaque mise sous tension, tous les relais sont au repos.

  Bibliotheque necessaire : NimBLE-Arduino (version 2.x)
  Carte a choisir dans Arduino IDE : "ESP32 Dev Module"
*/
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_random.h>
#include <mbedtls/md.h>

// ---------- Brochage de la carte ----------
static const uint8_t RELAIS[8] = {32, 33, 25, 26, 27, 14, 12, 13};
static const uint8_t LED = 23;
static const uint8_t BOUTON = 0;  // bouton IO0

// ---------- Reglages de depart ----------
static const char *NOM_DEPART = "Pannes-01";
static const char *CODE_DEPART = "changer-moi";  // a changer a la premiere connexion

static const uint8_t ESSAIS_MAX = 5;
static const uint32_t BLOCAGE_MS = 60000;
static const uint32_t DELAI_CODE_MS = 45000;        // connecte sans code : deconnexion
static const uint32_t DELAI_INACTIF_MS = 15UL * 60000;  // libere la carte pour un collegue

#define UUID_SERVICE "7a1f0001-3c5e-4b7a-9d21-5e8c49510001"
#define UUID_ALEA    "7a1f0002-3c5e-4b7a-9d21-5e8c49510001"
#define UUID_CMD     "7a1f0003-3c5e-4b7a-9d21-5e8c49510001"
#define UUID_ETAT    "7a1f0004-3c5e-4b7a-9d21-5e8c49510001"
#define UUID_NOM     "7a1f0005-3c5e-4b7a-9d21-5e8c49510001"

struct Message { uint8_t type; uint16_t conn; uint8_t len; uint8_t data[80]; };  // type 0 commande, 1 connexion, 2 deconnexion
static QueueHandle_t file;
static Preferences prefs;
static NimBLEServer *serveur;
static NimBLECharacteristic *cAlea, *cEtat, *cNom;

static String nom, code;
static uint8_t alea[16];
static bool connecte = false, autorise = false;
static uint16_t connId = 0;
static uint8_t essais = 0;
static uint32_t finBlocage = 0, debutConn = 0, dernierOrdre = 0;
static bool bloque = false;

struct Voie {
  bool panne;            // panne demandee
  bool sortie;           // etat reel du relais
  bool attente;          // panne programmee
  uint32_t debutAttente, dureeAttente;
  uint16_t tOn, tOff;    // intermittence en dixiemes de seconde, 0 = panne fixe
  uint32_t bascule;
};
static Voie voies[8];

static void ecrire(uint8_t i, bool actif) {
  voies[i].sortie = actif;
  digitalWrite(RELAIS[i], actif ? HIGH : LOW);
}

static void reparer(uint8_t i) {
  voies[i].panne = false; voies[i].attente = false;
  voies[i].tOn = voies[i].tOff = 0;
  ecrire(i, false);
}

static void poser(uint8_t i) {
  voies[i].panne = true; voies[i].attente = false;
  voies[i].bascule = millis();
  ecrire(i, true);
}

static void hmac(const String &cle, char usage, uint8_t *sortie) {
  uint8_t m[17];
  memcpy(m, alea, 16); m[16] = usage;
  mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                  (const uint8_t *)cle.c_str(), cle.length(), m, sizeof m, sortie);
}

static bool egal(const uint8_t *a, const uint8_t *b, size_t n) {
  uint8_t d = 0;
  while (n--) d |= *a++ ^ *b++;
  return d == 0;
}

static void nouvelAlea() {
  esp_fill_random(alea, sizeof alea);
  cAlea->setValue(alea, sizeof alea);
}

static void envoyerEtat() {
  uint8_t panne = 0, inter = 0, sortie = 0, attente = 0;
  if (autorise) {  // rien n'est visible sans le code
    for (uint8_t i = 0; i < 8; i++) {
      if (voies[i].panne) panne |= 1 << i;
      if (voies[i].tOn) inter |= 1 << i;
      if (voies[i].sortie) sortie |= 1 << i;
      if (voies[i].attente) attente |= 1 << i;
    }
  }
  int32_t reste = bloque ? (int32_t)(finBlocage - millis()) : 0;
  uint8_t e[8] = {1, (uint8_t)autorise, panne, inter, sortie, attente,
                  (uint8_t)(reste > 0 ? reste / 1000 + 1 : 0), (uint8_t)(autorise && code == CODE_DEPART)};
  cEtat->setValue(e, sizeof e);
  if (connecte) cEtat->notify();
}

static void traiter(const Message &m) {
  if (!connecte || m.conn != connId || m.len < 1) return;
  const uint8_t *d = m.data;

  if (d[0] == 'A') {  // code d'acces, jamais transmis en clair
    if (bloque || m.len != 33) { envoyerEtat(); return; }
    uint8_t h[32];
    hmac(code, 'A', h);
    if (egal(h, d + 1, 32)) { autorise = true; essais = 0; dernierOrdre = millis(); }
    else {
      autorise = false;
      if (++essais >= ESSAIS_MAX) { bloque = true; finBlocage = millis() + BLOCAGE_MS; essais = 0; }
    }
    if (!autorise) nouvelAlea();
    envoyerEtat();
    return;
  }
  if (!autorise) { envoyerEtat(); return; }
  dernierOrdre = millis();

  if (d[0] == 'X') {  // tout reparer : toujours permis
    for (uint8_t i = 0; i < 8; i++) reparer(i);
  } else if (d[0] == 'C' && m.len == 65) {  // changer le code
    uint8_t k[32], v[32]; char n[33];
    hmac(code, 'C', k);
    for (uint8_t i = 0; i < 32; i++) n[i] = d[1 + i] ^ k[i];
    n[32] = 0;
    String nouveau(n);
    hmac(nouveau, 'V', v);
    if (nouveau.length() >= 6 && nouveau != CODE_DEPART && egal(v, d + 33, 32)) {
      code = nouveau; prefs.putString("code", code);
      nouvelAlea();
    }
  } else if (d[0] == 'N' && m.len >= 2 && m.len <= 21) {  // nom du vehicule
    char n[21]; memcpy(n, d + 1, m.len - 1); n[m.len - 1] = 0;
    nom = n; prefs.putString("nom", nom);
    cNom->setValue(nom.c_str());
  } else if (code != CODE_DEPART && m.len >= 2 && d[1] < 8) {  // pannes : seulement avec un code personnel
    uint8_t i = d[1];
    if (d[0] == 'S' && m.len == 3) {  // poser ou enlever
      reparer(i);
      if (d[2]) poser(i);
    } else if (d[0] == 'T' && m.len == 4) {  // poser dans N secondes
      reparer(i);
      voies[i].attente = true; voies[i].debutAttente = millis();
      voies[i].dureeAttente = (uint32_t)(d[2] | d[3] << 8) * 1000;
    } else if (d[0] == 'I' && m.len == 6) {  // panne intermittente
      reparer(i);
      voies[i].tOn = max<uint16_t>(5, d[2] | d[3] << 8);
      voies[i].tOff = max<uint16_t>(5, d[4] | d[5] << 8);
      poser(i);
    }
  }
  envoyerEtat();
}

class EvtServeur : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &c) override {
    Message m = {}; m.type = 1; m.conn = c.getConnHandle(); xQueueSend(file, &m, 0);
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &c, int) override {
    Message m = {}; m.type = 2; m.conn = c.getConnHandle(); xQueueSend(file, &m, portMAX_DELAY);
  }
};
class EvtCmd : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &i) override {
    NimBLEAttValue v = c->getValue();
    if (v.size() == 0 || v.size() > sizeof(Message::data)) return;
    Message m = {}; m.type = 0; m.conn = i.getConnHandle(); m.len = v.size();
    memcpy(m.data, v.data(), v.size());
    xQueueSend(file, &m, 0);
  }
};

static void annoncer() {
  NimBLEAdvertising *a = NimBLEDevice::getAdvertising();
  a->stop();
  NimBLEAdvertisementData ad, rep;
  ad.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  ad.setCompleteServices(NimBLEUUID(UUID_SERVICE));
  rep.setName(nom.c_str());
  a->setAdvertisementData(ad);
  a->setScanResponseData(rep);
  a->start();
}

void setup() {
  for (uint8_t i = 0; i < 8; i++) { digitalWrite(RELAIS[i], LOW); pinMode(RELAIS[i], OUTPUT); digitalWrite(RELAIS[i], LOW); }
  pinMode(LED, OUTPUT); pinMode(BOUTON, INPUT_PULLUP);
  Serial.begin(115200);

  prefs.begin("pannes", false);
  nom = prefs.getString("nom", NOM_DEPART);
  code = prefs.getString("code", CODE_DEPART);

  file = xQueueCreate(12, sizeof(Message));
  NimBLEDevice::init(nom.c_str());
  NimBLEDevice::setMTU(185);
  serveur = NimBLEDevice::createServer();
  serveur->setCallbacks(new EvtServeur());
  serveur->advertiseOnDisconnect(false);
  NimBLEService *s = serveur->createService(UUID_SERVICE);
  cAlea = s->createCharacteristic(UUID_ALEA, NIMBLE_PROPERTY::READ);
  NimBLECharacteristic *cCmd = s->createCharacteristic(UUID_CMD, NIMBLE_PROPERTY::WRITE);
  cEtat = s->createCharacteristic(UUID_ETAT, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  cNom = s->createCharacteristic(UUID_NOM, NIMBLE_PROPERTY::READ);
  cCmd->setCallbacks(new EvtCmd());
  cNom->setValue(nom.c_str());
  nouvelAlea();
  envoyerEtat();
  serveur->start();
  annoncer();
  Serial.printf("Carte prete : %s\n", nom.c_str());
}

void loop() {
  Message m;
  while (xQueueReceive(file, &m, pdMS_TO_TICKS(10)) == pdTRUE) {
    if (m.type == 1) {
      connecte = true; autorise = false; connId = m.conn; debutConn = dernierOrdre = millis();
      envoyerEtat();
    } else if (m.type == 2) {
      if (m.conn == connId) {  // les pannes restent en place quand le telephone s'eloigne
        connecte = false; autorise = false; nouvelAlea(); envoyerEtat(); annoncer();
      }
    } else traiter(m);
  }

  uint32_t t = millis();
  bool change = false;
  for (uint8_t i = 0; i < 8; i++) {
    Voie &v = voies[i];
    if (v.attente && t - v.debutAttente >= v.dureeAttente) { poser(i); change = true; }
    if (v.panne && v.tOn) {
      uint32_t duree = (uint32_t)(v.sortie ? v.tOn : v.tOff) * 100;
      if (t - v.bascule >= duree) { ecrire(i, !v.sortie); v.bascule = t; change = true; }
    }
  }
  if (bloque && (int32_t)(t - finBlocage) >= 0) { bloque = false; change = true; }
  if (change) envoyerEtat();

  if (connecte && ((!autorise && t - debutConn > DELAI_CODE_MS) || (autorise && t - dernierOrdre > DELAI_INACTIF_MS))) {
    serveur->disconnect(connId);
    debutConn = dernierOrdre = t;
  }

  // Voyant : fixe si un formateur est connecte, sinon un eclat toutes les 2 s
  digitalWrite(LED, autorise ? HIGH : (t % 2000 < 60 ? HIGH : LOW));

  // Bouton IO0 maintenu 8 s : retour au nom et au code de depart
  static uint32_t appui = 0;
  if (digitalRead(BOUTON) == LOW) {
    if (!appui) appui = t ? t : 1;
    else if (t - appui > 8000) {
      for (uint8_t i = 0; i < 8; i++) reparer(i);
      prefs.clear(); delay(200); ESP.restart();
    }
  } else appui = 0;
}
