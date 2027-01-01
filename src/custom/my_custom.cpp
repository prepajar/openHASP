// =====================================================================
// my_custom.cpp - Code personnalisé du panneau ZX3D95CE01S-TR-4848
// (Panlee), intégré dans openHASP via son mécanisme officiel de code
// personnalisé (HASP_USE_CUSTOM).
//
// HISTORIQUE DU PROJET (pour mémoire) :
// Ce fichier contenait auparavant un pont Modbus RTU vers la carte de
// contrôle Daikin EKRTCTRL2 (bornier "+A B-", GPIO4/GPIO5 via la puce
// RS485 SP3485). Après un long diagnostic (voir historique Git de ce
// fichier), la comm avec cette carte a été abandonnée : le bus "-AB+" est
// un protocole propriétaire Daikin non documenté (confirmé par le manuel
// officiel), et même une fois cette conclusion posée, aucun signal
// électrique n'a jamais pu être confirmé en sortie du panneau malgré
// plusieurs hypothèses de GPIO testées. Le projet est passé à un pilotage
// DIY des actionneurs (moteur ventilateur + moteur pas à pas) par un ESP
// secondaire, indépendant du panneau, d'abord relié par CAN (TWAI) puis
// par ESP-NOW (v35, le CAN ayant lui aussi été abandonné après plusieurs
// semaines de diagnostic infructueux malgré 2 remplacements de
// transceiver SN65HVD230).
//
// v37 - RETRAIT DU CAPTEUR SHT20 INTERNE (décision explicite de
// l'utilisatrice) : ce fichier lisait depuis le début du projet un capteur
// SHT20 (I2C, adresse 0x40) partageant le bus du contrôleur tactile
// FT6336U (SDA=GPIO15, SCL=GPIO6), avec le câblage/protocole du firmware
// de démo du fabricant (TR/main/sht20_bee.c). Ce capteur s'est révélé
// inexploitable sur la durée : il est sur le même PCB que le
// rétroéclairage/ESP32/WiFi et dérive par auto-échauffement bien au-delà
// de ce qui est acceptable pour une régulation (observé en pratique :
// 19.5°C au démarrage jusqu'à 30°C+ après plusieurs minutes d'écran
// allumé, cf ESPlogs 9/10/11 et confirmation terrain ultérieure - la
// dérive suit visiblement l'état veille/éveil de l'écran). Tout le driver
// SHT20 (sondage I2C, machine à états non bloquante, CRC, filtres
// anti-saut) a été retiré. La température/humidité ambiante affichée ici
// vient maintenant EXCLUSIVEMENT de la sonde déportée (ESP8266 D1 mini +
// SHT31, voir struct EspNowAmbiance plus bas) - capteur physiquement isolé
// du rétroéclairage, conçu dès le départ pour remplacer le SHT20 sur ce
// rôle précis.
// =====================================================================

#include "my_custom.h"
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <ArduinoJson.h>
#include <string.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>

// =====================================================================
// v18 - REPÈRE DE VERSION AU BOOT
// Ajouté suite à une ambiguïté réelle (ESPlogs 30) : le comportement observé
// (rebonds jusqu'à 1892ms encore filtrés) correspondait au seuil ~2000ms
// (v12/v15) alors que l'utilisatrice pensait avoir flashé la v17 (300ms +
// filet de rafale). Sans repère explicite dans les logs, impossible de
// trancher avec certitude entre "mauvaise version flashée" et "bug v17".
// Cette ligne, imprimée en tout premier dans custom_setup(), élimine ce
// doute pour tous les tests futurs : le firmware réellement actif s'annonce
// lui-même dès le boot, indépendamment de ce qu'on CROIT avoir flashé.
static const char* FIRMWARE_VERSION =
    "v43-skin-live2 - Apprentissage volet a la demande";

// V1.9 : sortie du test graphique. La commande réelle est autorisée
// seulement après un appui volontaire sur Marche. Aucun envoi au boot.
// La ventilation Auto n'est pas encore implémentée et reste indisponible.
// Protocole secondaire v43 inchangé : 13 octets, modes volet 0/1/2.
// --- Consigne utilisateur (stockée en NVS pour survivre à un reboot) ---
static Preferences prefs;
static float g_consigne = 20.0f;
static const float CONSIGNE_MIN = 5.0f;
static const float CONSIGNE_MAX = 30.0f;
static const float CONSIGNE_STEP = 0.5f;

// --- Réglages vitesse ventilo / position volet (page 3 de pages.jsonl) ---
// "Auto" = calculé automatiquement (pour l'instant simulation - deviendra une
// vraie régulation une fois l'ESP32 secondaire/CAN câblé) ; "Manuel"/"Fixe"/
// "Swing" = valeur imposée par l'utilisateur via les sélecteurs de la page 3.
// Stockés en NVS comme la consigne, pour survivre à un reboot.
static bool    g_vitesse_manuelle_active = true; // false=Auto, true=Manuel
static float   g_vitesse_manuelle        = 5.0f; // % choisi en mode Manuel
static const float VITESSE_MANUELLE_STEP = 5.0f;
static const float VITESSE_MANUELLE_MIN  = 5.0f; // Minimum du curseur UI, pas du PWM physique.
static const float VITESSE_MANUELLE_MAX  = 100.0f;

// Prise de commande explicite à chaque démarrage (état non persistant).
static bool g_skin_on = false;
static bool g_control_armed = false;
static uint32_t g_control_armed_ms = 0;

// % demandé au secondaire, pas la vitesse réelle ni son duty PWM.
static uint8_t commande_vitesse_ventilateur() {
    if (!g_control_armed || !g_skin_on || !g_vitesse_manuelle_active) return 0;
    if (!isfinite(g_vitesse_manuelle) ||
        g_vitesse_manuelle < VITESSE_MANUELLE_MIN ||
        g_vitesse_manuelle > VITESSE_MANUELLE_MAX) return 0;
    return (uint8_t)lroundf(g_vitesse_manuelle);
}

enum VoletMode : uint8_t { VOLET_AUTO = 0, VOLET_FIXE = 1, VOLET_SWING = 2 };
static uint8_t g_volet_mode = VOLET_FIXE;

// v42 - Position choisie en mode "Fixe" (1, 2 ou 3 - voir le nouveau
// sélecteur p3b10 dans custom_state_subtopic() plus bas). Les 3 positions
// correspondent à des cibles d'angle AS5600 fixes côté secondaire
// (comptes depuis la butée fermée, réglables sans reflash via la page web
// de l'ESP32 secondaire). N'a aucun effet tant que g_volet_mode != VOLET_FIXE.
static uint8_t g_volet_fixe_position = 1;

// =====================================================================
// v34 - LIAISON ESP-NOW PANLEE <-> ESP32 SECONDAIRE (remplace le CAN, cf
// mémoire du projet : le CAN est abandonné le 15/09 après plusieurs
// semaines de diagnostic infructueux malgré 2 remplacements de
// transceiver SN65HVD230).
//
// ÉTAPE 1 (cette version) : établir et VÉRIFIER le lien radio lui-même
// avec un simple battement de coeur bidirectionnel, avant d'y accrocher
// la vraie logique de pilotage du volet (homing, oscillation). Même
// méthodologie que celle suivie tout du long sur le CAN (heartbeat 0x100/
// 0x200 avant toute logique métier) - un seul changement vérifié à la
// fois.
//
// CHOIX DE CONCEPTION : les 2 Panlee (chambre 1 et 2) partagent EXACTEMENT
// le même firmware compilé. Plutôt que de coder en dur l'adresse MAC du
// secondaire (ce qui obligerait à maintenir 2 builds différents et
// recrée le risque d'erreur de flash déjà rencontré sur ce projet - cf
// ESPlogs63, mauvaise version flashée par erreur), ce Panlee détecte sa
// propre adresse MAC au boot et choisit automatiquement le bon secondaire
// dans PEER_TABLE ci-dessous.
//
// DONNÉE TRANSMISE : g_volet_mode (0=Auto, 1=Fixe, 2=Swing), déjà piloté
// depuis la page 3 du skin (sélecteur "Auto/Fixe/Swing", voir
// custom_state_subtopic() plus bas) - pas besoin d'un bouton marche/arrêt
// séparé, ce sélecteur existant suffit pour piloter le comportement du
// volet côté secondaire.
// =====================================================================

// Table de correspondance Panlee <-> ESP32 secondaire, une entrée par
// chambre. Adresses relevées le 15/09 (logs ESPHome + v33 de ce fichier).
struct EspNowPeerMapping {
    const char* panlee_mac;
    const char* secondaire_mac;
    const char* sonde_mac;   // v38 : MAC du D1 mini (sonde ambiance), "" si pas encore installee dans cette chambre
    const char* nom_chambre;
};
static const EspNowPeerMapping ESPNOW_PEER_TABLE[] = {
    { "A4:CB:8F:DC:52:48", "E0:8C:FE:07:04:B0", "84:0D:8E:A7:DA:BE", "chambre 1" },
    { "A4:CB:8F:DC:4E:BC", "E0:8C:FE:07:EA:7C", "", "chambre 2" },
};

// Message Panlee -> ESP32 secondaire, envoyé toutes les 2s (même cadence
// que l'ancien heartbeat CAN).
struct __attribute__((packed)) EspNowCommande {
    uint8_t  version;      // = 1 (permet de detecter un desaccord de format)
    uint8_t  type;         // 0 = commande/heartbeat
    uint8_t  volet_mode;   // copie de g_volet_mode : 0=Auto,1=Fixe,2=Swing
    float    consigne;     // consigne de temperature (pas encore utilisee cote secondaire, prevu pour le pilotage ventilateur)
    uint32_t compteur;     // sequence incrementale, permet au secondaire de detecter les paquets perdus
    uint8_t  position_fixe;// v42 : position choisie en mode Fixe (1, 2 ou 3) - ignoree par le secondaire si volet_mode != Fixe. AJOUTE EN FIN DE STRUCT (paquet passe de 11 a 12 octets) : le secondaire doit etre mis a jour en meme temps (verification stricte de la taille du paquet).
    uint8_t  vitesse_ventilateur; // v43 : g_vitesse_manuelle (0-100%), copiee telle quelle quel que soit l'etat du selecteur Auto/Manuel (p3b3) - il n'existe pas encore de vraie regulation Auto cote reel, seule la simulation d'affichage distinguait les deux. Cote secondaire, pilote directement "Ventilateur consigne (%)" (voir esp32_secondaire_espnow_chambre1.yaml, number ventilateur_consigne_pourcent). AJOUTE EN FIN DE STRUCT (paquet passe de 12 a 13 octets) : le secondaire doit etre mis a jour en meme temps (verification stricte de la taille du paquet).
};

// Message ESP32 secondaire -> Panlee (v34 : juste un accuse de reception
// pour prouver le lien ; le vrai etat du volet viendra a l'etape 2).
static_assert(sizeof(EspNowCommande) == 13, "Protocole secondaire v43 : commande de 13 octets");
static_assert(sizeof(float) == 4 && sizeof(uint32_t) == 4, "Format ESP-NOW attendu");

struct __attribute__((packed)) EspNowEtat {
    uint8_t  version;          // = 1
    uint8_t  type;             // 1 = etat
    uint32_t dernier_compteur; // dernier compteur de commande recu, pour verifier qu'aucun paquet n'est perdu
};

// Message ESP8266 D1 mini (sonde ambiance SHT31, deportee) -> Panlee et ->
// ESP32 secondaire, envoye toutes les 30s (v36, voir memoire du projet :
// capteur interne SHT20 sujet a un auto-echauffement de l'enceinte, cette
// sonde deportee sert de reference fiable pour une future regulation).
// Struct independante des deux precedentes (nouveau noeud ESP-NOW, pas un
// remplacement de EspNowCommande/EspNowEtat).
struct __attribute__((packed)) EspNowAmbiance {
    uint8_t  version;    // = 1
    uint8_t  type;       // 2 = ambiance (sonde D1 mini / SHT31)
    float    temperature;
    float    humidite;
    uint32_t compteur;   // sequence incrementale cote D1 mini
};

static float    g_ambiance_temperature     = NAN;
static float    g_ambiance_humidite        = NAN;
static uint32_t g_ambiance_dernier_recv_ms = 0;

static bool     g_espnow_ready = false;
static uint8_t  g_espnow_peer_mac[6] = {0};
static uint8_t  g_espnow_sonde_mac[6] = {0};   // v38 : D1 mini (sonde ambiance), si present dans la table
static bool     g_espnow_sonde_enregistree = false;
static char     g_espnow_chambre[16] = "?";
static uint32_t g_espnow_compteur_tx = 0;
static uint32_t g_espnow_next_send_ms = 0;
static uint32_t g_espnow_dernier_recv_ms = 0;
static uint32_t g_espnow_dernier_ack_compteur = 0;

// Extension independante de la commande v43 (toujours 13 octets).
// Requete type=3 (6 octets) : version/type/jeton uint32.
// Retour type=4 (7 octets) : version/type/jeton uint32/etat.
// Etats radio 1=en cours, 2=termine, 3=refuse, 4=echec.
enum LearnState : uint8_t { LEARN_IDLE=0, LEARN_PENDING, LEARN_RUNNING,
    LEARN_DONE, LEARN_REFUSED, LEARN_FAILED, LEARN_UNKNOWN };
static volatile uint8_t g_learn_state = LEARN_IDLE;
static volatile uint32_t g_learn_token = 0;
static uint32_t g_learn_started_ms = 0;
static bool learn_busy() {
    return g_learn_state == LEARN_PENDING || g_learn_state == LEARN_RUNNING;
}

static bool espnow_mac_str_to_bytes(const char* str, uint8_t* out) {
    unsigned int b[6];
    if (sscanf(str, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)b[i];
    return true;
}

// v36 - DISPATCH PARTAGE PAR TYPE DE PAQUET (ajout de la sonde ambiance
// deportee D1 mini/SHT31, voir memoire du projet). Toute la logique de
// traitement d'un paquet recu est maintenant ICI, independamment de la
// signature du callback ESP-NOW (qui ne fait plus que deballer
// data/len et appeler cette fonction) - cf les deux variantes
// espnow_on_data_recv() juste apres, qui gerent uniquement la difference
// de signature selon la version du coeur Arduino-ESP32 (voir commentaire
// v34 plus bas).
//
// type==1 (etat/accuse du secondaire) : comportement RIGOUREUSEMENT
// IDENTIQUE a avant (aucune logique changee, juste deplacee telle quelle).
// type==2 (sonde ambiance D1 mini/SHT31) : NOUVEAU, independant du reste -
// stocke juste les valeurs recues, ne touche a aucun affichage ici (regle
// critique v7/ESPlogs 13 : jamais de dispatch_text_line()/
// update_dashboard_labels() en dehors de custom_every_5seconds() ou d'un
// handler d'evenement discret - cette fonction est appelee depuis le
// callback ESP-NOW, donc hors contexte autorise pour l'affichage).
static void espnow_handle_packet(const uint8_t* data, int len) {
    if (len < 2) {
        Serial.printf("[ESPNOW] Paquet recu trop court (%d octets) - ignore\n", len);
        return;
    }
    uint8_t version = data[0];
    uint8_t type    = data[1];
    if (version != 1) {
        Serial.printf("[ESPNOW] Paquet recu avec version inattendue (%u) - ignore\n", (unsigned)version);
        return;
    }

    if (type == 1) {
        if (len != (int)sizeof(EspNowEtat)) {
            Serial.printf("[ESPNOW] Paquet type=1 de taille inattendue (%d octets, attendu %d) - ignore\n",
                          len, (int)sizeof(EspNowEtat));
            return;
        }
        EspNowEtat msg;
        memcpy(&msg, data, sizeof(msg));
        g_espnow_dernier_recv_ms = millis();
        g_espnow_dernier_ack_compteur = msg.dernier_compteur;
        Serial.printf("[ESPNOW] >>> Etat recu du secondaire (%s) : dernier compteur accuse = %u <<<\n",
                      g_espnow_chambre, (unsigned)msg.dernier_compteur);

    } else if (type == 4) {
        if (len != 7) return;
        uint32_t token;
        memcpy(&token, data+2, sizeof(token));
        if (token == 0 || token != g_learn_token || data[6] < 1 || data[6] > 4) return;
        const uint8_t etat = (uint8_t)(data[6] + 1);
        // Ignore un ancien retour 'en cours' arrive apres un resultat definitif.
        if (g_learn_state == LEARN_DONE || g_learn_state == LEARN_REFUSED || g_learn_state == LEARN_FAILED) return;
        g_learn_state = etat;
        Serial.printf("[ESPNOW] Apprentissage volet : jeton=%lu etat=%u\n",
                      (unsigned long)token, (unsigned)data[6]);

    } else if (type == 2) {
        if (len != (int)sizeof(EspNowAmbiance)) {
            Serial.printf("[ESPNOW] Paquet type=2 de taille inattendue (%d octets, attendu %d) - ignore\n",
                          len, (int)sizeof(EspNowAmbiance));
            return;
        }
        EspNowAmbiance msg;
        memcpy(&msg, data, sizeof(msg));
        g_ambiance_temperature     = msg.temperature;
        g_ambiance_humidite        = msg.humidite;
        g_ambiance_dernier_recv_ms = millis();
        Serial.printf("[ESPNOW] >>> Sonde ambiance (D1 mini/SHT31) recue : temperature=%.1f humidite=%.1f compteur=%u <<<\n",
                      msg.temperature, msg.humidite, (unsigned)msg.compteur);

    } else {
        Serial.printf("[ESPNOW] Paquet recu avec type inconnu (%u) - ignore\n", (unsigned)type);
    }
}

// v34 fix (build GitHub Actions casse sur toute la matrice de boards) :
// la signature du callback esp_now_register_recv_cb() a change entre les
// versions du coeur Arduino-ESP32 - ancien (<= core 2.x / ESP-IDF 4.4,
// c'est le cas ici : platform-espressif32 2023.10.03 utilise par le fork
// openHASP) = (const uint8_t *mac, const uint8_t *data, int len) ; recent
// (core 3.x / ESP-IDF 5.x) = (const esp_now_recv_info_t *info, ...).
// Selection automatique via ESP_IDF_VERSION_MAJOR pour rester compatible
// si le fork change un jour de version de plateforme.
//
// v36 : les deux variantes ne font plus que deballer data/len selon leur
// signature respective, et delegeur tout le traitement a
// espnow_handle_packet() ci-dessus (partagee entre les deux).
//
// v39 - FILTRAGE PAR ADRESSE MAC DE L'EXPEDITEUR : jusqu'ici l'adresse MAC
// fournie par le callback etait entierement ignoree ((void)info;/
// (void)mac_addr;) - n'importe quel appareil ESP-NOW a portee envoyant un
// paquet au bon format (version=1, type connu) aurait ete accepte, quelle
// que soit sa provenance reelle. Avec 2 chambres identiques sur le meme
// reseau, ce n'etait pas sans risque. espnow_rx_filtre() recupere
// maintenant la vraie adresse MAC de l'expediteur (avant, elle etait
// juste jetee) et ne transmet a espnow_handle_packet() que :
//   - un paquet type=2 (ambiance) si son expediteur correspond exactement
//     a la sonde (D1 mini) enregistree pour cette chambre ;
//   - un paquet type=1 (etat secondaire) si son expediteur correspond
//     exactement au secondaire enregistre pour cette chambre.
// Les autres types (ex: 0, non utilise en reception) passent tels quels a
// espnow_handle_packet(), qui les logue deja comme "type inconnu".
static void espnow_mac_vers_texte(const uint8_t* mac, char* out, size_t out_len) {
    snprintf(out, out_len, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void espnow_rx_filtre(const uint8_t* mac, const uint8_t* data, int len) {
    char mac_txt[18];
    espnow_mac_vers_texte(mac, mac_txt, sizeof(mac_txt));

    uint8_t type = (len >= 2) ? data[1] : 0xFF;

    if (type == 2) {
        if (!g_espnow_sonde_enregistree || memcmp(mac, g_espnow_sonde_mac, 6) != 0) {
            Serial.printf("[ESPNOW] Paquet type=2 recu de %s, rejete (ne correspond pas a la sonde enregistree pour cette chambre)\n",
                          mac_txt);
            return;
        }
    } else if (type == 1 || type == 4) {
        if (memcmp(mac, g_espnow_peer_mac, 6) != 0) {
            Serial.printf("[ESPNOW] Paquet type=1 recu de %s, rejete (ne correspond pas au secondaire enregistre pour cette chambre)\n",
                          mac_txt);
            return;
        }
    }

    espnow_handle_packet(data, len);
}

#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
static void espnow_on_data_recv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    espnow_rx_filtre(info->src_addr, data, len);
}
#else
// Ancienne signature (confirmee par l'erreur de compilation GitHub Actions
// du 15/09 : platform-espressif32 2023.10.03, esp_now_recv_cb_t attend
// (const uint8_t*, const uint8_t*, int), pas de esp_now_recv_info_t).
static void espnow_on_data_recv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    espnow_rx_filtre(mac_addr, data, len);
}
#endif

static void espnow_setup() {
    String my_mac = WiFi.macAddress();
    Serial.printf("[ESPNOW] Recherche de la chambre correspondant a l'adresse MAC de ce Panlee (%s)\n",
                  my_mac.c_str());

    bool found = false;
    const char* secondaire_mac_str = "";
    const char* sonde_mac_str = "";
    for (const auto& p : ESPNOW_PEER_TABLE) {
        if (my_mac.equalsIgnoreCase(p.panlee_mac)) {
            espnow_mac_str_to_bytes(p.secondaire_mac, g_espnow_peer_mac);
            strncpy(g_espnow_chambre, p.nom_chambre, sizeof(g_espnow_chambre) - 1);
            secondaire_mac_str = p.secondaire_mac;
            sonde_mac_str = p.sonde_mac;
            found = true;
            break;
        }
    }
    if (!found) {
        Serial.println(F("[ESPNOW] ERREUR : adresse MAC de ce Panlee absente de ESPNOW_PEER_TABLE ! Verifier la table (nouveau panneau ? adresse mal recopiee ?)"));
        return;
    }
    Serial.printf("[ESPNOW] Chambre identifiee : %s, peer secondaire = %s\n",
                  g_espnow_chambre, secondaire_mac_str);

    // Necessaire pour activer le radio WiFi/ESP-NOW ; n'interrompt pas une
    // eventuelle connexion WiFi deja etablie par openHASP (STA reste STA).
    WiFi.mode(WIFI_STA);

    esp_err_t err = esp_now_init();
    if (err != ESP_OK) {
        Serial.printf("[ESPNOW] Echec esp_now_init() : %d\n", (int)err);
        return;
    }
    err = esp_now_register_recv_cb(espnow_on_data_recv);
    if (err != ESP_OK) {
        // v39 : esp_now_deinit() avant de sortir - espnow_setup() peut
        // desormais etre rappelee (retry depuis custom_every_second()), il
        // faut donc repartir d'un etat propre plutot que de laisser ESP-NOW
        // a moitie initialise (un futur esp_now_init() echouerait sinon).
        Serial.printf("[ESPNOW] Echec esp_now_register_recv_cb() : %d\n", (int)err);
        esp_now_deinit();
        return;
    }

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, g_espnow_peer_mac, 6);
    peer.channel = 0;           // 0 = suivre le canal WiFi courant de ce Panlee
    peer.encrypt = false;       // pas de chiffrement pour ce premier test (a revoir plus tard si besoin)
    peer.ifidx   = WIFI_IF_STA; // v39 : interface explicite (evite toute ambiguite STA/AP)
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK) {
        Serial.printf("[ESPNOW] Echec esp_now_add_peer() : %d\n", (int)err);
        esp_now_deinit();  // v39 : idem, pour permettre une nouvelle tentative propre
        return;
    }

    // v38 - le D1 mini (sonde ambiance) n'etait jusqu'ici connu de PERSONNE
    // cote Panlee (aucune entree dans sa table) : seule la reception brute
    // marchait (esp_now_register_recv_cb() accepte tout paquet quel que
    // soit l'expediteur), mais sans peer enregistre ici, l'accuse de
    // reception bas niveau attendu par le D1 mini pour valider son envoi
    // pouvait echouer ("erreur transmission" cote D1 mini). On l'enregistre
    // donc explicitement, comme pour le secondaire - uniquement si la table
    // fournit une adresse non vide pour cette chambre (chambre 2 n'a pas
    // encore de D1 mini installe).
    if (sonde_mac_str != nullptr && sonde_mac_str[0] != '\0') {
        if (espnow_mac_str_to_bytes(sonde_mac_str, g_espnow_sonde_mac)) {
            esp_now_peer_info_t peer_sonde = {};
            memcpy(peer_sonde.peer_addr, g_espnow_sonde_mac, 6);
            peer_sonde.channel = 0;
            peer_sonde.encrypt = false;
            peer_sonde.ifidx   = WIFI_IF_STA;  // v39 : idem peer secondaire
            err = esp_now_add_peer(&peer_sonde);
            if (err == ESP_OK) {
                g_espnow_sonde_enregistree = true;
                Serial.printf("[ESPNOW] Sonde ambiance (D1 mini) enregistree comme peer : %s\n", sonde_mac_str);
            } else {
                Serial.printf("[ESPNOW] Echec esp_now_add_peer() pour la sonde ambiance : %d\n", (int)err);
            }
        } else {
            Serial.printf("[ESPNOW] Adresse MAC de sonde invalide dans la table : %s\n", sonde_mac_str);
        }
    } else {
        Serial.println(F("[ESPNOW] Pas de sonde ambiance (D1 mini) configuree pour cette chambre."));
    }

    g_espnow_ready = true;
    g_espnow_next_send_ms = millis() + 2000;
    Serial.printf("[ESPNOW] Pret (%s). En attente de Marche\n", g_espnow_chambre);
}

static void espnow_send_commande() {
    if (!g_espnow_ready || !g_control_armed || WiFi.status() != WL_CONNECTED) return;

    EspNowCommande msg = {};
    msg.version       = 1;
    msg.type          = 0;
    // Le secondaire ne connaît pas de mode arrêt volet. Sur OFF, demander
    // la dernière position fixe mémorisée : cela sort du Swing, mais peut
    // encore déplacer le volet. Pas de mode hors protocole ni de fermeture forcée.
    msg.volet_mode    = g_skin_on && g_volet_mode <= VOLET_SWING ? g_volet_mode : (uint8_t)VOLET_FIXE;
    msg.consigne      = g_consigne;
    msg.compteur      = ++g_espnow_compteur_tx;
    msg.position_fixe = (g_volet_fixe_position >= 1 && g_volet_fixe_position <= 3) ? g_volet_fixe_position : 1;
    msg.vitesse_ventilateur = commande_vitesse_ventilateur();

    esp_err_t err = esp_now_send(g_espnow_peer_mac, (const uint8_t*)&msg, sizeof(msg));
    if (err != ESP_OK) {
        Serial.printf("[ESPNOW] Echec esp_now_send() : %d\n", (int)err);
    } else {
        Serial.printf("[ESPNOW] TX commande : volet_mode=%u consigne=%.1f compteur=%lu position_fixe=%u vitesse_ventilateur=%u\n",
                      (unsigned)msg.volet_mode, msg.consigne, (unsigned long)msg.compteur,
                      (unsigned)msg.position_fixe, (unsigned)msg.vitesse_ventilateur);
    }
}


// Non bloquante, appelee depuis custom_loop() a chaque iteration - suit la
// meme regle que l'ancien can_tick() (retire en v35) : Serial.print()
// uniquement, jamais de mise a jour d'affichage ici (regle heritee de la
// v7, voir custom_loop() plus bas).
static void espnow_tick() {
    if (!g_espnow_ready) return;
    uint32_t now = millis();
    if ((g_learn_state == LEARN_PENDING && now - g_learn_started_ms > 12000UL) ||
        (g_learn_state == LEARN_RUNNING && now - g_learn_started_ms > 170000UL)) {
        g_learn_state = LEARN_UNKNOWN;
        Serial.println(F("[ESPNOW] Apprentissage : pas de resultat confirme"));
    }

    if ((int32_t)(now - g_espnow_next_send_ms) >= 0) {
        espnow_send_commande();
        g_espnow_next_send_ms = now + 2000;
    }

    // Signal simple d'absence de lien : pas d'accuse recu depuis >10s alors
    // qu'on a deja recu au moins un paquet une fois.
    static bool alerte_deja_loggee = false;
    if (g_control_armed &&
        (g_espnow_dernier_recv_ms == 0 ? (now - g_control_armed_ms) > 10000UL :
                                        (now - g_espnow_dernier_recv_ms) > 10000UL)) {
        if (!alerte_deja_loggee) {
            Serial.println(F("[ESPNOW] ALERTE : aucun accuse du secondaire depuis >10s - lien probablement coupe"));
            alerte_deja_loggee = true;
        }
    } else {
        alerte_deja_loggee = false;
    }
}

// =====================================================================
// Mise à jour des labels du dashboard (pages.jsonl)
// Utilise dispatch_text_line(), le point d'entrée officiel openHASP pour
// injecter une commande "pXbY.attribut=valeur" depuis du code custom -
// exactement comme si la commande arrivait par MQTT, mais 100% locale.
// =====================================================================
// --- Interface SKIN V1.8 / pilotage V1.9 (page 1 et deux overlays) ---
static bool g_skin_sync = false;
static bool g_skin_arc_drag = false;
static bool g_skin_slider_drag = false;
static uint8_t g_skin_panel = 0; // 0=fermé, 1=ventilation, 2=volet
static bool g_skin_cooling = false;
static float g_skin_outdoor = 8.0f; // donnée de démonstration
static float g_skin_consigne_saved = 19.0f;
static float g_skin_speed_saved = 5.0f;

static void skin_cmd(const char* fmt, ...) {
    char buf[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    const bool prev = g_skin_sync;
    g_skin_sync = true;
    dispatch_text_line(buf, TAG_CUSTOM);
    g_skin_sync = prev;
}

static void skin_learn_status() {
    const char* message = "Appuyer sur Lancer pour confirmer.";
    const bool ready = g_control_armed && !g_skin_on && g_espnow_ready &&
        WiFi.status() == WL_CONNECTED && g_espnow_dernier_recv_ms != 0 &&
        (millis() - g_espnow_dernier_recv_ms) < 6500UL;
    switch (g_learn_state) {
        case LEARN_PENDING: message = "Attente de confirmation..."; break;
        case LEARN_RUNNING: message = "Réapprentissage en cours..."; break;
        case LEARN_DONE: message = "Réapprentissage terminé."; break;
        case LEARN_REFUSED: message = "Refusé : vérifier arrêt et volet immobile."; break;
        case LEARN_FAILED: message = "Échec : vérifier le volet et les logs."; break;
        case LEARN_UNKNOWN: message = "Pas de réponse confirmée. Voir les logs."; break;
        default: if (!ready) message = "Mettre en OFF et attendre la liaison."; break;
    }
    skin_cmd("p4b3.text=%s", message);
    skin_cmd("p4b4.enabled=%d", ready && !learn_busy() ? 1 : 0);
}

static void skin_learn_request() {
    if (learn_busy() || !g_control_armed || g_skin_on || !g_espnow_ready ||
        WiFi.status() != WL_CONNECTED || g_espnow_dernier_recv_ms == 0 ||
        millis() - g_espnow_dernier_recv_ms >= 6500UL) {
        skin_learn_status();
        return;
    }
    // Jeton aleatoire non nul : protege contre les anciens retours apres reboot.
    uint32_t token = esp_random();
    if (token == 0) token = 1;
    g_learn_token = token;
    g_learn_started_ms = millis();
    g_learn_state = LEARN_PENDING;
    uint8_t paquet[6] = {1,3,0,0,0,0};
    memcpy(paquet+2, &token, sizeof(token));
    // Une seule demande explicite, jamais reemission automatique d'un ordre
    // de mouvement. Les retours d'etat sont reiteres sur le heartbeat normal.
    esp_err_t err = esp_now_send(g_espnow_peer_mac, paquet, sizeof(paquet));
    if (err != ESP_OK) g_learn_state = LEARN_UNKNOWN;
    skin_learn_status();
}

static void skin_button(uint8_t id, bool active) {
    skin_cmd("p1b%u.bg_color=%s", (unsigned)id, active ? "#EEB348" : "#34485B");
    skin_cmd("p1b%u.text_color=%s", (unsigned)id, active ? "#172433" : "#F2F5FB");
}

static void skin_update_setpoint() {
    skin_cmd("p1b5.text=%.1f°", g_consigne);
}

static void skin_update_fan_value() {
    unsigned speed = commande_vitesse_ventilateur();
    if (!g_control_armed) {
        skin_cmd("p1b9.text=-- %%");
        skin_cmd("p1b22.text=Commande inactive");
        skin_cmd("p1b69.text=-- %%");
    } else if (!g_skin_on) {
        skin_cmd("p1b9.text=OFF");
        skin_cmd("p1b22.text=Arrêt demandé");
        skin_cmd("p1b69.text=0 %%");
    } else {
        skin_cmd("p1b9.text=%u %%", speed);
        skin_cmd("p1b22.text=Manuel");
        skin_cmd("p1b69.text=%u %%", speed);
    }
}

static void skin_update_widgets(bool sync_values) {
    skin_update_fan_value();
    // Auto ventilateur est réservé à la future régulation avec mode PAC fiable.
    skin_button(65, false);
    skin_cmd("p1b65.text=Auto (à venir)");
    skin_cmd("p1b65.enabled=0");
    skin_button(66, true);
    skin_cmd("p1b67.text=Consigne de ventilation");
    skin_cmd("p1b70.enabled=%d", g_skin_on && g_vitesse_manuelle_active ? 1 : 0);
    if (sync_values && !g_skin_slider_drag)
        skin_cmd("p1b70.val=%d", (int)lroundf(g_vitesse_manuelle / 5.0f));
    const uint8_t mode_affiche = g_skin_on ? g_volet_mode : (uint8_t)VOLET_FIXE;
    skin_button(85, mode_affiche == VOLET_AUTO);
    skin_button(86, mode_affiche == VOLET_FIXE);
    skin_button(87, mode_affiche == VOLET_SWING);
    for (uint8_t id = 85; id <= 87; ++id) skin_cmd("p1b%u.enabled=%d", (unsigned)id, g_skin_on ? 1 : 0);
    if (!g_control_armed) {
        skin_cmd("p1b11.text=--");
        skin_cmd("p1b25.text=Commande inactive");
    } else if (!g_skin_on) {
        skin_cmd("p1b11.text=Fermeture");
        skin_cmd("p1b25.text=Arrêt demandé");
    }
    if (mode_affiche == VOLET_FIXE) {
        if (g_skin_on) skin_cmd("p1b11.text=Position %u", (unsigned)g_volet_fixe_position);
        if (g_skin_on) skin_cmd("p1b25.text=Fixe");
        skin_cmd("p1b90.text=0%u", (unsigned)g_volet_fixe_position);
        skin_cmd("p1b91.text=Position");
        skin_cmd("p1b89.src=L:/volet%u.png", (unsigned)g_volet_fixe_position);
    } else {
        if (g_skin_on) {
            skin_cmd("p1b11.text=%s", mode_affiche == VOLET_AUTO ? "Auto" : "Swing");
            skin_cmd("p1b25.text=Diffusion");
        }
        skin_cmd("p1b90.text=%s", mode_affiche == VOLET_AUTO ? "AUTO" : "SWING");
        skin_cmd("p1b91.text=%s", mode_affiche == VOLET_AUTO ? "Automatique" : "Balayage");
        skin_cmd("p1b89.src=L:/volet2.png"); // illustration symbolique, pas une mesure
    }
    if (!g_control_armed) {
        skin_cmd("p1b90.text=--");
        skin_cmd("p1b91.text=Non commandé");
    }
    for (uint8_t i=0; i<3; ++i) {
        skin_button(92+i, mode_affiche == VOLET_FIXE && g_volet_fixe_position == i+1);
        // Masqués hors Fixe, comme dans l'ancienne interface.
        skin_cmd("p1b%u.hidden=%d", (unsigned)(92+i), mode_affiche == VOLET_FIXE ? 0 : 1);
        skin_cmd("p1b%u.enabled=%d", (unsigned)(92+i), g_skin_on ? 1 : 0);
    }
}

static void skin_panel(uint8_t panel) {
    g_skin_panel = panel;
    g_skin_arc_drag = false;
    g_skin_slider_drag = false;
    skin_cmd("p1b60.hidden=%d", panel == 1 ? 0 : 1);
    skin_cmd("p1b80.hidden=%d", panel == 2 ? 0 : 1);
    skin_update_widgets(true);
}

static void update_dashboard_labels() {
    if (g_ambiance_dernier_recv_ms != 0 && (millis() - g_ambiance_dernier_recv_ms) < 300000UL
        && isfinite(g_ambiance_temperature) && isfinite(g_ambiance_humidite)) {
        skin_cmd("p1b3.text=%.1f °C", g_ambiance_temperature);
        skin_cmd("p1b2.text=%.0f %%", g_ambiance_humidite);
    } else {
        skin_cmd("p1b3.text=-- °C");
        skin_cmd("p1b2.text=-- %%");
    }
    if (strcmp(g_espnow_chambre, "?") != 0)
        skin_cmd("p1b1.text=%s", g_espnow_chambre);
    skin_cmd("p1b20.text=%.1f °C", g_skin_outdoor);
    skin_update_setpoint();
    if (!g_skin_arc_drag) skin_cmd("p1b6.val=%d", (int)lroundf(g_consigne * 2.0f));
    const char* accent = !g_skin_on ? "#8090A0" : (g_skin_cooling ? "#49B5EA" : "#EEB348");
    skin_cmd("p1b6.line_color10=%s", accent);
    skin_cmd("p1b6.bg_color20=%s", accent);
    skin_cmd("p1b6.enabled=%d", g_skin_on ? 1 : 0);
    skin_cmd("p1b17.text_color=%s", accent);
    // V1.7/V1.8 : ne pas déduire le mode PAC de la consigne locale.
    skin_cmd("p1b17.hidden=1");
    skin_cmd("p1b29.text_color=%s", g_skin_on ? "#F2F5FB" : "#EF9090");
    const char* lien = "Commande inactive";
    if (g_control_armed) {
        if (g_espnow_dernier_recv_ms != 0 && (millis() - g_espnow_dernier_recv_ms) < 6500UL)
            lien = "ESP32 : liaison OK";
        else if ((millis() - g_control_armed_ms) < 6500UL)
            lien = "ESP32 : attente";
        else
            lien = "ESP32 : sans retour";
    }
    if (learn_busy()) lien = "Volet : apprentissage";
    skin_cmd("p1b30.text=%s", lien);
    skin_update_fan_value();
    skin_learn_status();
}

// =====================================================================
// Points d'accroche appelés automatiquement par openHASP
// =====================================================================

void custom_setup() {
    // v18 : repère de version imprimé en tout premier, avant toute autre
    // initialisation - permet de confirmer sans ambiguïté depuis un simple
    // log série quel firmware tourne réellement sur le panneau.
    Serial.printf("[custom] my_custom.cpp - version : %s\n", FIRMWARE_VERSION);

    // v33 : adresse MAC WiFi affichée au boot - nécessaire pour enregistrer
    // ce Panlee comme "peer" ESP-NOW statique côté ESP32 secondaire (voir
    // mémoire du projet, section ESP-NOW/appairage). Le WiFi n'a pas besoin
    // d'être connecté à un point d'accès pour lire l'adresse MAC du
    // contrôleur radio - elle est disponible dès l'initialisation matérielle.
    Serial.printf("[custom] Adresse MAC WiFi (pour appairage ESP-NOW) : %s\n", WiFi.macAddress().c_str());

    // v37 : plus d'accès I2C ici - le SHT20 interne (qui partageait le bus
    // tactile FT6336U, SDA=15/SCL=6) est retiré (voir en-tête du fichier).
    // Le bus I2C reste géré exclusivement par le driver tactile officiel
    // d'openHASP, sans intervention de ce fichier.

    // v35 : le CAN (TWAI) est retiré (décision du 15/09 - voir mémoire du
    // projet, ESP-NOW valide et confirme fonctionnel dans les deux sens le
    // même jour). Le code CAN complet (câblage GPIO9/GPIO7, saga de
    // diagnostic v22-v32) reste consultable dans l'historique git de ce
    // fichier - pas la peine de l'y laisser mort, il ralentissait aussi la
    // boucle principale (Serial.print en rafale pendant un déluge d'erreurs).

    // v34 : démarrage du lien ESP-NOW vers l'ESP32 secondaire - voir
    // espnow_setup() plus haut pour le détail.
    // v39 : NE PLUS appeler espnow_setup() ici - a ce stade (tout debut de
    // custom_setup(), donc tout debut du boot), le WiFi n'a pas encore
    // associe/obtenu d'IP (confirme par les logs : ~0,05s ici contre ~8,5s
    // pour "WIFI: Adresse IP reçue"). espnow_setup() est maintenant appelee
    // depuis custom_every_second(), une fois WiFi.status() == WL_CONNECTED
    // (voir plus bas) - evite de lier les peers ESP-NOW a un canal perime.
    // espnow_setup();

    // Consigne : rechargée depuis la NVS (survit à un reboot/reflash tant
    // que la partition NVS n'est pas effacée), sinon valeur par défaut 20°C.
    prefs.begin("daikin_skin", false); // conserve les consignes du nouveau skin
    g_consigne                = prefs.getFloat("consigne", 19.0f);
    // Démarrage conservateur pour les essais : pas de reprise d'une vitesse
    // éventuellement laissée à 100 % pendant la simulation.
    g_vitesse_manuelle_active = true;
    g_vitesse_manuelle        = VITESSE_MANUELLE_MIN;
    g_volet_mode              = VOLET_FIXE;
    g_volet_fixe_position     = prefs.getUChar("volet_fixe_pos", 1);
    if (!isfinite(g_consigne) || g_consigne < CONSIGNE_MIN || g_consigne > CONSIGNE_MAX) g_consigne = 19.0f;
    if (!isfinite(g_vitesse_manuelle) || g_vitesse_manuelle < VITESSE_MANUELLE_MIN || g_vitesse_manuelle > VITESSE_MANUELLE_MAX) g_vitesse_manuelle = VITESSE_MANUELLE_MIN;
    if (g_volet_mode > VOLET_SWING) g_volet_mode = VOLET_FIXE;
    if (g_volet_fixe_position < 1 || g_volet_fixe_position > 3) g_volet_fixe_position = 1;
    g_skin_consigne_saved = g_consigne;
    g_skin_speed_saved = g_vitesse_manuelle;
    g_control_armed = false;
    g_skin_on = false;
    skin_panel(0);

    // Premier affichage du dashboard au boot (la sonde ambiance D1 mini
    // n'aura peut-être encore rien envoyé à ce stade - p1b2/p1b3 resteront
    // alors simplement tels quels jusqu'à la première réception).
    update_dashboard_labels();
}

void custom_loop() {
    // RÈGLE CRITIQUE (héritée de la v7, NE JAMAIS ENFREINDRE) : cette
    // fonction ne doit JAMAIS appeler update_dashboard_labels() ni
    // dispatch_text_line(). Un essai précédent qui le faisait a coïncidé
    // avec des redémarrages en boucle (ESPlogs 13). espnow_tick() (v34,
    // remplace l'ancien can_tick() retiré en v35) suit cette règle :
    // Serial.print() uniquement, jamais de dispatch depuis custom_loop().
    // Le callback espnow_on_data_recv()/espnow_handle_packet() (v36, appelé
    // de manière asynchrone par la pile ESP-NOW, pas depuis custom_loop()
    // directement) suit la même règle : il ne fait que mémoriser
    // g_ambiance_temperature/g_ambiance_humidite, jamais d'appel
    // d'affichage. L'affichage reste exclusivement poussé par
    // custom_every_5seconds(), comme depuis la v8.
    espnow_tick();
}

// v39 - INITIALISATION ESP-NOW DIFFEREE JUSQU'A LA CONNEXION WIFI REELLE.
// Hypothese confirmee par les logs de boot eux-memes : custom_setup() (donc
// l'ancien appel direct a espnow_setup()) s'execute vers 0,05s apres le
// boot, alors qu'openHASP n'obtient son adresse IP (WiFi reellement
// associe/sur son canal final) qu'a ~8,5s. Or peer.channel = 0 signifie
// "suivre le canal WiFi courant" - si ce canal est capture/fige au moment
// de l'enregistrement du peer, et que cet enregistrement a lieu AVANT que
// le WiFi soit sur son canal definitif, les peers ESP-NOW peuvent se
// retrouver lies a un canal perime, meme si les diagnostics ulterieurs
// (custom_every_second() lui-meme, ci-dessous) rapportent ensuite le bon
// canal pour l'interface en general. Ceci expliquerait un taux d'echec de
// 100% malgre un canal "correct" en apparence.
//
// Fix : espnow_setup() n'est plus appelee depuis custom_setup() (voir
// l'appel commente plus haut) mais seulement ICI, une fois que
// WiFi.status() == WL_CONNECTED, avec une tentative toutes les 5s tant que
// g_espnow_ready reste false. N'appelle aucune fonction d'affichage
// (Serial.printf() uniquement) - respecte donc la regle critique v7/
// ESPlogs 13 meme si custom_every_second() est appelee tres frequemment.
void custom_every_second() {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    static uint32_t derniere_tentative = 0;
    if (!g_espnow_ready && (millis() - derniere_tentative >= 5000)) {
        derniere_tentative = millis();
        Serial.println(F("[ESPNOW] WiFi connecte - (re)tentative d'initialisation ESP-NOW..."));
        WiFi.setSleep(false);  // v39 : pas d'economie d'energie WiFi cote Panlee non plus (meme logique que power_save_mode: none cote D1 mini)
        espnow_setup();
    }

    // v38 : diagnostic canal radio, conserve tel quel - indique maintenant
    // aussi l'etat de g_espnow_ready pour voir d'un coup d'oeil si
    // l'initialisation differee ci-dessus a fini par aboutir.
    static uint32_t dernier_log = 0;
    if (millis() - dernier_log >= 10000) {
        dernier_log = millis();

        uint8_t canal = 0;
        wifi_second_chan_t secondaire;
        esp_err_t err = esp_wifi_get_channel(&canal, &secondaire);

        if (err == ESP_OK) {
            Serial.printf("[ESPNOW] Canal radio : %u | WiFi : %s | ESP-NOW pret : %s\n",
                          canal,
                          WiFi.status() == WL_CONNECTED ? "CONNECTE" : "DECONNECTE",
                          g_espnow_ready ? "OUI" : "NON");
        }
    }
}

// Exécutée dans la boucle principale d'openHASP (celle qui gère aussi
// l'écran/le tactile) - ne doit JAMAIS bloquer. Ne fait plus aucun accès
// I2C direct (v37, SHT20 retiré) : elle se contente de publier l'état déjà
// reçu de la sonde ambiance déportée (ESP-NOW, voir espnow_handle_packet())
// et de mettre à jour les consignes affichées.
void custom_every_5seconds() {
    // v37 : publie la température/humidité ambiance (sonde D1 mini/SHT31)
    // uniquement si une donnée a été reçue il y a moins de 5 minutes -
    // mêmes règle et seuil que l'affichage dans update_dashboard_labels().
    if (g_ambiance_dernier_recv_ms != 0 && (millis() - g_ambiance_dernier_recv_ms) < 300000UL) {
        char pubbuf[16];
        snprintf(pubbuf, sizeof(pubbuf), "%.1f", g_ambiance_temperature);
        dispatch_state_subtopic("temperature", pubbuf);

        snprintf(pubbuf, sizeof(pubbuf), "%.1f", g_ambiance_humidite);
        dispatch_state_subtopic("humidite", pubbuf);
    }



    update_dashboard_labels();
    if (g_skin_panel == 0) {
        if (!g_control_armed) {
            skin_cmd("p1b11.text=--");
            skin_cmd("p1b25.text=Commande inactive");
        } else if (!g_skin_on) {
            skin_cmd("p1b11.text=Fermeture");
            skin_cmd("p1b25.text=Arrêt demandé");
        } else {
            skin_cmd("p1b11.text=%s", g_volet_mode == VOLET_AUTO ? "Auto" : g_volet_mode == VOLET_SWING ? "Swing" : "Fixe");
            if (g_volet_mode == VOLET_FIXE) skin_cmd("p1b11.text=Position %u", (unsigned)g_volet_fixe_position);
            skin_cmd("p1b25.text=%s", g_volet_mode == VOLET_FIXE ? "Fixe" : "Diffusion");
        }
    }
}

bool custom_pin_in_use(uint8_t pin) {
    // GPIO15/GPIO6 sont déjà déclarées utilisées par le driver tactile
    // officiel d'openHASP (bus I2C partagé) - pas besoin de les
    // re-déclarer ici, on ne fait que réutiliser un bus déjà géré.
    //
    // v35 : GPIO9/GPIO7 (EXT_IO1/EXT_IO4) ne sont plus réservées ici - le
    // CAN qui les utilisait est retiré (ESP-NOW ne consomme aucun GPIO
    // dédié). Libres pour un usage futur si besoin.
    (void)pin;
    return false;
}

// Point d'accroche appelé PAR le noyau openHASP à CHAQUE publication d'état
// interne (dispatch_state_subtopic()) - donc pour tous les objets qui ne
// passent PAS par le mécanisme "action" des simples boutons "btn".
//
// CONFIRMÉ par lecture du code source openHASP (hasp_event.cpp / hasp_object.cpp/
// hasp_dispatch.cpp) : les objets interactifs "btnmatrix", "slider", "roller",
// "dropdown" et "switch" n'exécutent JAMAIS leur "action" JSON (ce mécanisme,
// via script_event_handler(), n'est câblé QUE sur generic_event_handler,
// utilisé par les objets "btn" simples - exactement ce qu'on utilise déjà
// pour les boutons +/- et le reset WiFi). Ces objets-là publient uniquement
// leur nouvel état ici, sous forme topic="p<page>b<id>" et
// payload=JSON {"event":"changed","val":<index>,"text":"<label sélectionné>"}.
// C'est donc ICI, et pas dans custom_topic_payload(), qu'on récupère les
// sélecteurs "Auto/Manuel" (vitesse) et "Auto/Fixe/Swing" (volet) de la
// page 3 (objets "btnmatrix" avec toggle+one_check dans pages.jsonl).
void custom_state_subtopic(const char* subtopic, const char* payload) {
    if (g_skin_sync) return; // aucune boucle sur les écritures UI
    const bool arc = strcmp(subtopic, "p1b6") == 0;
    const bool slider = strcmp(subtopic, "p1b70") == 0;
    if (!arc && !slider) return;
    if (!g_skin_on || (arc && g_skin_panel != 0) ||
        (slider && (g_skin_panel != 1 || !g_vitesse_manuelle_active))) return;
    StaticJsonDocument<128> doc;
    if (deserializeJson(doc, payload) != DeserializationError::Ok) return;
    const char* event = doc["event"] | "";
    if (strcmp(event, "down") == 0) {
        if (arc) g_skin_arc_drag = true; else g_skin_slider_drag = true;
        return;
    }
    const bool up = strcmp(event, "up") == 0;
    if (!up && strcmp(event, "changed") != 0) return;
    if (!doc["val"].is<int>()) return;
    int val = doc["val"].as<int>();
    // Sur relâchement, transmettre la dernière consigne sans attendre 2 s.
    if (up && ((arc && val >= 10 && val <= 60) || (slider && val >= 1 && val <= 20))) {
        g_espnow_next_send_ms = millis();
    }
    if (arc) {
        if (val < 10 || val > 60) return;
        g_consigne = val / 2.0f; // entier 10..60 -> 5.0..30.0°C
        skin_update_setpoint();
        g_skin_arc_drag = !up;
        if (up && g_consigne != g_skin_consigne_saved) {
            prefs.putFloat("consigne", g_consigne);
            g_skin_consigne_saved = g_consigne;
        }
    } else {
        if (val < 1 || val > 20) return;
        g_vitesse_manuelle = val * 5.0f; // entier 1..20 -> 5..100%
        skin_update_fan_value();
        g_skin_slider_drag = !up;
        if (up && g_vitesse_manuelle != g_skin_speed_saved) {
            prefs.putFloat("vit_man_val", g_vitesse_manuelle);
            g_skin_speed_saved = g_vitesse_manuelle;
        }
    }
}

// Ajoute nos valeurs au message de capteurs périodique d'openHASP
void custom_get_sensors(JsonDocument& doc) {
    // v37 : "sht20" renommé "ambiance" - source maintenant la sonde
    // déportée (D1 mini/SHT31) reçue par ESP-NOW, plus le capteur interne.
    bool present_snapshot = g_ambiance_dernier_recv_ms != 0 &&
                            (millis() - g_ambiance_dernier_recv_ms) < 300000UL;

    JsonObject sensor = doc.createNestedObject(F("ambiance"));
    sensor[F("temperature")] = g_ambiance_temperature;
    sensor[F("humidite")]    = g_ambiance_humidite;
    sensor[F("present")]     = present_snapshot;
}

// Actions locales des boutons, et points d'entrée réservés à la météo.
void custom_topic_payload(const char* topic, const char* payload, uint8_t source) {
    (void)source;
    if (strcmp(topic, "skin_fan_open") == 0) { skin_panel(1); return; }
    if (strcmp(topic, "skin_flap_open") == 0) { skin_panel(2); return; }
    if (strcmp(topic, "skin_close") == 0) { skin_panel(0); return; }
    if (strcmp(topic, "skin_learn_open") == 0) {
        skin_cmd("page 4");
        skin_learn_status();
        return;
    }
    if (strcmp(topic, "skin_learn_confirm") == 0) {
        skin_learn_request();
        return;
    }
    if (strcmp(topic, "skin_power") == 0) {
        // Ignore les rebonds du tactile connus sur ce matériel.
        static uint32_t last = 0;
        static bool seen = false;
        uint32_t now = millis();
        bool bounce = seen && (now-last < 400U);
        seen = true;
        last = now;
        if (bounce) return;
        if (!g_skin_on && learn_busy()) {
            skin_cmd("p1b30.text=Volet : apprentissage");
            return;
        }
        // OFF local reste possible sans Wi-Fi, mais n'est qu'une demande.
        // Marche ne s'arme pas tant que la radio n'est pas prête.
        if (!g_skin_on && (!g_espnow_ready || WiFi.status() != WL_CONNECTED)) {
            skin_cmd("p1b30.text=Attente Wi-Fi");
            Serial.println(F("[ESPNOW] Marche refusee : radio non prete"));
            return;
        }
        if (!g_control_armed) {
            g_control_armed = true;
            g_control_armed_ms = now;
            Serial.println(F("[ESPNOW] Prise de commande explicite Panlee"));
        }
        g_skin_on = !g_skin_on;
        g_espnow_next_send_ms = now;
        Serial.printf("[ESPNOW] %s demande\n", g_skin_on ? "MARCHE" : "ARRET");
        skin_panel(0);
        update_dashboard_labels();
        return;
    }
    if (strcmp(topic, "skin_weather") == 0) {
        // Liste blanche. Fonction locale de test, compatible ultérieurement avec MQTT.
        const char* states[] = {"sunny","clear-night","cloudy","rainy","fog","snowy","lightning","windy"};
        for (const char* state : states) {
            if (strcmp(payload,state)==0) {
                skin_cmd("p1b14.src=L:/meteo_%s.png", state);
                int shade = strcmp(state,"fog")==0 ? 190 :
                    strcmp(state,"snowy")==0 ? 165 :
                    strcmp(state,"sunny")==0 || strcmp(state,"cloudy")==0 ? 145 :
                    strcmp(state,"lightning")==0 ? 125 : 85;
                skin_cmd("p1b15.bg_opa=%d",shade);
                return;
            }
        }
        return;
    }
    if (strcmp(topic, "skin_outdoor") == 0) {
        char* end = nullptr;
        float value = strtof(payload, &end);
        if (end != payload && *end == '\0' && isfinite(value) && value >= -60.0f && value <= 70.0f) {
            g_skin_outdoor = value;
            update_dashboard_labels();
        }
        return;
    }
    if (strcmp(topic, "skin_hvac") == 0) {
        if (strcmp(payload,"heat")==0 || strcmp(payload,"cool")==0) {
            g_skin_cooling = strcmp(payload,"cool")==0;
            update_dashboard_labels();
        }
        return;
    }
    if (g_skin_panel == 1 && (strcmp(topic,"skin_fan_auto")==0 || strcmp(topic,"skin_fan_manual")==0)) {
        // Pas de régulation Auto tant que le mode PAC et la logique de
        // demande de chaud/froid ne sont pas validés. Jamais de vitesse fictive.
        g_vitesse_manuelle_active = true;
        skin_update_widgets(true);
        return;
    }
    if (g_skin_panel == 2 && g_skin_on) {
        int mode=-1, position=-1;
        if (strcmp(topic,"skin_flap_auto")==0) mode=VOLET_AUTO;
        else if (strcmp(topic,"skin_flap_fixe")==0) mode=VOLET_FIXE;
        else if (strcmp(topic,"skin_flap_swing")==0) mode=VOLET_SWING;
        else if (strcmp(topic,"skin_pos1")==0) position=1;
        else if (strcmp(topic,"skin_pos2")==0) position=2;
        else if (strcmp(topic,"skin_pos3")==0) position=3;
        if (mode>=0) {
            if (g_volet_mode != (uint8_t)mode) {
                g_volet_mode = (uint8_t)mode;
                prefs.putUChar("volet_mode",g_volet_mode);
                g_espnow_next_send_ms = millis();
            }
            skin_update_widgets(true);
            return;
        }
        if (position>=1 && g_volet_mode==VOLET_FIXE) {
            if (g_volet_fixe_position != (uint8_t)position) {
                g_volet_fixe_position = (uint8_t)position;
                prefs.putUChar("volet_fixe_pos",g_volet_fixe_position);
                g_espnow_next_send_ms = millis();
            }
            skin_update_widgets(true);
            return;
        }
    }
    if (strcmp(topic, "wifi_reset_confirm") == 0) {
        // Comportement repris de la version v43 (action réelle).
        Serial.println(F("[custom] Réinitialisation WiFi demandée - redémarrage en mode config..."));
        delay(300);
        WiFi.disconnect(true, true);
        delay(300);
        ESP.restart();
    }
}
