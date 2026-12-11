
// =====================================================================
// my_custom.cpp - Lecture du capteur température/humidité SHT20 embarqué
// sur le panneau ZX3D95CE01S-TR-4848 (Panlee), intégrée dans openHASP via
// son mécanisme officiel de code personnalisé (HASP_USE_CUSTOM).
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
// secondaire, indépendant du panneau. Tout le code Modbus a été retiré
// d'ici - ce fichier ne gère plus que l'affichage local temp/humidité,
// et depuis v22, le lien CAN (TWAI) vers cet ESP32 secondaire.
//
// SOURCE DE CETTE IMPLÉMENTATION :
// Le fabricant du panneau fournit un firmware de démo distinct (ESP-IDF +
// QMSD UI, PAS openHASP) qui lit un capteur SHT20 (I2C, adresse 0x40) sur
// le MÊME bus I2C que le contrôleur tactile FT6336U déjà utilisé par
// openHASP (SDA=GPIO15, SCL=GPIO6 - cf board.h officiel). Cette
// implémentation reprend exactement ce câblage/protocole (voir
// TR/main/sht20_bee.c du firmware de démo fabricant), portée sur la
// librairie Arduino Wire pour s'intégrer à openHASP.
//
// IMPORTANT - à vérifier par l'utilisateur :
// Le firmware de démo du fabricant fait lui-même un scan I2C au boot et
// n'active la lecture SHT20 que si l'adresse 0x40 répond ("设备存在" /
// "device present" dans leurs logs) - sous-entendu : la puce SHT20 n'est
// peut-être pas montée sur toutes les variantes de ce panneau (le zip
// fabricant s'appelle explicitement "...带温湿度源码" = "...AVEC capteur
// temp/humidité", ce qui suggère une variante spécifique). Ce fichier fait
// la même vérification au démarrage (custom_setup()) et se met en état
// "capteur absent" proprement si l'adresse 0x40 ne répond pas, plutôt que
// de bloquer. Si "SHT20 non détecté" apparaît dans les logs, vérifier
// physiquement la présence d'un petit composant (SOIC/DFN) à proximité du
// connecteur tactile, ou confirmer via un scan I2C manuel.
//
// PROTOCOLE SHT20 (repris du firmware fabricant, cf sht20_bee.c) :
//   Écrire 0xF3 (mesure T, mode "no hold") puis attendre ~85ms puis lire
//   3 octets (MSB, LSB, CRC - CRC non vérifié ici, comme dans le code
//   fabricant d'origine).
//   Écrire 0xF5 (mesure RH, mode "no hold") puis attendre ~29ms puis lire
//   3 octets de la même façon.
//   T(°C)  = 175.72 * raw16/65536 - 46.85   (raw16 = MSB<<8 | (LSB & 0xFC))
//   RH(%)  = 125.0  * raw16/65536 - 6.0
// =====================================================================

#include "my_custom.h"
#include <Wire.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <ArduinoJson.h>
#include <string.h>
#include <math.h>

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
    "v36 (ESP-NOW : ajout sonde ambiance deportee D1 mini/SHT31, type=2, affichage p1b20/p1b21 provisoires)";

// MODE SIMULATION - premier test du "skin" openHASP sur le vrai panneau,
// sans ESP32 secondaire ni liaison CAN branchés. Température/humidité
// restent RÉELLES (capteur SHT20 déjà confirmé fonctionnel ci-dessous) ;
// vitesse ventilo et programme de flux d'air sont des valeurs FICTIVES qui
// varient toutes seules pour vérifier que l'écran affiche bien du contenu
// dynamique. À retirer/remplacer par les vraies valeurs reçues en CAN une
// fois l'ESP32 secondaire câblé (cf mémoire du projet).
// =====================================================================
#define SIMULATION_MODE 1

// --- Adressage des objets du dashboard (pages.jsonl livré à part) ---
// Page 1 : p1b2=humidité, p1b3=température, p1b5=consigne, p1b9=vitesse
// affichée, p1b11=programme/position affiché(e), p1b13=bouton "Regl." (page 3).
// p1b20/p1b21 (v36, PROVISOIRES) = température/humidité ambiance (sonde
// déportée D1 mini + SHT31, reçue par ESP-NOW type=2) - à remplacer par les
// vrais id libres de ton pages.jsonl si ce ne sont pas ceux-là.
// Page 2 : confirmation réinitialisation WiFi.
// Page 3 : p3b3=sélecteur vitesse Auto/Manuel, p3b5=valeur vitesse manuelle,
// p3b6/p3b7=boutons -/+ vitesse manuelle, p3b9=sélecteur volet Auto/Fixe/Swing.
// À AJUSTER ICI si tu changes les id dans pages.jsonl.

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
static bool    g_vitesse_manuelle_active = false; // false=Auto, true=Manuel
static float   g_vitesse_manuelle        = 50.0f; // % choisi en mode Manuel
static const float VITESSE_MANUELLE_STEP = 5.0f;
static const float VITESSE_MANUELLE_MIN  = 0.0f;
static const float VITESSE_MANUELLE_MAX  = 100.0f;

enum VoletMode : uint8_t { VOLET_AUTO = 0, VOLET_FIXE = 1, VOLET_SWING = 2 };
static uint8_t g_volet_mode = VOLET_AUTO;

// --- Valeurs simulées (mode simulation uniquement) ---
static float   g_sim_vitesse = 0.0f;
static uint8_t g_sim_prog_index = 0;
static const char* SIM_PROGRAMMES[] = { "Horizontal", "Oscillant", "Vertical" };
static const uint8_t SIM_PROGRAMMES_COUNT = 3;

// --- Configuration I2C (identique au bus tactile FT6336U déjà initialisé
// par le driver tactile officiel d'openHASP - on réutilise le même bus,
// pas de nouveau câblage nécessaire) ---
//
// v9 - VITESSE I2C RÉDUITE 400kHz -> 100kHz (ESPlogs 18/19/21) :
// Après avoir écarté l'alimentation comme cause unique (ESPlogs 18 : SHT20
// toujours ~21% de réussite même avec une alimentation externe distincte de
// l'Arduino Uno, alors que les crashs/brownouts eux avaient bien disparu),
// le message d'échec systématique "le capteur ne répond plus" (absence de
// réponse/timeout I2C, pas une donnée corrompue-mais-lue comme les CRC
// invalides vus avant) pointe vers un problème de signal sur le bus plutôt
// que d'alimentation pure. 400kHz est nettement plus exigeant en qualité de
// signal (temps de montée, pull-ups) que 100kHz pour un câblage/des
// composants qui ne sont peut-être pas garantis pour le "Fast Mode" I2C.
// Test à faible risque : ce Wire.begin() est déjà rappelé une seconde fois
// ici après l'init du driver tactile FT6336U (même bus physique partagé,
// cf commentaire ci-dessus) - le rebaisser à 100kHz ralentit donc aussi les
// transactions tactiles, mais 100kHz reste largement suffisant pour du
// tactile (bien plus lent que le taux de rafraîchissement de l'écran).
static const int SHT20_SDA_PIN   = 15;
static const int SHT20_SCL_PIN   = 6;
static const uint32_t I2C_FREQ   = 100000;
static const uint8_t  SHT20_ADDR = 0x40;

static const uint8_t SHT20_CMD_TEMP_NOHOLD = 0xF3;
static const uint8_t SHT20_CMD_HUM_NOHOLD  = 0xF5;

// Correction d'auto-échauffement : le capteur est sur le même PCB que le
// rétroéclairage/ESP32/WiFi, il lit donc plus chaud que l'air ambiant une
// fois le panneau chaud (observé sur ESPlogs 9 ET reconfirmé sur ESPlogs
// 10/11 : dérive continue de 33.3°C à 34.7°C+ en quelques minutes, et
// l'utilisateur confirme que la valeur affichée est trop élevée par rapport
// à la réalité). À calibrer : une fois le panneau stabilisé (15-20 min),
// comparer avec un thermomètre de référence et ajuster cette constante
// (ex. si le capteur affiche 31.5°C pour une vraie ambiante à 29.0°C,
// mettre -2.5f). Laissé à 0 tant que la mesure de référence n'est pas faite -
// calibration reportée volontairement à plus tard (confirmé par l'utilisateur).
static const float TEMP_CALIBRATION_OFFSET = 0.0f;

// --- État courant (mis à jour périodiquement) ---
// v13 : plus de tâche de fond séparée (voir plus bas) - tout tourne dans le
// même contexte que le reste d'openHASP (custom_loop()), donc plus besoin de
// spinlock/mutex pour protéger ces variables : un seul "fil d'exécution" y
// touche jamais concurremment.
static float g_temperature   = NAN;
static float g_humidite      = NAN;
static bool  g_sht20_present = false;

// =====================================================================
// Driver SHT20 minimal (I2C via Wire, mode "no hold" avec délai fixe -
// évite de dépendre du clock-stretching matériel pour le mode "hold")
// =====================================================================

// Vérifie la présence du capteur à l'adresse 0x40 (simple ACK I2C).
static bool sht20_probe() {
    Wire.beginTransmission(SHT20_ADDR);
    return (Wire.endTransmission() == 0);
}

// CRC8 Sensirion (poly 0x31, init 0x00) - vérifie l'intégrité des 2 octets
// de donnée reçus contre le 3e octet renvoyé par le capteur. Rejette les
// lectures corrompues par un glitch I2C plutôt que de les afficher.
static uint8_t sht20_crc8(uint8_t msb, uint8_t lsb) {
    uint8_t data[2] = { msb, lsb };
    uint8_t crc = 0x00;
    for (uint8_t b = 0; b < 2; b++) {
        crc ^= data[b];
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

// v13 : sht20_read_raw() (bloquante, avec delay() interne) a été scindée en
// deux étapes séparées - envoyer la commande, puis (après un délai géré par
// la machine à états de custom_loop(), SANS bloquer) lire le résultat - pour
// permettre une lecture SHT20 non bloquante. Voir le commentaire complet
// au-dessus de custom_loop() plus bas pour le contexte de ce changement.

// Étape 1 : envoie la commande de mesure ("no hold"). Retourne true si le
// capteur a accusé réception (ACK I2C sur l'adresse + la commande).
static bool sht20_send_cmd(uint8_t cmd) {
    Wire.beginTransmission(SHT20_ADDR);
    Wire.write(cmd);
    return (Wire.endTransmission() == 0);
}

// Étape 2 : à appeler après le délai de conversion requis (85ms température /
// 29ms humidité) - lit les 3 octets de résultat (MSB, LSB, CRC) et vérifie
// le CRC. Retourne true si succès (3 octets reçus ET CRC valide).
static bool sht20_read_result(uint16_t& raw_out) {
    uint8_t received = Wire.requestFrom((int)SHT20_ADDR, 3);
    if (received < 3) {
        // v16 : vide le buffer I2C des octets partiels éventuellement reçus,
        // pour ne pas les laisser traîner et fausser la transaction suivante
        // (idée reprise d'une implémentation alternative soumise par l'utilisateur).
        while (Wire.available()) (void)Wire.read();
        return false; // pas assez d'octets reçus (CRC inclus)
    }

    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    uint8_t crc = Wire.read();

    if (sht20_crc8(msb, lsb) != crc) {
        Serial.println(F("[SHT20] CRC invalide - lecture ignorée (glitch I2C)"));
        return false;
    }

    raw_out = ((uint16_t)msb << 8) | (lsb & 0xFC); // 2 bits de statut à ignorer
    return true;
}

// v16 - MARGE SUR LES DÉLAIS DE CONVERSION (idée reprise d'une implémentation
// alternative soumise par l'utilisateur) : le datasheet SHT20 donne 85ms/29ms
// comme les délais de conversion MAX, sans marge. Depuis v3, on attendait
// exactement ce minimum (marge zéro) - piste de marge de sécurité identifiée
// dès le début du projet mais jamais appliquée jusqu'ici. +5-6ms négligeable
// sur un cycle de 5s, mais réduit le risque de lire une conversion pas tout à
// fait terminée (source possible d'une partie des échecs "le capteur ne
// répond plus").
static const uint32_t SHT20_TEMP_WAIT_MS = 90; // >= 85ms datasheet + marge
static const uint32_t SHT20_HUM_WAIT_MS  = 35; // >= 29ms datasheet + marge

// Filtre anti-saut : rejette une valeur qui varierait de façon aberrante
// par rapport à la dernière lecture valide (cycle de 5s) - sert surtout à
// filtrer un résidu de glitch non détecté par le CRC (une lecture isolée
// bizarre au milieu de lectures normales).
//
// v14 - GRÂCE APRÈS REJETS CONSÉCUTIFS (ESPlogs 27) : un vrai événement
// physique rapide (ex. souffle directement sur le capteur, confirmé par
// l'utilisateur) peut dépasser ce seuil sur PLUSIEURS lectures d'affilée,
// pas juste une seule. Avant v14, la référence restait figée sur l'ancienne
// valeur tant qu'aucune lecture ne repassait sous le seuil - jusqu'à 10-15s
// de blocage observés sur ESPlogs 27 pendant que la vraie valeur redescendait
// progressivement. Fix : un compteur de rejets consécutifs par grandeur
// (température/humidité) - après MAX_CONSECUTIVE_REJECTS rejets d'affilée,
// la lecture est acceptée telle quelle (probable vrai changement plutôt
// qu'un glitch isolé) et sert de nouvelle référence. Un glitch ponctuel
// (1 seule lecture aberrante) reste filtré comme avant.
static const float   MAX_DELTA_TEMP = 3.0f;  // °C entre 2 lectures consécutives
static const float   MAX_DELTA_HUM  = 10.0f; // %RH entre 2 lectures consécutives
static const uint8_t MAX_CONSECUTIVE_REJECTS = 2; // rejets tolérés avant d'accepter quand même
static uint8_t g_temp_reject_count = 0;
static uint8_t g_hum_reject_count  = 0;

// =====================================================================
// v13 - LECTURE SHT20 NON BLOQUANTE DANS custom_loop() (remplace la tâche
// FreeRTOS séparée des versions précédentes)
//
// HISTORIQUE (pour mémoire) : v4 avait déporté la lecture SHT20 (bloquante,
// ~114ms/cycle à cause des delay() de conversion) dans sa propre tâche
// FreeRTOS, pour ne jamais bloquer la boucle principale qui gère aussi
// l'écran/le tactile. RETOUR TERRAIN (ESPlogs 13) : une tentative ultérieure
// (v7) d'appeler update_dashboard_labels() depuis custom_loop() en plus de
// cette tâche a coïncidé avec des redémarrages en boucle (panics "Guru
// Meditation") - changement annulé (v8), cause exacte jamais formellement
// identifiée (pas de fichier .elf/.map pour décoder le backtrace).
//
// RÉVISION D'ARCHITECTURE (v13, suite à une suggestion externe pertinente
// de l'utilisateur) : la tâche FreeRTOS séparée pose un problème de fond que
// je n'avais pas assez pris en compte - elle touche `Wire` (le bus I2C)
// depuis un CONTEXTE D'EXÉCUTION DIFFÉRENT de celui du driver tactile
// FT6336U, qui partage EXACTEMENT le même bus physique (SDA=15/SCL=6) mais
// est piloté depuis la boucle principale d'openHASP. Sans aucune
// synchronisation entre les deux, un accès concurrent aux mêmes registres
// matériels I2C peut corrompre l'une ou l'autre transaction - hypothèse
// cohérente avec à la fois les échecs de lecture SHT20 chroniques ET les
// événements tactiles parasites observés (rebond du bouton "+", ESPlogs
// 22/23). Fix : suppression complète de `sht20_task()` et de son
// xTaskCreate() - la lecture SHT20 est maintenant une machine à états NON
// BLOQUANTE, avancée à chaque appel de custom_loop() (donc dans le MÊME
// contexte d'exécution que le reste d'openHASP, plus de contexte concurrent
// séparé touchant le bus I2C).
//
// ATTENTION - pour ne PAS reproduire le crash de v7 : cette machine à états
// mémorise seulement les valeurs (g_temperature/g_humidite) dans
// custom_loop() - elle n'appelle JAMAIS dispatch_text_line()/
// update_dashboard_labels() depuis custom_loop(). L'affichage continue à
// être poussé UNIQUEMENT par custom_every_5seconds() comme depuis v8, sur
// son tic habituel - seul l'accès I2C lui-même devient non bloquant/
// partagé-context-safe, le comportement d'affichage ne change pas.
// =====================================================================
enum Sht20State : uint8_t { SHT20_ST_IDLE = 0, SHT20_ST_TEMP_WAIT, SHT20_ST_HUM_WAIT };
static Sht20State g_sht20_state    = SHT20_ST_IDLE;
static uint32_t   g_sht20_next_ms  = 0;     // prochain instant où agir (millis())
static bool       g_sht20_ok_t     = false; // résultat température de ce cycle
static float      g_sht20_pending_t = NAN;  // température mesurée, en attente de l'humidité

// Termine un cycle en échec : force un nouveau probe complet au prochain
// tour, retente vite (1s) plutôt que d'attendre le cycle normal de 5s.
static void sht20_fail_cycle(bool ok_t, bool ok_h, uint32_t now) {
    Serial.printf("[SHT20] Lecture échouée (temp=%s, hum=%s) - le capteur ne répond plus\n",
                  ok_t ? "OK" : "ECHEC", ok_h ? "OK" : "ECHEC");
    g_sht20_present = false;
    g_sht20_state    = SHT20_ST_IDLE;
    g_sht20_next_ms  = now + 1000;
}

// Avance la machine à états SHT20 d'un pas si c'est l'heure. Appelée depuis
// custom_loop() à chaque itération - ne bloque jamais (pas de delay()).
static void sht20_state_machine_tick() {
    uint32_t now = millis();
    if ((int32_t)(now - g_sht20_next_ms) < 0) return; // pas encore l'heure

    switch (g_sht20_state) {
        case SHT20_ST_IDLE: {
            if (!g_sht20_present) {
                bool present = sht20_probe();
                g_sht20_present = present;
                if (!present) {
                    g_temperature = NAN;
                    g_humidite    = NAN;
                    g_sht20_next_ms = now + 5000; // pas de capteur : on retente lentement
                    return;
                }
                Serial.println(F("[SHT20] Capteur détecté (nouvelle tentative)"));
            }

            if (!sht20_send_cmd(SHT20_CMD_TEMP_NOHOLD)) {
                sht20_fail_cycle(false, false, now);
                return;
            }
            g_sht20_state   = SHT20_ST_TEMP_WAIT;
            g_sht20_next_ms = now + SHT20_TEMP_WAIT_MS; // délai de conversion température
            break;
        }

        case SHT20_ST_TEMP_WAIT: {
            uint16_t raw;
            bool ok = sht20_read_result(raw);
            if (ok) {
                float t = 175.72f * ((float)raw / 65536.0f) - 46.85f;
                // v16 : g_temperature stocke la valeur CALIBRÉE (t + offset au
                // moment du commit, voir plus bas), alors que `t` ici est la
                // lecture BRUTE de ce cycle - il faut donc retirer l'offset de
                // la référence avant de comparer, sinon un TEMP_CALIBRATION_OFFSET
                // non nul créerait un écart artificiel à chaque cycle et
                // fausserait le filtre anti-saut (idée reprise d'une
                // implémentation alternative soumise par l'utilisateur ;
                // sans effet tant que l'offset reste à 0.0f, mais nécessaire
                // dès que la calibration sera faite).
                float last_t_raw = isnan(g_temperature) ? NAN : (g_temperature - TEMP_CALIBRATION_OFFSET);
                bool jump = !isnan(last_t_raw) && fabsf(t - last_t_raw) > MAX_DELTA_TEMP;
                if (jump && g_temp_reject_count < MAX_CONSECUTIVE_REJECTS) {
                    g_temp_reject_count++;
                    Serial.printf("[SHT20] Saut de température aberrant ignoré (%.1f -> %.1f, rejet %u/%u)\n",
                                  last_t_raw, t, g_temp_reject_count, MAX_CONSECUTIVE_REJECTS);
                    ok = false;
                } else {
                    if (jump) {
                        Serial.printf("[SHT20] Saut de température accepté après %u rejets consécutifs (%.1f -> %.1f) - probable variation réelle\n",
                                      g_temp_reject_count, last_t_raw, t);
                    }
                    g_temp_reject_count = 0;
                    g_sht20_pending_t = t;
                }
            }
            g_sht20_ok_t = ok;

            // On tente quand même l'humidité même si la température a échoué
            // (comportement identique aux versions précédentes - un échec
            // isolé sur un seul des deux ne veut pas forcément dire que le
            // capteur ne répond plus du tout).
            if (!sht20_send_cmd(SHT20_CMD_HUM_NOHOLD)) {
                sht20_fail_cycle(g_sht20_ok_t, false, now);
                return;
            }
            g_sht20_state   = SHT20_ST_HUM_WAIT;
            g_sht20_next_ms = now + SHT20_HUM_WAIT_MS; // délai de conversion humidité
            break;
        }

        case SHT20_ST_HUM_WAIT: {
            uint16_t raw;
            bool ok_h = sht20_read_result(raw);
            float h = NAN;
            if (ok_h) {
                h = 125.0f * ((float)raw / 65536.0f) - 6.0f;
                bool jump = !isnan(g_humidite) && fabsf(h - g_humidite) > MAX_DELTA_HUM;
                if (jump && g_hum_reject_count < MAX_CONSECUTIVE_REJECTS) {
                    g_hum_reject_count++;
                    Serial.printf("[SHT20] Saut d'humidité aberrant ignoré (%.1f -> %.1f, rejet %u/%u)\n",
                                  g_humidite, h, g_hum_reject_count, MAX_CONSECUTIVE_REJECTS);
                    ok_h = false;
                } else if (jump) {
                    Serial.printf("[SHT20] Saut d'humidité accepté après %u rejets consécutifs (%.1f -> %.1f) - probable variation réelle\n",
                                  g_hum_reject_count, g_humidite, h);
                    g_hum_reject_count = 0;
                } else {
                    g_hum_reject_count = 0;
                }
            }

            if (g_sht20_ok_t && ok_h) {
                g_temperature = g_sht20_pending_t + TEMP_CALIBRATION_OFFSET;
                g_humidite    = h;
                Serial.printf("[SHT20] Température=%.1f°C  Humidité=%.1f%%\n", g_temperature, g_humidite);
                g_sht20_state   = SHT20_ST_IDLE;
                g_sht20_next_ms = now + 5000; // lecture réussie : cadence normale
            } else {
                sht20_fail_cycle(g_sht20_ok_t, ok_h, now);
            }
            break;
        }
    }
}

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
    const char* nom_chambre;
};
static const EspNowPeerMapping ESPNOW_PEER_TABLE[] = {
    { "A4:CB:8F:DC:52:48", "E0:8C:FE:07:04:B0", "chambre 1" },
    { "A4:CB:8F:DC:4E:BC", "E0:8C:FE:07:EA:7C", "chambre 2" },
};

// Message Panlee -> ESP32 secondaire, envoyé toutes les 2s (même cadence
// que l'ancien heartbeat CAN).
struct __attribute__((packed)) EspNowCommande {
    uint8_t  version;   // = 1 (permet de detecter un desaccord de format)
    uint8_t  type;      // 0 = commande/heartbeat
    uint8_t  volet_mode;// copie de g_volet_mode : 0=Auto,1=Fixe,2=Swing
    float    consigne;  // consigne de temperature (pas encore utilisee cote secondaire, prevu pour le pilotage ventilateur)
    uint32_t compteur;  // sequence incrementale, permet au secondaire de detecter les paquets perdus
};

// Message ESP32 secondaire -> Panlee (v34 : juste un accuse de reception
// pour prouver le lien ; le vrai etat du volet viendra a l'etape 2).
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
static char     g_espnow_chambre[16] = "?";
static uint32_t g_espnow_compteur_tx = 0;
static uint32_t g_espnow_next_send_ms = 0;
static uint32_t g_espnow_dernier_recv_ms = 0;
static uint32_t g_espnow_dernier_ack_compteur = 0;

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
#if defined(ESP_IDF_VERSION_MAJOR) && (ESP_IDF_VERSION_MAJOR >= 5)
static void espnow_on_data_recv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    (void)info;
    espnow_handle_packet(data, len);
}
#else
// Ancienne signature (confirmee par l'erreur de compilation GitHub Actions
// du 15/09 : platform-espressif32 2023.10.03, esp_now_recv_cb_t attend
// (const uint8_t*, const uint8_t*, int), pas de esp_now_recv_info_t).
static void espnow_on_data_recv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    (void)mac_addr;
    espnow_handle_packet(data, len);
}
#endif

static void espnow_setup() {
    String my_mac = WiFi.macAddress();
    Serial.printf("[ESPNOW] Recherche de la chambre correspondant a l'adresse MAC de ce Panlee (%s)\n",
                  my_mac.c_str());

    bool found = false;
    const char* secondaire_mac_str = "";
    for (const auto& p : ESPNOW_PEER_TABLE) {
        if (my_mac.equalsIgnoreCase(p.panlee_mac)) {
            espnow_mac_str_to_bytes(p.secondaire_mac, g_espnow_peer_mac);
            strncpy(g_espnow_chambre, p.nom_chambre, sizeof(g_espnow_chambre) - 1);
            secondaire_mac_str = p.secondaire_mac;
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
    esp_now_register_recv_cb(espnow_on_data_recv);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, g_espnow_peer_mac, 6);
    peer.channel = 0;      // 0 = suivre le canal WiFi courant de ce Panlee
    peer.encrypt = false;  // pas de chiffrement pour ce premier test (a revoir plus tard si besoin)
    err = esp_now_add_peer(&peer);
    if (err != ESP_OK) {
        Serial.printf("[ESPNOW] Echec esp_now_add_peer() : %d\n", (int)err);
        return;
    }

    g_espnow_ready = true;
    g_espnow_next_send_ms = millis() + 2000;
    Serial.printf("[ESPNOW] Pret (%s). 1er heartbeat dans 2s\n", g_espnow_chambre);
}

static void espnow_send_commande() {
    if (!g_espnow_ready) return;

    EspNowCommande msg;
    msg.version    = 1;
    msg.type       = 0;
    msg.volet_mode = g_volet_mode;
    msg.consigne   = g_consigne;
    msg.compteur   = ++g_espnow_compteur_tx;

    esp_err_t err = esp_now_send(g_espnow_peer_mac, (const uint8_t*)&msg, sizeof(msg));
    if (err != ESP_OK) {
        Serial.printf("[ESPNOW] Echec esp_now_send() : %d\n", (int)err);
    }
}

// Non bloquante, appelee depuis custom_loop() a chaque iteration - suit la
// meme regle que l'ancien can_tick() (retire en v35) : Serial.print()
// uniquement, jamais de mise a jour d'affichage ici (regle heritee de la
// v7, voir custom_loop() plus bas).
static void espnow_tick() {
    if (!g_espnow_ready) return;
    uint32_t now = millis();

    if ((int32_t)(now - g_espnow_next_send_ms) >= 0) {
        espnow_send_commande();
        g_espnow_next_send_ms = now + 2000;
    }

    // Signal simple d'absence de lien : pas d'accuse recu depuis >10s alors
    // qu'on a deja recu au moins un paquet une fois.
    static bool alerte_deja_loggee = false;
    if (g_espnow_dernier_recv_ms != 0 && (now - g_espnow_dernier_recv_ms) > 10000) {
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
static void update_dashboard_labels() {
    char buf[48];

    // v13 : plus de tâche de fond séparée, donc plus besoin de spinlock -
    // g_temperature/g_humidite sont mises à jour uniquement depuis
    // custom_loop() (même contexte que cette fonction), lecture directe OK.
    float temp_snapshot = g_temperature;
    float hum_snapshot  = g_humidite;

    if (!isnan(temp_snapshot)) {
        snprintf(buf, sizeof(buf), "p1b3.text=%.1f °C", temp_snapshot);
        dispatch_text_line(buf, TAG_CUSTOM);
    }
    if (!isnan(hum_snapshot)) {
        snprintf(buf, sizeof(buf), "p1b2.text=%.0f %%", hum_snapshot);
        dispatch_text_line(buf, TAG_CUSTOM);
    }

    snprintf(buf, sizeof(buf), "p1b5.text=%.1f °C", g_consigne);
    dispatch_text_line(buf, TAG_CUSTOM);

    // v36 - Sonde ambiance deportee (D1 mini + SHT31), recue par ESP-NOW
    // (type=2, voir espnow_handle_packet()). Appelee depuis ICI uniquement
    // (update_dashboard_labels(), jamais depuis custom_loop()/espnow_tick()),
    // conformement a la regle critique v7/ESPlogs 13.
    //
    // Verifie l'age de la derniere reception avant d'afficher : si le noeud
    // D1 mini est eteint/hors de portee depuis plus de 5 minutes, on laisse
    // les labels tels quels plutot que d'afficher une valeur figee comme si
    // elle etait a jour (contrairement au SHT20 local ci-dessus, toujours
    // relu en direct donc pas besoin de ce garde-fou pour lui).
    //
    // IMPORTANT (a adapter) : p1b20/p1b21 sont des id PROVISOIRES choisis
    // faute de visibilite sur ton pages.jsonl reel - remplace-les par les
    // vrais id libres de ton dashboard si ce ne sont pas ceux-la (il suffit
    // de changer les deux lignes "p1b20"/"p1b21" ci-dessous).
    if (g_ambiance_dernier_recv_ms != 0 && (millis() - g_ambiance_dernier_recv_ms) < 300000UL) {
        snprintf(buf, sizeof(buf), "p1b20.text=%.1f °C", g_ambiance_temperature);
        dispatch_text_line(buf, TAG_CUSTOM);
        snprintf(buf, sizeof(buf), "p1b21.text=%.0f %%", g_ambiance_humidite);
        dispatch_text_line(buf, TAG_CUSTOM);
    }

#if SIMULATION_MODE
    // Vitesse affichée : la valeur manuelle si l'utilisateur a choisi "Manuel"
    // sur la page 3, sinon la simulation "Auto" habituelle (sinusoïde).
    snprintf(buf, sizeof(buf), "p1b9.text=%.0f %%",
             g_vitesse_manuelle_active ? g_vitesse_manuelle : g_sim_vitesse);
    dispatch_text_line(buf, TAG_CUSTOM);

    // Position du volet affichée : Fixe/Swing si choisi explicitement, sinon
    // le cycle de simulation habituel en mode "Auto".
    const char* volet_text;
    switch (g_volet_mode) {
        case VOLET_FIXE:  volet_text = "Fixe";      break;
        case VOLET_SWING: volet_text = "Oscillant"; break;
        default:          volet_text = SIM_PROGRAMMES[g_sim_prog_index]; break; // VOLET_AUTO
    }
    snprintf(buf, sizeof(buf), "p1b11.text=%s", volet_text);
    dispatch_text_line(buf, TAG_CUSTOM);

    // Réglages page 3 : valeur manuelle toujours affichée là-bas, qu'elle soit
    // active ou non (sert de pré-réglage prêt à activer).
    snprintf(buf, sizeof(buf), "p3b5.text=%.0f %%", g_vitesse_manuelle);
    dispatch_text_line(buf, TAG_CUSTOM);
#endif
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

    // v13 : le bus I2C (SDA=15/SCL=6) est déjà initialisé par le driver
    // tactile FT6336U d'openHASP avant l'appel à custom_setup(). On ne
    // rappelle plus Wire.begin() ici (suggestion reçue et retenue : éviter
    // de ré-initialiser un bus déjà configuré) ; si besoin de forcer la
    // fréquence I2C, on utilise setClock() qui n'a pas cet effet de bord.
    Wire.setClock(I2C_FREQ);

    g_sht20_present = sht20_probe();
    if (g_sht20_present) {
        Serial.println(F("[SHT20] Capteur détecté à l'adresse 0x40 (bus I2C tactile partagé)"));
    } else {
        Serial.println(F("[SHT20] AUCUN capteur détecté à l'adresse 0x40 - vérifier que la puce est bien montée sur ce panneau"));
    }

    // v13 : plus de tâche FreeRTOS séparée pour la lecture SHT20 - la
    // lecture I2C est maintenant une machine à états non bloquante avancée
    // depuis custom_loop() (voir sht20_state_machine_tick() plus haut),
    // dans le MÊME contexte que le driver tactile, pour éliminer tout accès
    // concurrent non synchronisé au bus I2C partagé.

    // v35 : le CAN (TWAI) est retiré (décision du 15/09 - voir mémoire du
    // projet, ESP-NOW valide et confirme fonctionnel dans les deux sens le
    // même jour). Le code CAN complet (câblage GPIO9/GPIO7, saga de
    // diagnostic v22-v32) reste consultable dans l'historique git de ce
    // fichier - pas la peine de l'y laisser mort, il ralentissait aussi la
    // boucle principale (Serial.print en rafale pendant un déluge d'erreurs).

    // v34 : démarrage du lien ESP-NOW vers l'ESP32 secondaire - voir
    // espnow_setup() plus haut pour le détail.
    espnow_setup();

    // Consigne : rechargée depuis la NVS (survit à un reboot/reflash tant
    // que la partition NVS n'est pas effacée), sinon valeur par défaut 20°C.
    prefs.begin("daikin", false);
    g_consigne                = prefs.getFloat("consigne", 20.0f);
    g_vitesse_manuelle_active = prefs.getBool("vit_man_on", false);
    g_vitesse_manuelle        = prefs.getFloat("vit_man_val", 50.0f);
    g_volet_mode              = prefs.getUChar("volet_mode", VOLET_AUTO);

    // Premier affichage du dashboard au boot (avant la première lecture
    // SHT20 à 5s, pour éviter un écran vide pendant les premières secondes).
    update_dashboard_labels();
}

void custom_loop() {
    // v13 : fait avancer la machine à états de lecture SHT20 (non bloquante,
    // basée sur millis()) à chaque itération de la boucle principale
    // d'openHASP - donc dans le MÊME contexte que le driver tactile, ce qui
    // élimine l'accès concurrent non synchronisé au bus I2C partagé qui
    // existait avec l'ancienne tâche FreeRTOS séparée sht20_task().
    //
    // RÈGLE CRITIQUE (héritée de la v7, NE JAMAIS ENFREINDRE) : cette
    // fonction ne doit JAMAIS appeler update_dashboard_labels() ni
    // dispatch_text_line(). Un essai précédent qui le faisait a coïncidé
    // avec des redémarrages en boucle (ESPlogs 13). sht20_state_machine_tick()
    // se contente de mettre à jour des variables internes (g_temperature,
    // g_humidite, ...) - l'affichage reste exclusivement poussé par
    // custom_every_5seconds(), comme depuis la v8. espnow_tick() (v34,
    // remplace l'ancien can_tick() retire en v35) suit exactement la meme
    // regle : Serial.print() uniquement, jamais de dispatch depuis
    // custom_loop(). Le callback espnow_on_data_recv()/espnow_handle_packet()
    // (v36, appele de maniere asynchrone par la pile ESP-NOW, pas depuis
    // custom_loop() directement) suit la meme regle : il ne fait que
    // memoriser g_ambiance_temperature/g_ambiance_humidite, jamais d'appel
    // d'affichage.
    sht20_state_machine_tick();
    espnow_tick();
}

void custom_every_second() {
    // pas utilisé pour l'instant
}

// Exécutée dans la boucle principale d'openHASP (celle qui gère aussi
// l'écran/le tactile) - ne doit JAMAIS bloquer. Ne fait plus aucun accès
// I2C direct : elle se contente de publier l'état déjà lu par la machine à
// états SHT20 (sht20_state_machine_tick(), avancée dans custom_loop()) et
// de faire avancer les valeurs simulées.
void custom_every_5seconds() {
    // v13 : plus de spinlock nécessaire, même contexte que custom_loop().
    float temp_snapshot = g_temperature;
    float hum_snapshot  = g_humidite;

    if (!isnan(temp_snapshot) && !isnan(hum_snapshot)) {
        char pubbuf[16];
        snprintf(pubbuf, sizeof(pubbuf), "%.1f", temp_snapshot);
        dispatch_state_subtopic("temperature", pubbuf);

        snprintf(pubbuf, sizeof(pubbuf), "%.1f", hum_snapshot);
        dispatch_state_subtopic("humidite", pubbuf);
    }

#if SIMULATION_MODE
    // Vitesse ventilo simulée : oscille doucement entre 20% et 80% (onde
    // sinus lente sur millis(), rien à voir avec un vrai capteur/moteur).
    float phase = (float)(millis() % 60000) / 60000.0f * 2.0f * (float)PI;
    g_sim_vitesse = 50.0f + 30.0f * sinf(phase);

    // Programme de flux d'air simulé : change toutes les ~10s pour bien
    // voir le label bouger pendant le test.
    static uint32_t last_prog_change = 0;
    if (millis() - last_prog_change > 10000) {
        g_sim_prog_index = (g_sim_prog_index + 1) % SIM_PROGRAMMES_COUNT;
        last_prog_change = millis();
    }
#endif

    update_dashboard_labels();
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
    if (strcmp(subtopic, "p3b3") == 0) {
        // Sélecteur vitesse ventilo : options ["Auto","Manuel"] -> val 0 ou 1
        StaticJsonDocument<128> doc;
        if (deserializeJson(doc, payload) != DeserializationError::Ok) return;
        int val = doc["val"] | -1;
        if (val < 0) return;

        g_vitesse_manuelle_active = (val == 1);
        prefs.putBool("vit_man_on", g_vitesse_manuelle_active);
        Serial.printf("[custom] Mode vitesse ventilo -> %s\n", g_vitesse_manuelle_active ? "Manuel" : "Auto");
        update_dashboard_labels();

    } else if (strcmp(subtopic, "p3b9") == 0) {
        // Sélecteur position volet : options ["Auto","Fixe","Swing"] -> val 0/1/2
        StaticJsonDocument<128> doc;
        if (deserializeJson(doc, payload) != DeserializationError::Ok) return;
        int val = doc["val"] | -1;
        if (val < 0 || val > 2) return;

        g_volet_mode = (uint8_t)val;
        prefs.putUChar("volet_mode", g_volet_mode);
        Serial.printf("[custom] Position volet -> %u\n", g_volet_mode);
        update_dashboard_labels();

        // v34 : envoi immediat au secondaire par ESP-NOW, sans attendre le
        // prochain heartbeat (jusqu'a 2s) - un changement de mode volet doit
        // se sentir reactif, comme un appui physique.
        espnow_send_commande();
    }
}

// Ajoute nos valeurs au message de capteurs périodique d'openHASP
void custom_get_sensors(JsonDocument& doc) {
    // v13 : plus de spinlock nécessaire (lecture faite dans le même
    // contexte que l'écriture, cf custom_loop()/sht20_state_machine_tick()).
    float temp_snapshot    = g_temperature;
    float hum_snapshot     = g_humidite;
    bool  present_snapshot = g_sht20_present;

    JsonObject sensor = doc.createNestedObject(F("sht20"));
    sensor[F("temperature")] = temp_snapshot;
    sensor[F("humidite")]    = hum_snapshot;
    sensor[F("present")]     = present_snapshot;
}

// Reçoit les commandes routées vers "custom/<sous-topic>" - déclenchées soit
// par MQTT (hasp/<plate>/command/custom/<sous-topic>), soit localement par un
// bouton pages.jsonl avec "action":{"up":"custom/<sous-topic>=<valeur>"}.
//
// CONFIRMÉ le [test réel du 24/08] par lecture du code source officiel
// openHASP (dispatch_topic_payload() dans src/hasp/hasp_dispatch.cpp) : le
// routeur ne reconnaît PAS le mot "custom" comme commande - il teste si le
// topic COMMENCE PAR le préfixe littéral "custom/" (avec le slash), retire
// ces 7 premiers caractères, puis appelle custom_topic_payload() avec le
// RESTE du topic (déjà débarrassé du préfixe) comme paramètre `topic`. C'est
// donc bien `topic` qu'il faut tester ici, pas `payload` - et pages.jsonl doit
// écrire "custom/consigne_plus=1" (pas "custom consigne_plus"). Les logs
// ESPlogs 10/11 montraient exactement l'erreur inverse : "Command 'custom'
// not found => consigne_plus", preuve que le bouton atteignait bien le
// dispatcher mais avec la mauvaise syntaxe de topic.
//
// v10 - ANTI-REBOND (ESPlogs 22) : l'utilisateur a signalé qu'un seul appui
// sur "+" fait parfois monter la consigne de 2 crans au lieu d'un. Analyse du
// log : sur la séquence de "consigne_plus" reçus, deux paires consécutives
// sont espacées d'EXACTEMENT 264ms (76.551s->76.815s, puis 91.159s->91.423s,
// à la milliseconde près) alors que tous les autres écarts entre appuis
// réels vont de ~0.9s à plusieurs secondes. Un écart identique au ms près à
// deux moments différents ne peut pas être un double-appui humain (jamais
// aussi régulier) - c'est la signature d'un double événement généré par le
// driver tactile (rebond) en amont de ce fichier, pas un bug dans la logique
// consigne_plus/moins elle-même (chaque commande reçue est bien traitée
// correctement une seule fois). Fix : anti-rebond logiciel, ignore une
// commande identique à la précédente si elle arrive à moins de 300ms
// d'écart.
//
// v11 - ANTI-REBOND AMÉLIORÉ (ESPlogs 23) : v10 fonctionne bien sur les cas
// simples (le log confirme plusieurs "ignorée (rebond, 205-272ms...)" -
// preuve qu'elle attrape bien le rebond immédiat), MAIS l'utilisateur a
// signalé qu'en tapant 4-5 fois rapidement de suite, la consigne continue à
// grimper toute seule au-delà de ce qu'il a appuyé (jusqu'à 30°C en fin de
// test). Cause du trou dans v10 : le chrono n'était réarmé QUE sur une
// commande acceptée, jamais sur une commande ignorée. Or lors d'une rafale
// d'appuis rapprochés, un rebond "tardif" (~350-450ms après l'appui accepté,
// donc hors de la fenêtre de 300ms) se retrouvait comparé à un chrono resté
// figé sur l'appui accepté précédent, et passait pour un nouvel appui
// légitime. Fix : fenêtre glissante - le chrono est maintenant réarmé à
// CHAQUE occurrence de la même commande (acceptée OU ignorée), pas
// seulement les acceptées. Un rebond tardif qui arrive quand même dans les
// 400ms du dernier événement (accepté ou non) est donc lui aussi filtré, et
// toute la rafale de rebonds d'un même appui physique s'écrase en un seul
// appui compté - alors qu'un vrai appui suivant, séparé de plus de 400ms du
// dernier événement (rebond compris), redémarre une fenêtre fraîche et est
// bien accepté. Seuil remonté à 400ms (marge au-dessus des rebonds tardifs
// observés) - les appuis répétés volontaires les plus rapides observés dans
// les logs restent nettement au-dessus (~500ms+).
//
// v12 - SEUIL RENFORCÉ (retour terrain post-v11) : l'utilisateur précise que
// le phénomène n'est pas juste "1 ou 2 crans en trop" mais une consigne qui
// continue à grimper de 0.5 en 0.5 sur plusieurs secondes après UN SEUL
// appui sur "+" (le même test sur "-" ne reproduit rien). Ça ressemble
// moins à un simple rebond mécanique qu'à un vrai train d'événements répétés
// (éventuellement un "appui resté collé" côté driver tactile) qui peut durer
// plus longtemps que les 400ms de v11. Faute de log capturant précisément
// cet épisode (durée exacte, écart entre les crans en trop), je ne peux pas
// encore affiner le seuil avec la même précision qu'en v10/v11 - je monte
// donc le seuil à 2000ms par prudence (la fenêtre glissante veut dire que
// tant que les impulsions parasites arrivent à moins de 2s les unes des
// autres, tout le train s'écrase en 1 seul appui compté, quelle que soit sa
// durée totale). Contrepartie assumée : un vrai double-appui volontaire très
// rapide (moins de 2s d'écart) sera aussi ignoré - jugé acceptable pour une
// consigne de température (mieux vaut réappuyer une deuxième fois après 2s
// que risquer une dérive incontrôlée). À affiner avec un ESPlogs capturant
// l'épisode complet (un appui sur "+", laissé dériver) si le phénomène
// persiste malgré ce seuil.
//
// v14 (essai, ABANDONNÉ) - baissé un temps à 700ms suite à un retour
// utilisateur sur ESPlogs 27, mais réflexion faite : 2000ms protège très
// bien (aucune dérive sur ESPlogs 27) et le risque d'un pas en trop
// occasionnel à 700ms (rafales jusqu'à ~1.5s observées sur ce même log)
// n'était pas justifié tant que la propreté du signal tactile après v13
// n'est pas confirmée sur plus de tests.
//
// v15 - RETOUR À 2000ms, réduction PROGRESSIVE prévue : décision utilisateur
// de garder la marge de sécurité maximale pour l'instant, et de tester des
// seuils plus bas (500-700ms, voire moins) par étapes UNE FOIS le tactile
// confirmé stable sur plusieurs tests consécutifs post-v13 - plutôt que de
// baisser le seuil en même temps que d'autres changements non encore
// éprouvés sur la durée.
//
// v17 - RESPONSIVITÉ + FILET DE SÉCURITÉ SÉPARÉ (retour terrain : 2000ms jugé
// "pénible" pour des appuis rapprochés volontaires). ESPlogs 27/28/29 ont
// confirmé sur 3 tests consécutifs que le tactile reste stable (pas de
// dérive) mais peut encore produire des rafales de rebonds approchant 2s
// (1978ms, 1952ms observés) - baisser directement le seuil de debounce
// aurait donc réintroduit un vrai risque de rebonds non filtrés. Solution :
// séparer les deux rôles qu'assumait `COMMAND_DEBOUNCE_MS` à lui seul.
//   1) Anti-rebond immédiat, redescendu à 300ms (valeur d'origine v10,
//      couvre tous les rebonds serrés observés en pratique : 144-272ms) -
//      redonne une réponse quasi instantanée à un appui volontaire.
//   2) Filet de sécurité INDÉPENDANT : `burst_allow()` limite le nombre de
//      commandes ACCEPTÉES (donc déjà passées le filtre ci-dessus) sur une
//      fenêtre de temps, par famille de boutons (consigne +/- partagent un
//      compteur, vitesse manuelle +/- un autre). Même si des rebonds plus
//      espacés que 300ms passent le premier filtre, ce filet plafonne le
//      changement total possible en rafale (1.5°C / 3 pas pour la consigne,
//      sur 3s) - donc même dans le pire cas, plus de dérive incontrôlée
//      jusqu'à 30°C façon ESPlogs 23, juste un léger dépassement borné et
//      facilement corrigible.
//
// v21 - DEBOUNCE DESCENDU À 150ms, décision utilisateur EXPLICITE malgré un
// risque signalé et confirmé en connaissance de cause : sur ESPlogs 31/32/33
// (seuil 300ms), les rebonds observés (double-événement du driver tactile
// sur UN SEUL appui) tombent quasi tous entre 205 et 290ms - un seul cas à
// 125ms sur tout l'historique. À 150ms, la quasi-totalité de ces rebonds
// (205-290ms) NE sont plus filtrés et seront acceptés comme des appuis
// distincts - risque réel de recompter un seul appui plusieurs fois, comme
// avant le fix v10 (ESPlogs 22/23, dérive jusqu'à 30°C). Le filet de rafale
// (v19/v20, 6 pas/1s) et l'accélération du pas (v20) restent actifs et
// bornent quand même le pire cas final à CONSIGNE_MIN/MAX (5-30°C), mais la
// marge de protection contre un simple double-comptage est très réduite.
static const uint32_t COMMAND_DEBOUNCE_MS = 150;
static char     g_last_topic[32] = "";
static uint32_t g_last_topic_time = 0;

// v19 - réglages assouplis à la demande de l'utilisatrice suite à ESPlogs 31
// (plafond à 3 pas/3s jugé trop restrictif à l'usage réel des boutons +/-).
// Nouveau réglage : 6 pas / 1s. Pour la consigne, ça monte le pire cas de
// 1.5°C/3s (0.5°C/s) à 3.0°C/1s (3°C/s) - la vitesse de dérive max en cas de
// rafale de rebonds non filtrée est donc plus élevée qu'avant, mais reste
// bornée dans tous les cas par CONSIGNE_MIN/MAX (5-30°C) - impossible de
// sortir de cette plage quoi qu'il arrive. Fenêtre partagée avec la vitesse
// manuelle (même mécanisme) : 20%/3s devient 20%/1s pour elle aussi.
static const uint32_t BURST_WINDOW_MS        = 1000; // fenêtre du filet de sécurité
static const uint8_t  BURST_MAX_CONSIGNE     = 6;     // 6 pas de 0.5°C = 3.0°C max / fenêtre
static const uint8_t  BURST_MAX_VITESSE      = 4;     // 4 pas de 5% = 20% max / fenêtre

static uint32_t g_consigne_burst_start = 0;
static uint8_t  g_consigne_burst_count = 0;
static uint32_t g_vitesse_burst_start  = 0;
static uint8_t  g_vitesse_burst_count  = 0;

// Filet de sécurité indépendant du debounce : autorise au plus `max_count`
// commandes déjà acceptées par famille sur une fenêtre de `window_ms`. La
// fenêtre redémarre dès qu'elle est dépassée depuis son dernier départ (pas
// une fenêtre glissante par événement - plus simple, suffisant ici).
static bool burst_allow(uint32_t& window_start, uint8_t& count, uint32_t now,
                         uint32_t window_ms, uint8_t max_count) {
    if ((now - window_start) > window_ms) {
        window_start = now;
        count = 0;
    }
    if (count >= max_count) return false;
    count++;
    return true;
}

// v20 - ACCÉLÉRATION DU PAS SUR RAFALE D'APPUIS (retour ESPlogs 32 : "il
// faudrait pouvoir taper plus vite"). Analyse du log : le debounce 300ms est
// déjà à la limite physique du tactile (rebonds groupés 206-290ms, appuis
// volontaires les plus rapprochés à 309-353ms - quasiment plus de marge pour
// descendre le seuil sans recommencer à accepter des rebonds). Solution
// retenue par l'utilisatrice : plutôt que de rogner le debounce, faire
// grandir le pas au fil d'une série d'appuis rapprochés, pour atteindre la
// valeur cible avec moins d'appuis, sans toucher à la sécurité anti-rebond.
// Les 2 premiers appuis d'une série restent à CONSIGNE_STEP (0.5°C), à
// partir du 3e la série est jugée "rafale volontaire" et le pas passe à
// CONSIGNE_STEP_ACCEL (1.0°C) - la série se réinitialise si plus de
// ACCEL_RESET_MS s'écoulent depuis le dernier appui ACCEPTÉ (donc déjà passé
// le debounce ET le filet de rafale, jamais sur un rebond filtré).
// Conséquence sur le pire cas de dérive du filet de rafale v19 (6 pas/1s) :
// passe de 6x0.5=3.0°C à 2x0.5+4x1.0=5.0°C par fenêtre de 1s au pire cas -
// borné in fine par CONSIGNE_MIN/MAX (5-30°C) quoi qu'il arrive, mais marge
// de sécurité réduite en échange de la réactivité demandée.
static const uint32_t ACCEL_RESET_MS         = 1000; // au-delà, la série repart à 1
static const uint8_t  ACCEL_STREAK_THRESHOLD = 3;     // à partir du 3e appui consécutif rapproché
static const float    CONSIGNE_STEP_ACCEL    = 1.0f;  // pas élargi une fois la série lancée

static uint32_t g_consigne_streak_time  = 0;
static uint8_t  g_consigne_streak_count = 0;

// Retourne le pas à appliquer pour CET appui de consigne (déjà accepté par
// le debounce + le filet de rafale), en tenant compte de la série en cours.
static float consigne_step_for_streak(uint32_t now) {
    if ((now - g_consigne_streak_time) > ACCEL_RESET_MS) {
        g_consigne_streak_count = 0;
    }
    g_consigne_streak_count++;
    g_consigne_streak_time = now;
    if (g_consigne_streak_count >= ACCEL_STREAK_THRESHOLD) {
        Serial.printf("[custom] Consigne : pas accéléré (%.1f°C, %u-ème appui de la série)\n",
                      CONSIGNE_STEP_ACCEL, (unsigned)g_consigne_streak_count);
        return CONSIGNE_STEP_ACCEL;
    }
    return CONSIGNE_STEP;
}

void custom_topic_payload(const char* topic, const char* payload, uint8_t source) {
    (void)source;
    (void)payload;

    uint32_t now = millis();
    bool is_bounce = (strcmp(topic, g_last_topic) == 0) && ((now - g_last_topic_time) < COMMAND_DEBOUNCE_MS);
    uint32_t gap = now - g_last_topic_time; // pour le log, avant de réarmer le chrono

    // Fenêtre glissante : on réarme le chrono à CHAQUE occurrence (acceptée
    // ou rebond), pas seulement sur acceptation - voir commentaire v11.
    strncpy(g_last_topic, topic, sizeof(g_last_topic) - 1);
    g_last_topic[sizeof(g_last_topic) - 1] = '\0';
    g_last_topic_time = now;

    if (is_bounce) {
        Serial.printf("[custom] Commande '%s' ignorée (rebond, %lums après la précédente)\n",
                      topic, (unsigned long)gap);
        return;
    }

    Serial.printf("[custom] Commande reçue : %s\n", topic);

    if (strcmp(topic, "consigne_plus") == 0) {
        if (!burst_allow(g_consigne_burst_start, g_consigne_burst_count, now, BURST_WINDOW_MS, BURST_MAX_CONSIGNE)) {
            Serial.printf("[custom] Consigne : limite de sécurité de rafale atteinte (%u pas / %lums) - réessayer dans un instant\n",
                          (unsigned)BURST_MAX_CONSIGNE, (unsigned long)BURST_WINDOW_MS);
            return;
        }
        g_consigne += consigne_step_for_streak(now);
        if (g_consigne > CONSIGNE_MAX) g_consigne = CONSIGNE_MAX;
        prefs.putFloat("consigne", g_consigne);
        update_dashboard_labels();

    } else if (strcmp(topic, "consigne_moins") == 0) {
        if (!burst_allow(g_consigne_burst_start, g_consigne_burst_count, now, BURST_WINDOW_MS, BURST_MAX_CONSIGNE)) {
            Serial.printf("[custom] Consigne : limite de sécurité de rafale atteinte (%u pas / %lums) - réessayer dans un instant\n",
                          (unsigned)BURST_MAX_CONSIGNE, (unsigned long)BURST_WINDOW_MS);
            return;
        }
        g_consigne -= consigne_step_for_streak(now);
        if (g_consigne < CONSIGNE_MIN) g_consigne = CONSIGNE_MIN;
        prefs.putFloat("consigne", g_consigne);
        update_dashboard_labels();

    } else if (strcmp(topic, "vitesse_manuelle_plus") == 0) {
        if (!burst_allow(g_vitesse_burst_start, g_vitesse_burst_count, now, BURST_WINDOW_MS, BURST_MAX_VITESSE)) {
            Serial.printf("[custom] Vitesse manuelle : limite de sécurité de rafale atteinte (%u pas / %lums) - réessayer dans un instant\n",
                          (unsigned)BURST_MAX_VITESSE, (unsigned long)BURST_WINDOW_MS);
            return;
        }
        g_vitesse_manuelle += VITESSE_MANUELLE_STEP;
        if (g_vitesse_manuelle > VITESSE_MANUELLE_MAX) g_vitesse_manuelle = VITESSE_MANUELLE_MAX;
        prefs.putFloat("vit_man_val", g_vitesse_manuelle);
        update_dashboard_labels();

    } else if (strcmp(topic, "vitesse_manuelle_moins") == 0) {
        if (!burst_allow(g_vitesse_burst_start, g_vitesse_burst_count, now, BURST_WINDOW_MS, BURST_MAX_VITESSE)) {
            Serial.printf("[custom] Vitesse manuelle : limite de sécurité de rafale atteinte (%u pas / %lums) - réessayer dans un instant\n",
                          (unsigned)BURST_MAX_VITESSE, (unsigned long)BURST_WINDOW_MS);
            return;
        }
        g_vitesse_manuelle -= VITESSE_MANUELLE_STEP;
        if (g_vitesse_manuelle < VITESSE_MANUELLE_MIN) g_vitesse_manuelle = VITESSE_MANUELLE_MIN;
        prefs.putFloat("vit_man_val", g_vitesse_manuelle);
        update_dashboard_labels();

    } else if (strcmp(topic, "wifi_reset_confirm") == 0) {
        // Efface les identifiants WiFi stockés (NVS) et redémarre : openHASP
        // se retrouve sans réseau connu et rouvre son portail de config
        // (point d'accès + captive portal) au boot suivant - pas besoin de
        // reflasher pour changer de réseau WiFi.
        Serial.println(F("[custom] Réinitialisation WiFi demandée - redémarrage en mode config..."));
        delay(300);
        WiFi.disconnect(true, true);
        delay(300);
        ESP.restart();
    }
}
