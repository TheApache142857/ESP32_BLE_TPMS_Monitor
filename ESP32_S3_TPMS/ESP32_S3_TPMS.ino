/*
  =====================================================================
  Moniteur TPMS moto — Waveshare ESP32-S3-Touch-AMOLED-1.91
  =====================================================================

  Scanne en continu les capteurs de pression de pneus BLE (TPMS a
  visser sur la valve, nom "TPMS1_xxxxxx" etc.), laisse l'utilisateur
  associer un capteur a la roue AVANT et un a la roue ARRIERE via
  l'ecran tactile, memorise ce choix en flash (NVS), puis affiche en
  permanence pression / temperature / batterie des deux roues.

  PRINCIPE
    Ces capteurs TPMS ne necessitent aucune connexion BLE : ils
    diffusent leurs mesures dans leurs paquets d'advertising
    ("manufacturer data" de 18 octets, identifiant fabricant 0x0100) :
      octets  0-1  : 0x00 0x01 (identifiant fabricant)
      octets  2-7  : adresse du capteur (reprise de la MAC)
      octets  8-11 : pression en Pa, uint32 little-endian (/100000 = bar)
      octets 12-15 : temperature en centi-degC, int32 little-endian
      octet  16    : batterie en %
      octet  17    : drapeau d'alarme (perte de pression rapide)
    Un scan BLE passif/actif suffit donc, et plusieurs recepteurs
    peuvent ecouter les memes capteurs simultanement.

    NOTE : a l'arret prolonge, ces capteurs cessent d'emettre pour
    economiser leur pile ; ils se reveillent des que la pression varie
    (roulage). L'ecran affiche l'age de la derniere mesure recue.

  ECRANS (habillage facon ecrans de cockpit Airbus : fond noir, cadres
  fins carres, valeurs en AMBRE, unites et infos secondaires en CYAN,
  etats actifs en VERT, alertes en ROUGE ; le tout en B612, la police
  libre dessinee par Airbus pour ses cockpits - les valeurs en B612
  Mono, largeur fixe, comme sur les vrais afficheurs)
    - Ecran de demarrage : "AIR PINGOUIN / TPMS" + ligne d'autotest,
      pendant 3 s.
    - Ecran principal : deux panneaux AV / AR (pression en tres gros,
      temperature, batterie dans le coin). Un appui n'importe ou sur
      l'ecran ouvre l'ecran de selection.
    - Ecran d'alerte (master warning) : pression sous le seuil ou
      alarme fuite -> tout l'ecran clignote en rouge 5 s (appui =
      acquittement immediat) puis retour a l'ecran precedent, et la
      valeur fautive continue de clignoter tant que ca dure.
    - Ecran de selection : liste des capteurs TPMS detectes autour
      (valeurs en direct), boutons [AV] / [AR] sur chaque ligne pour
      associer le capteur a une roue (re-appui = dissociation). Le
      choix est sauve immediatement en NVS et survit aux redemarrages.

  MATERIEL (tout est integre a la carte, rien a cabler)
    - Ecran AMOLED 536x240 : QSPI, driver SH8601 (repris tel quel du
      projet precedent, memes pins : CS=6, CLK=47, D0=18, D1=7, D2=48,
      D3=5, RST=17).
    - Tactile FT3168 : I2C adresse 0x38, SDA=GPIO40, SCL=GPIO39, sans
      pins INT/RST (pins confirmes par le depot officiel
      waveshareteam/ESP32-S3-AMOLED-1.91, demo 03_LVGL_V8_Test).

  BIBLIOTHEQUES REQUISES
    - "lvgl" (kisvegabor) version 8.4.x, deja installee pour le projet
      precedent. IMPORTANT : recopiez le lv_conf.h fourni AVEC CE
      PROJET dans Arduino/libraries/ (a cote du dossier lvgl/, pas
      dedans) en ecrasant l'ancien (configuration generale de LVGL).
      Toutes les polices de l'interface sont fournies avec le sketch
      (fichiers font_*.c, generes par gen_lvgl_font.py depuis B612 /
      B612 Mono) : rien d'autre a installer.
    - BLE : rien a installer, la pile BLE (BLEDevice.h) est fournie
      avec le core ESP32 d'Espressif.

  CARTE (menu Outils)
    Memes reglages que le projet precedent (ESP32S3 Dev Module, PSRAM
    "OPI PSRAM", etc.) PLUS : "Partition Scheme" -> "Huge APP (3MB No
    OTA/1MB SPIFFS)". La pile BLE ajoute ~0,5 Mo au binaire, qui ne
    tient plus dans le schema de partition par defaut (1,2 Mo).

  REGLAGES UTILES CI-DESSOUS
    PRESSURE_LOW_FRONT_BAR / PRESSURE_LOW_REAR_BAR : seuils sous
    lesquels la pression s'affiche en rouge (valeurs a adapter aux
    preconisations de votre moto).
    SETTINGS_LOCK_PERMANENT : verrou anti-pluie des reglages (voir le
    bloc VERROU ANTI-PLUIE) : l'accelerometre embarque (QMI8658, sur le
    meme bus I2C que le tactile) detecte les vibrations du roulage et
    bloque l'acces a l'ecran de selection pendant le mouvement, pour
    que la pluie sur l'ecran tactile ne declenche rien. En option, le
    verrou peut rester actif apres l'arret (reglages accessibles
    uniquement entre le boot et le premier mouvement).
  =====================================================================
*/

#include <Wire.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_err.h"
#include "esp_log.h"

#include "lvgl.h"
#include "esp_lcd_sh8601.h"

// Polices generees dans ce dossier par gen_lvgl_font.py depuis B612 /
// B612 Mono, la police libre concue par Airbus pour ses ecrans de
// cockpit. Les valeurs utilisent la Mono (largeur fixe : les chiffres
// ne "sautent" pas a chaque rafraichissement, comme sur un vrai FMS).
LV_FONT_DECLARE(font_pressure_76);   // B612 Mono : chiffres seuls
LV_FONT_DECLARE(font_value_44);      // B612 Mono : chiffres + majuscules
LV_FONT_DECLARE(font_text_28);       // B612 : ASCII complet
LV_FONT_DECLARE(font_text_20);       // B612 : ASCII complet
LV_FONT_DECLARE(font_text_16);       // B612 : ASCII complet

// ---------------------- REGLAGES ----------------------
#define PRESSURE_LOW_FRONT_BAR 1.9f   // pression avant en-dessous de laquelle on passe en rouge
#define PRESSURE_LOW_REAR_BAR  2.2f   // idem arriere
#define DATA_STALE_MS  (3UL * 60UL * 1000UL)   // au-dela : valeurs grisees (capteur endormi ?)
#define SEEN_RECENT_MS (30UL * 1000UL)         // fenetre du compteur "capteurs a portee" de l'entete

// ---------------------- TACTILE FT3168 (I2C) ----------------------
#define TOUCH_I2C_SDA  40
#define TOUCH_I2C_SCL  39
#define TOUCH_I2C_ADDR 0x38

// ---------------------- ECRAN AMOLED (driver SH8601, QSPI) ----------------------
#define LCD_HOST SPI2_HOST
#define LCD_BIT_PER_PIXEL (16)

#define PIN_NUM_LCD_CS    (GPIO_NUM_6)
#define PIN_NUM_LCD_PCLK  (GPIO_NUM_47)
#define PIN_NUM_LCD_DATA0 (GPIO_NUM_18)
#define PIN_NUM_LCD_DATA1 (GPIO_NUM_7)
#define PIN_NUM_LCD_DATA2 (GPIO_NUM_48)
#define PIN_NUM_LCD_DATA3 (GPIO_NUM_5)
#define PIN_NUM_LCD_RST   (GPIO_NUM_17)

#define LCD_H_RES 536
#define LCD_V_RES 240

#define LVGL_BUF_HEIGHT        (LCD_V_RES / 4)
#define LVGL_TICK_PERIOD_MS    2
#define LVGL_TASK_MAX_DELAY_MS 500
#define LVGL_TASK_MIN_DELAY_MS 1
#define LVGL_TASK_STACK_SIZE   (6 * 1024)
#define LVGL_TASK_PRIORITY     2

static SemaphoreHandle_t lvgl_mux = NULL;

// ---------------------- DONNEES CAPTEURS ----------------------
// Rempli par le callback de scan BLE (tache Bluedroid), lu par loop()
// et par les callbacks d'evenements LVGL : tout acces passe par dataMux.
// Tableau en ajout seul (jamais reordonne), un index y reste donc
// valable toute la session.
#define MAX_DEVICES 12

struct TpmsDevice {
  char     mac[18];        // "aa:bb:cc:dd:ee:ff"
  char     name[24];       // nom annonce ("TPMS1_xxxxxx"), vide si non recu
  int      rssi;
  bool     hasData;        // au moins une trame au format TPMS decodee
  float    pressureBar;
  float    tempC;
  uint8_t  battPct;
  bool     alarm;
  uint32_t lastSeenMs;     // millis() de la derniere trame
};

static TpmsDevice devices[MAX_DEVICES];
static int deviceCount = 0;
static SemaphoreHandle_t dataMux = NULL;

// Roues : mac[0] == '\0' tant que la roue n'est pas associee.
// slot 0 = avant, slot 1 = arriere (ordre utilise partout).
static char slotMac[2][18] = { "", "" };
static const char *SLOT_NAMES[2] = { "FRONT", "REAR" };   // affiches a l'ecran et dans les logs
static const char *SLOT_NVS_KEYS[2] = { "front", "rear" };
static const float SLOT_LOW_BAR[2]  = { PRESSURE_LOW_FRONT_BAR, PRESSURE_LOW_REAR_BAR };

Preferences prefs;

// ---------------------- OBJETS UI ----------------------
static lv_obj_t *bootScreen = NULL;
static lv_obj_t *mainScreen = NULL;
static lv_obj_t *scanScreen = NULL;

// Ecran de demarrage affiche BOOT_DURATION_MS avant de passer a l'ecran
// principal (bascule geree dans loop()).
#define BOOT_DURATION_MS 3000
static bool bootDone = false;
static uint32_t bootStartMs = 0;

// ---------------------- ALERTE PRESSION (master warning) ----------------------
// Passage sous le seuil (ou alarme fuite) -> tout l'ecran clignote en
// rouge pendant ALERT_DURATION_MS puis retour a l'ecran precedent ; la
// valeur fautive continue de clignoter tant que la condition persiste.
// Un appui sur l'ecran d'alerte l'acquitte immediatement. Declenchement
// a verrou : pas de nouvelle alerte tant que la pression n'est pas
// repassee au-dessus du seuil (+ marge, pour eviter les oscillations
// autour de la limite).
#define ALERT_DURATION_MS      10000
#define ALERT_REARM_MARGIN_BAR 0.10f
static lv_obj_t *alertScreen = NULL;
static lv_obj_t *alertValueLabel = NULL;
static lv_obj_t *prevScreen = NULL;             // ecran a restaurer apres l'alerte
static uint32_t alertUntilMs = 0;               // 0 = pas d'alerte affichee
static bool alertLatched[2] = { false, false }; // alerte deja montree pour cette roue
static bool wheelBlink[2]   = { false, false }; // valeur en clignotement sur l'ecran principal
static bool blinkPhase = false;

// ---------------------- VERROU ANTI-PLUIE DES REGLAGES ----------------------
// L'accelerometre embarque (QMI8658, adresse 0x6B sur le meme bus I2C
// que le tactile) detecte les vibrations du roulage. Tant que ca bouge,
// l'appui sur l'ecran principal n'ouvre plus l'ecran de selection : des
// gouttes de pluie sur la dalle ne peuvent donc pas declencher de
// mauvaise manipulation (l'acquittement de l'alerte pression reste
// possible, il est sans consequence). Si l'ecran de selection etait
// ouvert au moment ou ca commence a bouger, retour automatique a
// l'ecran principal.
//
// SETTINGS_LOCK_PERMANENT :
//   0 -> les reglages redeviennent accessibles MOTION_UNLOCK_AFTER_MS
//        apres la derniere vibration (arret, moteur coupe) ;
//   1 -> les reglages ne sont accessibles qu'entre le boot et le tout
//        premier mouvement, puis restent verrouilles jusqu'au prochain
//        redemarrage (coupure contact) : c'est l'option la plus sure
//        sous la pluie, un arret au feu ne redonne jamais la main.
// Si le QMI8658 est absent/en panne, le verrou se desactive tout seul
// (les reglages restent accessibles).
#define SETTINGS_LOCK_PERMANENT 0
#define MOTION_UNLOCK_AFTER_MS  15000
#define MOTION_THRESHOLD_LSB    900   // sensibilite : delta d'accel brut (+/-2g -> 1g = 16384) entre 2 mesures a 200 ms
#define MOTION_SUSTAIN_SAMPLES  3     // mesures consecutives au-dessus du seuil avant de declarer "en mouvement"
                                      // (un simple appui sur le boitier ne fait qu'un pic isole, il ne verrouille pas)
#define QMI8658_I2C_ADDR 0x6B

static bool motionSensorOk = false;         // QMI8658 detecte et initialise
static bool motionEverDetected = false;
static uint32_t lastMotionMs = 0;
static lv_obj_t *lockMsgLabel = NULL;       // message "verrouille" sur l'ecran principal
static uint32_t lockMsgUntilMs = 0;

static bool settingsLocked(void) {
#if SETTINGS_LOCK_PERMANENT
  return motionEverDetected;
#else
  return motionEverDetected && (millis() - lastMotionMs < MOTION_UNLOCK_AFTER_MS);
#endif
}

struct WheelPanel {
  lv_obj_t *panel;
  lv_obj_t *pressure;   // valeur en tres gros (police custom 76)
  lv_obj_t *unit;       // "bar"
  lv_obj_t *temp;       // "27.5 C" (police custom 44)
  lv_obj_t *batt;       // icone + % en haut a droite
  lv_obj_t *age;        // n'apparait que si utile : "il y a 5 min" / alerte / "non associe"
};
static WheelPanel wheelPanels[2];

// Une ligne de la liste de l'ecran de selection par capteur detecte.
// Meme index que devices[] (les deux tableaux sont en ajout seul).
struct ScanRow {
  bool      used;
  lv_obj_t *row;
  lv_obj_t *info;
  lv_obj_t *btn[2];     // [AV] / [AR]
};
static ScanRow scanRows[MAX_DEVICES];
static lv_obj_t *scanList = NULL;
static lv_obj_t *scanEmptyLabel = NULL;

// ---------------------- COULEURS (conventions ecrans Airbus) ----------------------
#define COL_AMBER      0xffb000   // valeurs courantes (couleur dominante)
#define COL_CYAN       0x00e5e5   // unites et infos secondaires
#define COL_GREEN      0x00e000   // etats actifs (capteur associe), autotest
#define COL_RED        0xff2020   // alertes : pression basse, fuite, pile faible
#define COL_STALE      0x707070   // donnees perimees
#define COL_FRAME      0x545454   // cadres des panneaux et des lignes
#define COL_BTN_BORDER 0x8a8a8a   // bordure des boutons inactifs

/* =====================================================================
   ECRAN : init SH8601 + LVGL (repris tel quel du projet precedent)
   ===================================================================== */
static const sh8601_lcd_init_cmd_t lcd_init_cmds[] = {
  { 0x11, (uint8_t[]){ 0x00 }, 0, 120 },
  { 0x36, (uint8_t[]){ 0xF0 }, 1, 0 },
  { 0x3A, (uint8_t[]){ 0x55 }, 1, 0 },  // 16 bits RGB565
  { 0x2A, (uint8_t[]){ 0x00, 0x00, 0x02, 0x17 }, 4, 0 },
  { 0x2B, (uint8_t[]){ 0x00, 0x00, 0x00, 0xEF }, 4, 0 },
  { 0x51, (uint8_t[]){ 0x00 }, 1, 10 },
  { 0x29, (uint8_t[]){ 0x00 }, 0, 10 },
  { 0x51, (uint8_t[]){ 0xFF }, 1, 0 },
};

static bool notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx) {
  lv_disp_drv_t *disp_driver = (lv_disp_drv_t *)user_ctx;
  lv_disp_flush_ready(disp_driver);
  return false;
}

static void lvgl_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_map) {
  esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)drv->user_data;
  esp_lcd_panel_draw_bitmap(panel_handle, area->x1, area->y1, area->x2 + 1, area->y2 + 1, color_map);
}

static void lvgl_rounder_cb(lv_disp_drv_t *disp_drv, lv_area_t *area) {
  area->x1 = (area->x1 >> 1) << 1;
  area->y1 = (area->y1 >> 1) << 1;
  area->x2 = ((area->x2 >> 1) << 1) + 1;
  area->y2 = ((area->y2 >> 1) << 1) + 1;
}

static void increase_lvgl_tick(void *arg) {
  lv_tick_inc(LVGL_TICK_PERIOD_MS);
}

static bool lvgl_lock(int timeout_ms) {
  const TickType_t timeout_ticks = (timeout_ms == -1) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
  return xSemaphoreTake(lvgl_mux, timeout_ticks) == pdTRUE;
}

static void lvgl_unlock(void) {
  xSemaphoreGive(lvgl_mux);
}

// LVGL tourne sur sa propre tache FreeRTOS. ATTENTION : les callbacks
// d'evenements LVGL (boutons...) s'executent DANS cette tache, alors
// que le mutex est deja pris : ils ne doivent jamais appeler
// lvgl_lock() (deadlock), contrairement a loop().
static void lvgl_port_task(void *arg) {
  uint32_t task_delay_ms = LVGL_TASK_MAX_DELAY_MS;
  while (1) {
    if (lvgl_lock(-1)) {
      task_delay_ms = lv_timer_handler();
      lvgl_unlock();
    }
    if (task_delay_ms > LVGL_TASK_MAX_DELAY_MS) task_delay_ms = LVGL_TASK_MAX_DELAY_MS;
    else if (task_delay_ms < LVGL_TASK_MIN_DELAY_MS) task_delay_ms = LVGL_TASK_MIN_DELAY_MS;
    vTaskDelay(pdMS_TO_TICKS(task_delay_ms));
  }
}

/* =====================================================================
   BUS I2C PARTAGE : tactile FT3168 (0x38) + accelerometre QMI8658
   (0x6B) sur les memes pins. REGLE ANTI-COLLISION : tout acces au bus
   se fait depuis la tache LVGL uniquement (tactile via le callback
   d'entree, accelerometre via un timer LVGL), donc aucune concurrence
   possible sans avoir besoin d'un mutex dedie.
   ===================================================================== */
static bool i2cReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

static bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static void initTouch(void) {
  Wire.begin(TOUCH_I2C_SDA, TOUCH_I2C_SCL, 300000);
  i2cWriteReg(TOUCH_I2C_ADDR, 0x00, 0x00);   // mode normal
}

// Accelerometre : init minimale (accel seul, +/-2g). En cas d'absence
// (WHO_AM_I != 0x05), le verrou anti-pluie reste simplement inactif.
static void initMotionSensor(void) {
  uint8_t id = 0;
  if (!i2cReadRegs(QMI8658_I2C_ADDR, 0x00, &id, 1) || id != 0x05) {
    Serial.printf("QMI8658 introuvable (WHO_AM_I=0x%02X) : verrou anti-pluie desactive\n", id);
    return;
  }
  i2cWriteReg(QMI8658_I2C_ADDR, 0x02, 0x40);  // CTRL1 : auto-increment des adresses
  i2cWriteReg(QMI8658_I2C_ADDR, 0x03, 0x06);  // CTRL2 : accel +/-2g, ODR ~224 Hz
  i2cWriteReg(QMI8658_I2C_ADDR, 0x08, 0x01);  // CTRL7 : accel actif (gyro coupe)
  delay(10);
  motionSensorOk = true;
  Serial.println("QMI8658 pret : verrou anti-pluie arme");
}

// Timer LVGL (200 ms, tache LVGL -> meme tache que le tactile, voir la
// regle anti-collision ci-dessus). Detection par delta entre deux
// lectures successives : insensible a l'orientation du boitier, et un
// pic isole (appui sur le boitier) ne suffit pas, il faut
// MOTION_SUSTAIN_SAMPLES mesures agitees d'affilee (vibrations du
// moteur/roulage).
static void motionTimerCb(lv_timer_t *timer) {
  // Expiration du message "verrouille" affiche par openScanScreenEvent
  if (lockMsgUntilMs && (int32_t)(millis() - lockMsgUntilMs) >= 0) {
    lv_obj_add_flag(lockMsgLabel, LV_OBJ_FLAG_HIDDEN);
    lockMsgUntilMs = 0;
  }

  if (!motionSensorOk) return;
  uint8_t raw[6];
  if (!i2cReadRegs(QMI8658_I2C_ADDR, 0x35, raw, 6)) return;   // AX_L..AZ_H
  int16_t a[3] = {
    (int16_t)(raw[0] | (raw[1] << 8)),
    (int16_t)(raw[2] | (raw[3] << 8)),
    (int16_t)(raw[4] | (raw[5] << 8)),
  };

  static int16_t last[3];
  static bool firstSample = true;
  static int overCount = 0;
  if (firstSample) {
    firstSample = false;
    memcpy(last, a, sizeof(last));
    return;
  }
  uint32_t delta = (uint32_t)abs(a[0] - last[0]) + abs(a[1] - last[1]) + abs(a[2] - last[2]);
  memcpy(last, a, sizeof(last));

  if (delta > MOTION_THRESHOLD_LSB) {
    if (overCount < 1000) overCount++;
  } else {
    overCount = 0;
  }
  if (overCount >= MOTION_SUSTAIN_SAMPLES) {
    lastMotionMs = millis();
    motionEverDetected = true;
    // En mouvement, on ne laisse pas l'ecran de selection ouvert : la
    // pluie pourrait appuyer sur les boutons FRONT/REAR.
    if (lv_scr_act() == scanScreen) lv_scr_load(mainScreen);
  }
}

// Conversion coordonnees brutes -> ecran paysage 536x240 : reprise a
// l'identique de la demo Waveshare (l'axe court est inverse).
static bool readTouchPoint(uint16_t *x, uint16_t *y) {
  uint8_t points = 0;
  if (!i2cReadRegs(TOUCH_I2C_ADDR, 0x02, &points, 1) || points == 0) return false;
  uint8_t buf[4];
  if (!i2cReadRegs(TOUCH_I2C_ADDR, 0x03, buf, 4)) return false;
  uint16_t rawY = (((uint16_t)buf[0] & 0x0F) << 8) | buf[1];
  uint16_t rawX = (((uint16_t)buf[2] & 0x0F) << 8) | buf[3];
  if (rawX > LCD_H_RES - 1) rawX = LCD_H_RES - 1;
  if (rawY > LCD_V_RES - 1) rawY = LCD_V_RES - 1;
  *x = rawX;
  *y = (LCD_V_RES - 1) - rawY;
  return true;
}

static void touchpad_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data) {
  static uint16_t lastX = 0, lastY = 0;
  uint16_t x, y;
  if (readTouchPoint(&x, &y)) {
    lastX = x;
    lastY = y;
    data->state = LV_INDEV_STATE_PRESSED;
  } else {
    data->state = LV_INDEV_STATE_RELEASED;
  }
  data->point.x = lastX;   // LVGL veut les dernieres coordonnees aussi au relacher
  data->point.y = lastY;
}

void initDisplay() {
  ESP_LOGI("init", "Initialisation bus SPI (QSPI)");
  const spi_bus_config_t buscfg = SH8601_PANEL_BUS_QSPI_CONFIG(
    PIN_NUM_LCD_PCLK, PIN_NUM_LCD_DATA0, PIN_NUM_LCD_DATA1, PIN_NUM_LCD_DATA2, PIN_NUM_LCD_DATA3,
    LCD_H_RES * LCD_V_RES * LCD_BIT_PER_PIXEL / 8);
  ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

  static lv_disp_drv_t disp_drv;
  esp_lcd_panel_io_handle_t io_handle = NULL;
  const esp_lcd_panel_io_spi_config_t io_config = SH8601_PANEL_IO_QSPI_CONFIG(PIN_NUM_LCD_CS, notify_lvgl_flush_ready, &disp_drv);
  sh8601_vendor_config_t vendor_config = {
    .init_cmds = lcd_init_cmds,
    .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
    .flags = { .use_qspi_interface = 1 },
  };
  ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io_handle));

  esp_lcd_panel_handle_t panel_handle = NULL;
  const esp_lcd_panel_dev_config_t panel_config = {
    .reset_gpio_num = PIN_NUM_LCD_RST,
    .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
    .bits_per_pixel = LCD_BIT_PER_PIXEL,
    .vendor_config = &vendor_config,
  };
  ESP_ERROR_CHECK(esp_lcd_new_panel_sh8601(io_handle, &panel_config, &panel_handle));
  ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
  ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
  ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

  lv_init();
  static lv_disp_draw_buf_t disp_buf;
  lv_color_t *buf1 = (lv_color_t *)heap_caps_malloc(LCD_H_RES * LVGL_BUF_HEIGHT * sizeof(lv_color_t), MALLOC_CAP_DMA);
  lv_color_t *buf2 = (lv_color_t *)heap_caps_malloc(LCD_H_RES * LVGL_BUF_HEIGHT * sizeof(lv_color_t), MALLOC_CAP_DMA);
  assert(buf1 && buf2);
  lv_disp_draw_buf_init(&disp_buf, buf1, buf2, LCD_H_RES * LVGL_BUF_HEIGHT);

  lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res    = LCD_H_RES;
  disp_drv.ver_res    = LCD_V_RES;
  disp_drv.flush_cb   = lvgl_flush_cb;
  disp_drv.rounder_cb = lvgl_rounder_cb;
  disp_drv.draw_buf   = &disp_buf;
  disp_drv.user_data  = panel_handle;
  lv_disp_drv_register(&disp_drv);

  // Peripherique d'entree pointeur -> tactile FT3168
  static lv_indev_drv_t indev_drv;
  lv_indev_drv_init(&indev_drv);
  indev_drv.type    = LV_INDEV_TYPE_POINTER;
  indev_drv.read_cb = touchpad_read_cb;
  lv_indev_drv_register(&indev_drv);

  const esp_timer_create_args_t lvgl_tick_timer_args = { .callback = &increase_lvgl_tick, .name = "lvgl_tick" };
  esp_timer_handle_t lvgl_tick_timer = NULL;
  ESP_ERROR_CHECK(esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_tick_timer, LVGL_TICK_PERIOD_MS * 1000));

  lvgl_mux = xSemaphoreCreateMutex();
  assert(lvgl_mux);
  xTaskCreate(lvgl_port_task, "LVGL", LVGL_TASK_STACK_SIZE, NULL, LVGL_TASK_PRIORITY, NULL);
}

/* =====================================================================
   SCAN BLE : la pile Bluedroid appelle onResult() pour chaque paquet
   d'advertising recu (doublons inclus, pour rafraichir les valeurs a
   chaque emission du capteur). Une tache dediee relance le scan en
   boucle par tranches de 5 s et purge la liste interne de la pile
   entre deux tranches pour ne pas accumuler de memoire.
   ===================================================================== */
static BLEScan *pBLEScan = NULL;

// Decode la manufacturer data au format TPMS decrit en tete de fichier.
static bool parseTpmsPayload(const uint8_t *d, size_t len, float *bar, float *degC, uint8_t *batt, bool *alarm) {
  if (len != 18 || d[0] != 0x00 || d[1] != 0x01) return false;
  uint32_t p = (uint32_t)d[8] | ((uint32_t)d[9] << 8) | ((uint32_t)d[10] << 16) | ((uint32_t)d[11] << 24);
  int32_t  t = (int32_t)((uint32_t)d[12] | ((uint32_t)d[13] << 8) | ((uint32_t)d[14] << 16) | ((uint32_t)d[15] << 24));
  *bar   = (float)p / 100000.0f;
  *degC  = (float)t / 100.0f;
  *batt  = (d[16] <= 100) ? d[16] : 100;
  *alarm = (d[17] != 0);
  return true;
}

class TpmsScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  // Tourne dans la tache Bluedroid : on se contente de decoder et de
  // copier dans devices[] sous mutex, aucune operation UI ici.
  void onResult(BLEAdvertisedDevice adv) override {
    // auto : le type retourne differe entre versions du core ESP32
    // (std::string en 2.x, String en 3.x) mais les deux offrent
    // length() et c_str().
    auto mfd  = adv.getManufacturerData();
    auto name = adv.getName();
    const uint8_t *d = (const uint8_t *)mfd.c_str();

    float bar = 0, degC = 0;
    uint8_t batt = 0;
    bool alarm = false;
    bool decoded  = parseTpmsPayload(d, mfd.length(), &bar, &degC, &batt, &alarm);
    bool nameTpms = (strncmp(name.c_str(), "TPMS", 4) == 0);
    if (!decoded && !nameTpms) return;   // pas un capteur TPMS

    auto addr = adv.getAddress().toString();

    if (xSemaphoreTake(dataMux, pdMS_TO_TICKS(50)) != pdTRUE) return;
    int idx = -1;
    for (int i = 0; i < deviceCount; i++) {
      if (strcmp(devices[i].mac, addr.c_str()) == 0) { idx = i; break; }
    }
    if (idx < 0) {
      if (deviceCount >= MAX_DEVICES) { xSemaphoreGive(dataMux); return; }
      idx = deviceCount++;
      memset(&devices[idx], 0, sizeof(devices[idx]));
      strlcpy(devices[idx].mac, addr.c_str(), sizeof(devices[idx].mac));
      Serial.printf("New TPMS sensor: %s (%s)\n", addr.c_str(), name.c_str());
    }
    TpmsDevice &dev = devices[idx];
    if (name.length() > 0) strlcpy(dev.name, name.c_str(), sizeof(dev.name));
    dev.rssi = adv.getRSSI();
    dev.lastSeenMs = millis();
    if (decoded) {
      dev.hasData     = true;
      dev.pressureBar = bar;
      dev.tempC       = degC;
      dev.battPct     = batt;
      dev.alarm       = alarm;
    }
    xSemaphoreGive(dataMux);
  }
};

static void bleScanTask(void *arg) {
  while (1) {
    // start() bloque pendant la duree du scan puis rend la main : la
    // valeur de retour est volontairement ignoree (son type a change
    // entre les versions du core, et les resultats nous arrivent deja
    // via onResult()).
    pBLEScan->start(5, false);
    pBLEScan->clearResults();
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

static void initBLE(void) {
  BLEDevice::init("");
  pBLEScan = BLEDevice::getScan();
  static TpmsScanCallbacks scanCallbacks;
  // wantDuplicates=true : on veut CHAQUE trame, c'est notre flux de mesures.
  pBLEScan->setAdvertisedDeviceCallbacks(&scanCallbacks, true);
  // Scan actif : demande la "scan response" qui contient le nom du capteur.
  pBLEScan->setActiveScan(true);
  pBLEScan->setInterval(100);
  pBLEScan->setWindow(99);
  xTaskCreate(bleScanTask, "BLEscan", 4096, NULL, 1, NULL);
}

/* =====================================================================
   PERSISTANCE : l'association roue <-> capteur survit au redemarrage.
   ===================================================================== */
static void loadSlots(void) {
  prefs.begin("tpms", false);
  for (int s = 0; s < 2; s++) {
    String mac = prefs.getString(SLOT_NVS_KEYS[s], "");
    strlcpy(slotMac[s], mac.c_str(), sizeof(slotMac[s]));
    if (slotMac[s][0]) Serial.printf("%s wheel assigned to %s\n", SLOT_NAMES[s], slotMac[s]);
  }
}

static void saveSlot(int s) {
  prefs.putString(SLOT_NVS_KEYS[s], slotMac[s]);
}

/* =====================================================================
   UI : construction des deux ecrans.
   Textes sans accents : les polices Montserrat de LVGL ne couvrent que
   l'ASCII par defaut.
   ===================================================================== */
static void openScanScreenEvent(lv_event_t *e);
static void backButtonEvent(lv_event_t *e);
static void assignButtonEvent(lv_event_t *e);
static void alertDismissEvent(lv_event_t *e);
static void refreshAssignButtons(void);

// Ecran de demarrage : livree "AIR PINGOUIN TPMS" + ligne d'autotest,
// comme la page de self-test des afficheurs Airbus.
static void buildBootScreen(void) {
  bootScreen = lv_scr_act();
  lv_obj_set_style_bg_color(bootScreen, lv_color_black(), 0);

  lv_obj_t *airline = lv_label_create(bootScreen);
  lv_label_set_text(airline, "AIR PINGOUIN");
  lv_obj_set_style_text_color(airline, lv_color_white(), 0);
  lv_obj_set_style_text_font(airline, &font_value_44, 0);
  lv_obj_align(airline, LV_ALIGN_CENTER, 0, -42);

  lv_obj_t *sys = lv_label_create(bootScreen);
  lv_label_set_text(sys, "TPMS");
  lv_obj_set_style_text_color(sys, lv_color_hex(COL_AMBER), 0);
  lv_obj_set_style_text_font(sys, &font_value_44, 0);
  lv_obj_align(sys, LV_ALIGN_CENTER, 0, 16);

  lv_obj_t *test = lv_label_create(bootScreen);
  lv_label_set_text(test, "SELF TEST IN PROGRESS  (MAX 3 SECONDS)");
  lv_obj_set_style_text_color(test, lv_color_hex(COL_GREEN), 0);
  lv_obj_set_style_text_font(test, &font_text_16, 0);
  lv_obj_align(test, LV_ALIGN_BOTTOM_MID, 0, -14);
}

// Ecran d'alerte plein ecran : le fond alterne rouge/noir (voir
// blinkTimerCb), textes blancs lisibles dans les deux phases.
static void buildAlertScreen(void) {
  alertScreen = lv_obj_create(NULL);
  lv_obj_set_style_bg_color(alertScreen, lv_color_hex(0xb00000), 0);
  lv_obj_clear_flag(alertScreen, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_event_cb(alertScreen, alertDismissEvent, LV_EVENT_CLICKED, NULL);

  lv_obj_t *title = lv_label_create(alertScreen);
  lv_label_set_text(title, "LOW TIRE PRESSURE");
  lv_obj_set_style_text_color(title, lv_color_white(), 0);
  lv_obj_set_style_text_font(title, &font_value_44, 0);
  lv_obj_align(title, LV_ALIGN_CENTER, 0, -52);

  alertValueLabel = lv_label_create(alertScreen);
  lv_label_set_text(alertValueLabel, "");
  lv_obj_set_style_text_color(alertValueLabel, lv_color_white(), 0);
  lv_obj_set_style_text_font(alertValueLabel, &font_value_44, 0);
  lv_obj_set_style_text_align(alertValueLabel, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_align(alertValueLabel, LV_ALIGN_CENTER, 0, 20);

  lv_obj_t *ack = lv_label_create(alertScreen);
  lv_label_set_text(ack, "TAP TO ACKNOWLEDGE");
  lv_obj_set_style_text_color(ack, lv_color_white(), 0);
  lv_obj_set_style_text_font(ack, &font_text_16, 0);
  lv_obj_align(ack, LV_ALIGN_BOTTOM_MID, 0, -10);
}

// Timer LVGL (tourne dans la tache LVGL, mutex deja detenu) : fait
// clignoter le fond de l'ecran d'alerte et les valeurs de pression
// encore en defaut apres l'alerte.
static void blinkTimerCb(lv_timer_t *timer) {
  blinkPhase = !blinkPhase;
  for (int s = 0; s < 2; s++) {
    if (wheelPanels[s].pressure) {
      lv_obj_set_style_text_opa(wheelPanels[s].pressure,
                                (wheelBlink[s] && !blinkPhase) ? LV_OPA_TRANSP : LV_OPA_COVER, 0);
    }
  }
  if (alertUntilMs && alertScreen) {
    lv_obj_set_style_bg_color(alertScreen, blinkPhase ? lv_color_hex(0xb00000) : lv_color_black(), 0);
  }
}

static void buildMainScreen(void) {
  mainScreen = lv_obj_create(NULL);   // charge apres l'ecran de demarrage
  lv_obj_set_style_bg_color(mainScreen, lv_color_black(), 0);

  // Plus de barre superieure : toute la surface de l'ecran principal
  // est tactile et ouvre l'ecran de selection. Les panneaux et leurs
  // conteneurs sont rendus "non cliquables" pour laisser l'appui
  // traverser jusqu'a l'ecran.
  lv_obj_add_event_cb(mainScreen, openScanScreenEvent, LV_EVENT_CLICKED, NULL);

  for (int s = 0; s < 2; s++) {
    WheelPanel &wp = wheelPanels[s];
    wp.panel = lv_obj_create(mainScreen);
    lv_obj_set_size(wp.panel, 254, 228);
    lv_obj_set_pos(wp.panel, (s == 0) ? 8 : 274, 6);
    lv_obj_set_style_bg_color(wp.panel, lv_color_black(), 0);
    lv_obj_set_style_border_color(wp.panel, lv_color_hex(COL_FRAME), 0);
    lv_obj_set_style_border_width(wp.panel, 1, 0);
    lv_obj_set_style_radius(wp.panel, 0, 0);
    lv_obj_set_style_pad_all(wp.panel, 8, 0);
    lv_obj_clear_flag(wp.panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(wp.panel, LV_OBJ_FLAG_CLICKABLE);

    // Titre compact dans le coin, batterie dans l'autre : tout le
    // centre du panneau reste pour la pression et la temperature.
    lv_obj_t *t = lv_label_create(wp.panel);
    lv_label_set_text(t, SLOT_NAMES[s]);
    lv_obj_set_style_text_color(t, lv_color_white(), 0);
    lv_obj_set_style_text_font(t, &font_text_20, 0);
    lv_obj_align(t, LV_ALIGN_TOP_LEFT, 4, 0);

    wp.batt = lv_label_create(wp.panel);
    lv_label_set_text(wp.batt, "");
    lv_label_set_recolor(wp.batt, true);   // "BATT" blanc + valeur ambre dans un seul label
    lv_obj_set_style_text_color(wp.batt, lv_color_white(), 0);
    lv_obj_set_style_text_font(wp.batt, &font_text_20, 0);
    lv_obj_align(wp.batt, LV_ALIGN_TOP_RIGHT, -4, 0);

    // Valeur + unite groupees dans un conteneur flex pour rester
    // centrees ensemble quand la largeur du texte change.
    lv_obj_t *cont = lv_obj_create(wp.panel);
    lv_obj_set_size(cont, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(cont, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(cont, 0, 0);
    lv_obj_set_style_pad_all(cont, 0, 0);
    lv_obj_clear_flag(cont, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(cont, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cont, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    lv_obj_set_style_pad_column(cont, 6, 0);
    lv_obj_align(cont, LV_ALIGN_CENTER, 0, -22);
    lv_obj_clear_flag(cont, LV_OBJ_FLAG_CLICKABLE);

    wp.pressure = lv_label_create(cont);
    lv_label_set_text(wp.pressure, "-.--");
    lv_obj_set_style_text_color(wp.pressure, lv_color_hex(COL_STALE), 0);
    lv_obj_set_style_text_font(wp.pressure, &font_pressure_76, 0);

    wp.unit = lv_label_create(cont);
    lv_label_set_text(wp.unit, "BAR");
    lv_obj_set_style_text_color(wp.unit, lv_color_hex(COL_CYAN), 0);   // unites en cyan, facon ECAM
    lv_obj_set_style_text_font(wp.unit, &font_text_28, 0);
    lv_obj_set_style_pad_bottom(wp.unit, 12, 0);   // cale "BAR" sur la ligne de base des chiffres

    wp.temp = lv_label_create(wp.panel);
    lv_label_set_text(wp.temp, "");
    lv_obj_set_style_text_color(wp.temp, lv_color_hex(COL_AMBER), 0);
    lv_obj_set_style_text_font(wp.temp, &font_value_44, 0);
    lv_obj_align(wp.temp, LV_ALIGN_CENTER, 0, 58);

    wp.age = lv_label_create(wp.panel);
    lv_label_set_text(wp.age, "");
    lv_obj_set_style_text_color(wp.age, lv_color_hex(COL_CYAN), 0);
    lv_obj_set_style_text_font(wp.age, &font_text_20, 0);
    lv_obj_align(wp.age, LV_ALIGN_BOTTOM_MID, 0, 0);
  }

  // Message du verrou anti-pluie (masque par defaut), affiche 2,5 s
  // quand on touche l'ecran alors que les reglages sont verrouilles.
  lockMsgLabel = lv_label_create(mainScreen);
#if SETTINGS_LOCK_PERMANENT
  lv_label_set_text(lockMsgLabel, "SETTINGS LOCKED - RESTART TO ACCESS");
#else
  lv_label_set_text(lockMsgLabel, "SETTINGS LOCKED WHILE MOVING");
#endif
  lv_obj_set_style_text_color(lockMsgLabel, lv_color_hex(COL_AMBER), 0);
  lv_obj_set_style_text_font(lockMsgLabel, &font_text_20, 0);
  lv_obj_set_style_bg_color(lockMsgLabel, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(lockMsgLabel, LV_OPA_COVER, 0);
  lv_obj_set_style_pad_all(lockMsgLabel, 8, 0);
  lv_obj_align(lockMsgLabel, LV_ALIGN_BOTTOM_MID, 0, -8);
  lv_obj_add_flag(lockMsgLabel, LV_OBJ_FLAG_HIDDEN);
}

static void buildScanScreen(void) {
  scanScreen = lv_obj_create(NULL);
  lv_obj_set_style_bg_color(scanScreen, lv_color_black(), 0);

  lv_obj_t *back = lv_btn_create(scanScreen);
  lv_obj_set_size(back, 128, 42);
  lv_obj_align(back, LV_ALIGN_TOP_LEFT, 8, 4);
  lv_obj_set_style_bg_color(back, lv_color_black(), 0);
  lv_obj_set_style_bg_color(back, lv_color_hex(0x303030), LV_STATE_PRESSED);
  lv_obj_set_style_border_color(back, lv_color_hex(COL_BTN_BORDER), 0);
  lv_obj_set_style_border_width(back, 2, 0);
  lv_obj_set_style_radius(back, 0, 0);
  lv_obj_add_event_cb(back, backButtonEvent, LV_EVENT_CLICKED, NULL);
  lv_obj_t *backLbl = lv_label_create(back);
  lv_label_set_text(backLbl, "< RETURN");
  lv_obj_set_style_text_color(backLbl, lv_color_white(), 0);
  lv_obj_set_style_text_font(backLbl, &font_text_20, 0);
  lv_obj_center(backLbl);

  lv_obj_t *title = lv_label_create(scanScreen);
  lv_label_set_text(title, "SENSOR SELECT");
  lv_obj_set_style_text_color(title, lv_color_white(), 0);
  lv_obj_set_style_text_font(title, &font_text_20, 0);
  lv_obj_align(title, LV_ALIGN_TOP_LEFT, 150, 13);

  scanList = lv_obj_create(scanScreen);
  lv_obj_set_size(scanList, 528, 186);
  lv_obj_set_pos(scanList, 4, 50);
  lv_obj_set_style_bg_opa(scanList, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(scanList, 0, 0);
  lv_obj_set_style_pad_all(scanList, 2, 0);
  lv_obj_set_style_pad_row(scanList, 8, 0);
  lv_obj_set_flex_flow(scanList, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_scroll_dir(scanList, LV_DIR_VER);

  scanEmptyLabel = lv_label_create(scanList);
  lv_label_set_text(scanEmptyLabel, "SCANNING...\n\nBring the unit close to the wheels or change\ntire pressure to wake the sensors up.");
  lv_obj_set_style_text_color(scanEmptyLabel, lv_color_hex(COL_GREEN), 0);
  lv_obj_set_style_text_font(scanEmptyLabel, &font_text_20, 0);
}

// Cree la ligne de liste du capteur d'index idx (appele sous mutex LVGL).
static void createScanRow(int idx) {
  ScanRow &r = scanRows[idx];
  lv_obj_add_flag(scanEmptyLabel, LV_OBJ_FLAG_HIDDEN);

  r.row = lv_obj_create(scanList);
  lv_obj_set_size(r.row, LV_PCT(100), 68);
  lv_obj_set_style_bg_color(r.row, lv_color_black(), 0);
  lv_obj_set_style_border_color(r.row, lv_color_hex(COL_FRAME), 0);
  lv_obj_set_style_border_width(r.row, 1, 0);
  lv_obj_set_style_radius(r.row, 0, 0);
  lv_obj_set_style_pad_all(r.row, 8, 0);
  lv_obj_set_style_pad_column(r.row, 10, 0);
  lv_obj_clear_flag(r.row, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_flex_flow(r.row, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(r.row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

  r.info = lv_label_create(r.row);
  lv_label_set_text(r.info, "");
  lv_label_set_recolor(r.info, true);   // nom en blanc, valeurs en ambre, RSSI en cyan
  lv_obj_set_style_text_color(r.info, lv_color_white(), 0);
  lv_obj_set_style_text_font(r.info, &font_text_16, 0);
  lv_obj_set_style_text_line_space(r.info, 4, 0);
  lv_obj_set_flex_grow(r.info, 1);

  static const char *btnTexts[2] = { "FRONT", "REAR" };
  for (int s = 0; s < 2; s++) {
    r.btn[s] = lv_btn_create(r.row);
    lv_obj_set_size(r.btn[s], 86, 52);
    // Style "cockpit" : fond noir, cadre gris ; capteur associe ->
    // cadre et texte verts (le label herite de la couleur du bouton).
    lv_obj_set_style_bg_color(r.btn[s], lv_color_black(), 0);
    lv_obj_set_style_bg_color(r.btn[s], lv_color_hex(0x303030), LV_STATE_PRESSED);
    lv_obj_set_style_border_color(r.btn[s], lv_color_hex(COL_BTN_BORDER), 0);
    lv_obj_set_style_border_width(r.btn[s], 2, 0);
    lv_obj_set_style_radius(r.btn[s], 0, 0);
    lv_obj_set_style_text_color(r.btn[s], lv_color_white(), 0);
    lv_obj_set_style_border_color(r.btn[s], lv_color_hex(COL_GREEN), LV_STATE_CHECKED);
    lv_obj_set_style_text_color(r.btn[s], lv_color_hex(COL_GREEN), LV_STATE_CHECKED);
    lv_obj_set_style_text_font(r.btn[s], &font_text_20, 0);
    // user_data encode index capteur + roue : (idx << 1) | roue
    lv_obj_add_event_cb(r.btn[s], assignButtonEvent, LV_EVENT_CLICKED, (void *)(intptr_t)((idx << 1) | s));
    lv_obj_t *l = lv_label_create(r.btn[s]);
    lv_label_set_text(l, btnTexts[s]);
    lv_obj_center(l);
  }

  r.used = true;
  refreshAssignButtons();
}

// Reflete slotMac[] sur l'etat "coche" des boutons AV/AR de toutes les
// lignes. Appele avec le mutex LVGL deja detenu (tache LVGL ou loop).
static void refreshAssignButtons(void) {
  char macs[2][18];
  xSemaphoreTake(dataMux, portMAX_DELAY);
  memcpy(macs, slotMac, sizeof(macs));
  int count = deviceCount;
  char devMacs[MAX_DEVICES][18];
  for (int i = 0; i < count; i++) memcpy(devMacs[i], devices[i].mac, sizeof(devMacs[i]));
  xSemaphoreGive(dataMux);

  for (int i = 0; i < count; i++) {
    if (!scanRows[i].used) continue;
    for (int s = 0; s < 2; s++) {
      if (strcmp(devMacs[i], macs[s]) == 0) lv_obj_add_state(scanRows[i].btn[s], LV_STATE_CHECKED);
      else                                  lv_obj_clear_state(scanRows[i].btn[s], LV_STATE_CHECKED);
    }
  }
}

/* ---------------------- EVENEMENTS (tache LVGL : pas de lvgl_lock ici) ---------------------- */
static void openScanScreenEvent(lv_event_t *e) {
  // Verrou anti-pluie : en mouvement (ou apres le premier mouvement en
  // mode permanent), l'appui n'ouvre pas les reglages, il affiche juste
  // un court message facon scratchpad MCDU.
  if (settingsLocked()) {
    lv_obj_clear_flag(lockMsgLabel, LV_OBJ_FLAG_HIDDEN);
    lockMsgUntilMs = millis() + 2500;
    if (lockMsgUntilMs == 0) lockMsgUntilMs = 1;   // 0 est reserve a "pas de message"
    return;
  }
  lv_scr_load(scanScreen);
}

static void backButtonEvent(lv_event_t *e) {
  lv_scr_load(mainScreen);
}

// Appui sur l'ecran d'alerte : acquittement immediat, retour a l'ecran
// d'ou l'on venait (le verrou alertLatched empeche le redeclenchement).
static void alertDismissEvent(lv_event_t *e) {
  if (lv_scr_act() == alertScreen) {
    lv_scr_load(prevScreen ? prevScreen : mainScreen);
    alertUntilMs = 0;
  }
}

static void assignButtonEvent(lv_event_t *e) {
  int packed = (int)(intptr_t)lv_event_get_user_data(e);
  int idx  = packed >> 1;
  int slot = packed & 1;

  xSemaphoreTake(dataMux, portMAX_DELAY);
  bool valid = (idx < deviceCount);
  char mac[18] = "";
  if (valid) {
    strlcpy(mac, devices[idx].mac, sizeof(mac));
    if (strcmp(slotMac[slot], mac) == 0) {
      slotMac[slot][0] = '\0';               // re-appui : dissociation
    } else {
      strlcpy(slotMac[slot], mac, sizeof(slotMac[slot]));
      if (strcmp(slotMac[1 - slot], mac) == 0) slotMac[1 - slot][0] = '\0';  // un capteur = une seule roue
    }
  }
  xSemaphoreGive(dataMux);
  if (!valid) return;

  saveSlot(0);
  saveSlot(1);
  refreshAssignButtons();
  Serial.printf("Assignment: FRONT=[%s] REAR=[%s]\n", slotMac[0], slotMac[1]);
}

/* =====================================================================
   RAFRAICHISSEMENT PERIODIQUE (depuis loop(), toutes les secondes) :
   copie d'abord les donnees sous dataMux, PUIS prend le mutex LVGL —
   jamais les deux en meme temps que la tache LVGL (pas de deadlock).
   ===================================================================== */
static void formatAge(char *out, size_t n, uint32_t ageMs) {
  if      (ageMs < 60000UL)    snprintf(out, n, "%lu S AGO", (unsigned long)(ageMs / 1000UL));
  else if (ageMs < 3600000UL)  snprintf(out, n, "%lu MIN AGO", (unsigned long)(ageMs / 60000UL));
  else                         snprintf(out, n, "%lu H AGO", (unsigned long)(ageMs / 3600000UL));
}

static void updateUI(void) {
  // ---- 1) instantane des donnees partagees ----
  TpmsDevice snap[MAX_DEVICES];
  char macs[2][18];
  int count;
  xSemaphoreTake(dataMux, portMAX_DELAY);
  count = deviceCount;
  memcpy(snap, devices, sizeof(TpmsDevice) * count);
  memcpy(macs, slotMac, sizeof(macs));
  xSemaphoreGive(dataMux);

  uint32_t now = millis();

  // ---- 2) mise a jour de l'affichage ----
  if (!lvgl_lock(100)) return;   // ecran occupe, on retentera au prochain tick

  // Panneaux AVANT / ARRIERE
  float alertVal[2] = { 0, 0 };   // pressions du cycle, pour le texte de l'alerte
  for (int s = 0; s < 2; s++) {
    WheelPanel &wp = wheelPanels[s];
    TpmsDevice *dev = NULL;
    for (int i = 0; i < count; i++) {
      if (macs[s][0] && strcmp(snap[i].mac, macs[s]) == 0) { dev = &snap[i]; break; }
    }

    if (!macs[s][0]) {
      wheelBlink[s] = false;
      alertLatched[s] = false;
      lv_label_set_text(wp.pressure, "-.--");
      lv_obj_set_style_text_color(wp.pressure, lv_color_hex(COL_STALE), 0);
      lv_label_set_text(wp.temp, "");
      lv_label_set_text(wp.batt, "");
      // Ambre = action attendue, comme les cases a remplir du MCDU
      lv_label_set_text(wp.age, "TAP TO ASSIGN");
      lv_obj_set_style_text_color(wp.age, lv_color_hex(COL_AMBER), 0);
    } else if (dev == NULL || !dev->hasData) {
      // Associe (peut-etre lors d'une session precedente) mais aucune
      // trame recue depuis le demarrage : le capteur dort sans doute.
      wheelBlink[s] = false;
      lv_label_set_text(wp.pressure, "-.--");
      lv_obj_set_style_text_color(wp.pressure, lv_color_hex(COL_STALE), 0);
      lv_label_set_text(wp.temp, "");
      lv_label_set_text(wp.batt, "");
      lv_label_set_text(wp.age, "WAITING FOR SENSOR");
      lv_obj_set_style_text_color(wp.age, lv_color_hex(COL_AMBER), 0);
    } else {
      uint32_t age = now - dev->lastSeenMs;
      bool stale = (age > DATA_STALE_MS);

      // Etat "pression basse" : pilote la couleur, le clignotement de
      // la valeur et le declenchement de l'ecran d'alerte plus bas.
      bool lowNow = !stale && (dev->alarm || dev->pressureBar < SLOT_LOW_BAR[s]);
      wheelBlink[s] = lowNow;
      alertVal[s] = dev->pressureBar;
      if (!stale && !dev->alarm && dev->pressureBar >= SLOT_LOW_BAR[s] + ALERT_REARM_MARGIN_BAR) {
        alertLatched[s] = false;   // condition levee : une prochaine baisse redeclenchera l'alerte
      }

      lv_label_set_text_fmt(wp.pressure, "%.2f", dev->pressureBar);
      uint32_t col = stale ? COL_STALE : (lowNow ? COL_RED : COL_AMBER);
      lv_obj_set_style_text_color(wp.pressure, lv_color_hex(col), 0);

      lv_label_set_text_fmt(wp.temp, "%.1f°C", dev->tempC);
      lv_obj_set_style_text_color(wp.temp, lv_color_hex(stale ? COL_STALE : COL_AMBER), 0);

      if (stale) {
        lv_label_set_text_fmt(wp.batt, "BATT %d%%", dev->battPct);
        lv_obj_set_style_text_color(wp.batt, lv_color_hex(COL_STALE), 0);
      } else {
        // Recolorisation en ligne : "BATT" garde la couleur du label
        // (blanc), la valeur passe en ambre ou en rouge si pile faible.
        lv_label_set_text_fmt(wp.batt, "BATT #%06x %d%%#",
                              (unsigned)(dev->battPct <= 15 ? COL_RED : COL_AMBER), dev->battPct);
        lv_obj_set_style_text_color(wp.batt, lv_color_white(), 0);
      }

      // Ligne du bas seulement quand elle apporte une info : alerte de
      // fuite, ou donnees vieilles de plus d'une minute. En
      // fonctionnement normal (trames recentes), elle reste vide.
      if (dev->alarm && !stale) {
        lv_label_set_text(wp.age, "LEAK ALERT");
        lv_obj_set_style_text_color(wp.age, lv_color_hex(COL_RED), 0);
      } else if (age >= 60000UL) {
        char ageTxt[40];
        formatAge(ageTxt, sizeof(ageTxt), age);
        lv_label_set_text(wp.age, ageTxt);
        lv_obj_set_style_text_color(wp.age, lv_color_hex(COL_CYAN), 0);
      } else {
        lv_label_set_text(wp.age, "");
      }
    }
  }

  // ---- Declenchement de l'ecran d'alerte ----
  // Une roue vient de passer sous le seuil (et son verrou est libre) :
  // on memorise l'ecran courant, on affiche l'alerte et on arme la
  // minuterie de retour (expiration geree dans loop(), appui =
  // acquittement immediat). Si l'alerte est deja affichee pour l'autre
  // roue, on met simplement le texte a jour et on repart pour 5 s.
  bool newAlert = false;
  for (int s = 0; s < 2; s++) {
    if (wheelBlink[s] && !alertLatched[s] && bootDone) {
      alertLatched[s] = true;
      newAlert = true;
    }
  }
  if (newAlert) {
    char buf[64] = "";
    for (int s = 0; s < 2; s++) {
      if (!wheelBlink[s]) continue;
      char one[32];
      snprintf(one, sizeof(one), "%s%s %.2f BAR", buf[0] ? "\n" : "", SLOT_NAMES[s], alertVal[s]);
      strlcat(buf, one, sizeof(buf));
    }
    lv_label_set_text(alertValueLabel, buf);
    if (lv_scr_act() != alertScreen) prevScreen = lv_scr_act();
    lv_scr_load(alertScreen);
    alertUntilMs = now + ALERT_DURATION_MS;
    if (alertUntilMs == 0) alertUntilMs = 1;   // 0 est reserve a "pas d'alerte"
  }

  // Liste de l'ecran de selection : creation des nouvelles lignes puis
  // rafraichissement des infos de chacune.
  for (int i = 0; i < count; i++) {
    if (!scanRows[i].used) createScanRow(i);

    TpmsDevice &dev = snap[i];
    bool inRange = (now - dev.lastSeenMs < SEEN_RECENT_MS);
    char line2[80];
    if (dev.hasData) {
      if (inRange) {
        snprintf(line2, sizeof(line2), "#%06x %.2f BAR   %.1f°C#   BATT %d%%%s",
                 (unsigned)COL_AMBER, dev.pressureBar, dev.tempC, dev.battPct,
                 dev.alarm ? "   #ff2020 LEAK#" : "");
      } else {
        snprintf(line2, sizeof(line2), "%.2f BAR   %.1f°C   BATT %d%%",
                 dev.pressureBar, dev.tempC, dev.battPct);
      }
    } else {
      strlcpy(line2, "AWAITING DATA...", sizeof(line2));
    }
    // A portee : nom blanc, RSSI cyan, valeurs ambre (recolorisation en
    // ligne). Hors de portee : toute la ligne passe en gris, sans tags.
    if (inRange) {
      lv_label_set_text_fmt(scanRows[i].info, "%s   #%06x %d dBm#\n%s",
                            dev.name[0] ? dev.name : dev.mac, (unsigned)COL_CYAN, dev.rssi, line2);
    } else {
      lv_label_set_text_fmt(scanRows[i].info, "%s   %d dBm\n%s",
                            dev.name[0] ? dev.name : dev.mac, dev.rssi, line2);
    }
    lv_obj_set_style_text_color(scanRows[i].info,
                                lv_color_hex(inRange ? 0xffffff : COL_STALE), 0);
  }
  refreshAssignButtons();

  lvgl_unlock();
}

/* ===================================================================== */
void setup() {
  Serial.begin(115200);
  Serial.println("TPMS monitor - booting");

  dataMux = xSemaphoreCreateMutex();
  assert(dataMux);

  loadSlots();

  initDisplay();
  initTouch();
  initMotionSensor();
  if (lvgl_lock(-1)) {
    buildBootScreen();    // affiche immediatement, les autres attendent
    buildMainScreen();
    buildScanScreen();
    buildAlertScreen();
    lv_timer_create(blinkTimerCb, 400, NULL);    // clignotements (alerte + valeurs en defaut)
    lv_timer_create(motionTimerCb, 200, NULL);   // accelerometre : verrou anti-pluie
    lvgl_unlock();
  }
  bootStartMs = millis();

  initBLE();
  Serial.println("BLE scan running");
}

unsigned long lastUIRefresh = 0;

void loop() {
  // Fin de l'ecran de demarrage -> ecran principal (une seule fois)
  if (!bootDone && millis() - bootStartMs >= BOOT_DURATION_MS) {
    if (lvgl_lock(100)) {
      lv_scr_load(mainScreen);
      lvgl_unlock();
      bootDone = true;   // seulement si la bascule a bien eu lieu
    }
  }

  // Fin de l'ecran d'alerte -> retour a l'ecran precedent (sauf si
  // l'utilisateur l'a deja acquitte d'un appui entre-temps)
  if (alertUntilMs && (int32_t)(millis() - alertUntilMs) >= 0) {
    if (lvgl_lock(100)) {
      if (lv_scr_act() == alertScreen) lv_scr_load(prevScreen ? prevScreen : mainScreen);
      alertUntilMs = 0;
      lvgl_unlock();
    }
  }

  if (millis() - lastUIRefresh >= 1000) {
    lastUIRefresh = millis();
    updateUI();
  }
  delay(20);
}
