// ============================================================================
//  autotuner_task.c  --  autonome SPANNUNG+FREQUENZ-Regelung (BM1370 / Gamma)
// ----------------------------------------------------------------------------
//  Kaskaden-Governor, der AxeLive ersetzt: eine FreeRTOS-Task regelt beide
//  Achsen und haelt den Chip am nachhaltig stabilen Betriebspunkt, ohne
//  externen Regler (Umbrel/AxeLive).
//
//  KUEHL-RESERVE-SIGNAL: Der Luefter-PID haelt den Chip aktiv auf temptarget,
//  daher ist die Chip-Temp im Auto-Fan-Modus KEIN freies Headroom-Signal (sie
//  klebt am Ziel, bis der Luefter bei 100% anschlaegt). Reserve wird deshalb an
//  der LUEFTERDREHZAHL gemessen (niedrig = Reserve -> hoch; gesaettigt -> runter);
//  die Chip-Temp bleibt Sicherheits-Backstop und uebernimmt bei manuellem Luefter.
//
//  ZWEI ACHSEN, pro Tick wird nur EINE bewegt (Instabilitaet bleibt zuordenbar):
//   - schnelle Achse = Frequenz (jeder Tick): reagiert auf Fehlerrate (senkt und
//     LERNT die Fehler-Decke) und auf Chip-Temp (senkt/hebt, ohne die Decke
//     anzufassen). Der POWER_MANAGEMENT_task wendet die NVS-Frequenz binnen
//     ~100 ms mit 6.25-MHz-HW-Rampe an.
//   - langsame Achse = Spannung (nur alle paar Ticks): hebt V an, wenn die
//     Frequenz an der Fehler-Decke klebt WAEHREND Thermik+Leistung noch Reserve
//     haben (oeffnet die Decke -> Takt klettert Richtung Guter-Chip-Niveau);
//     senkt V, wenn die Frequenz deutlich unter der Decke liegt aber thermisch/
//     leistungsseitig gedeckelt ist (spart Hitze ohne Taktverlust).
//     WICHTIG: asicvoltage ist ein U16 in mV und wird OHNE Software-Rampe
//     angewandt (nur 3 ms HW-Slew des TPS546) -> nur kleine 10-mV-Schritte,
//     danach eine SETTLE-Sperre zum Beobachten.
//
//  DECKEN-SEMANTIK: ceil_f = hoechste FEHLER-stabile Frequenz bei Spannung
//  ceil_vmv. Aendert sich die Spannung (auch extern per Web-UI), ist die Decke
//  stale und wird beim Boot verworfen (neu lernen). Die Decke wird NUR vom
//  Fehler-Pfad gesenkt -- thermische/Notfall-Ereignisse senken die Frequenz,
//  lassen die Decke aber intakt, sonst wuerde ein einmaliger Hitze-Spike den
//  Takt dauerhaft deckeln.
//
//  3 PHASEN (RAM-only -> jeder Reboot faellt sicher in BOOTSTRAP von den
//  letzten guten NVS-Werten, nie auf Maximum):
//   BOOTSTRAP  NVS lesen, clampen, Decke ggf. verwerfen, EMAs seeden -> TRACK
//   TRACK      der einzige Zustand, der V/f schreibt (Kaskade)
//   COOLDOWN   die Firmware hat eingegriffen (OVERHEAT_MODE, oder sie hat V/f
//              in NVS um ~100 reduziert): NICHT gegenregeln, reduzierte Werte
//              als Baseline uebernehmen, warten bis kuehl -> BOOTSTRAP
//
//  Harte Sicherheits-Caps (V-Betrieb 1100..1300 mV, HW-Floor 1000, Never-Exceed 1350; f 400..925 MHz;
//  P 30 W; VR 88 C) liegen unter den HW-Backstops (TPS546 1000..2000 mV /
//  OT 105 C, OC 30 A, family 40 W). Bei Overheat/Fault/Pause/kein-Pool wird
//  nicht geregelt. Dieser Task ist der einzige Schreiber von asicfrequency/
//  asicvoltage im Normalbetrieb (Single-Writer, kein UART-Race).
// ============================================================================
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "global_state.h"
#include "autotuner_task.h"
#include "nvs_config.h"

static const char * TAG = "autotuner";

// --- Takt ---
#define POLL_MS         20000    // 20-s-Tick (PM-Task nicht aushungern)
// --- Frequenz-Achse (schnell) ---
#define STEP_MHZ        6.25f    // = PLL-Rampenschritt
#define BIG_STEP_MHZ    25.0f    // Notfall-Absenkung
#define F_MIN           400.0f
#define F_MAX           925.0f   // Betriebs-Cap; darunter greifen Power-Cap (30W) + Fan (80%)
// --- Spannungs-Achse (langsam, U16 mV!) ---
#define V_HW_MIN        1000     // harter HW-Floor (TPS546 lehnt <1000 ab -> ESP_FAIL)
#define V_MIN           1100     // Betriebs-Floor: +100 ueber HW-Floor, damit die
                                 // Firmware-Overheat-Reduktion (-100) nie unter 1000 faellt
#define V_MAX           1300     // Betriebs-Cap (feld-erprobt bit1=1299)
#define V_NEVER         1350     // Never-Exceed (Guard vor jedem Write)
#define V_STEP          10       // mV pro Bewegung (keine SW-Slew -> klein!)
// --- Stabilitaet / Thermik / Leistung ---
#define ERR_MAX         2.0f     // % HW-Fehlerrate = Stabilitaetsgrenze
#define VR_SOFT         88.0f    // << 105 Firmware-Cutoff
#define VR_RECOVER      82.0f    // COOLDOWN-Ende: unter VR_SOFT, damit echte Reserve bleibt
#define CHIP_EMERG      8.0f     // target + n -> Notfall
#define CHIP_UP_MARGIN  3.0f     // (nur manueller Luefter) chip < target-3 -> Reserve fuer V-hoch
#define P_CAP           30.0f    // W, << 36 W OC-Fault / 40 W family
// --- Luefter-Reserve (Auto-Fan haelt den Chip auf target -> Drehzahl ist das
//     eigentliche Headroom-Signal, nicht die gepinnte Chip-Temp) ---
#define FAN_UP          80.0f    // darunter Kuehl-Reserve -> Takt hoch
#define FAN_HI          88.0f    // darueber Takt zurueck (Arbeitspunkt-Band [FAN_UP,FAN_HI])
#define FAN_VUP         70.0f    // reichlich Reserve -> Spannung/Knie hoch (Hysterese zu FAN_DOWN)
#define FAN_DOWN        92.0f    // darueber Kuehlung gesaettigt -> Spannung runter
// --- EMA-Tiefpass (Rohwerte sind 100ms/1s-Momentanwerte) ---
#define EMA_A_SLOW      0.30f    // chip/vr/power
#define EMA_A_ERR       0.40f    // err
// --- Sequenzierung / Gates ---
#define SETTLE_TICKS    3        // ~60 s beobachten nach V-Aenderung
#define CLEAN_REQ       5        // saubere Ticks vor V-hoch (~100 s)
#define V_EVAL_EVERY    3        // langsame Achse nur alle 3 Ticks bewerten
#define REPROBE_ITERS   90       // ~30 min: kalte Fehler-Decke testweise anheben
#define FW_REDUCE       95       // NVS um >= diesen Betrag gefallen = Firmware-Safe-Mode
#define WARMUP_TICKS    9        // ~3 min nach Boot/Re-Init: Fehlerrate ignorieren (Transient)

typedef enum { PH_BOOTSTRAP, PH_TRACK, PH_COOLDOWN } atphase_t;

static float clamp_f(float f, float ceil_f)
{
    if (f < F_MIN) f = F_MIN;
    if (f > F_MAX) f = F_MAX;
    if (f > ceil_f) f = ceil_f;
    return f;
}

// U16-mV-Write mit hart eingebackenen Grenzen. Gibt den tatsaechlich
// geschriebenen Wert zurueck, 0 falls der Never-Exceed-Guard blockt.
static uint16_t write_volt(uint16_t mv)
{
    if (mv > V_NEVER) { ESP_LOGE(TAG, "V_NEVER-Guard blockt %u mV", mv); return 0; }
    if (mv < V_HW_MIN) mv = V_HW_MIN;   // harter HW-Floor, nicht Betriebs-Floor
    if (mv > V_MAX) mv = V_MAX;
    nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, mv);   // U16 mV -- NIEMALS set_float!
    return mv;
}

void AUTOTUNER_task(void * pvParameters)
{
    GlobalState * GLOBAL_STATE = (GlobalState *) pvParameters;
    SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;
    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    ESP_LOGI(TAG, "Starting (V/f-Kaskade, F_MAX=%.0f V=%d..%d)", F_MAX, V_MIN, V_MAX);

    atphase_t phase = PH_BOOTSTRAP;
    float ceil_f = F_MAX;
    float ema_chip = 0, ema_vr = 0, ema_power = 0, ema_err = 0, ema_fan = 0;
    bool seeded = false;
    uint16_t last_v = 0;
    float last_f = 0;
    int clean = 0, settle = 0, reprobe = 0, veval = 0, warmup = WARMUP_TICKS;

    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));

        if (!nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_ENABLE)) { seeded = false; continue; }

        // --- G1: Telemetrie + Sensor-Sanity, alles EMA-tiefpassgefiltert ---
        float chip_raw = pm->chip_temp2_avg > pm->chip_temp_avg ? pm->chip_temp2_avg : pm->chip_temp_avg;
        if (chip_raw <= 0.0f) continue;              // Sensor/ASIC noch nicht bereit
        if (!seeded) {
            ema_chip = chip_raw; ema_vr = pm->vr_temp;
            ema_power = pm->power; ema_err = sys->error_percentage; ema_fan = pm->fan_perc;
            seeded = true;
        } else {
            ema_chip  += EMA_A_SLOW * (chip_raw            - ema_chip);
            ema_vr    += EMA_A_SLOW * (pm->vr_temp         - ema_vr);
            ema_power += EMA_A_SLOW * (pm->power           - ema_power);
            ema_fan   += EMA_A_SLOW * (pm->fan_perc        - ema_fan);
            ema_err   += EMA_A_ERR  * (sys->error_percentage - ema_err);
        }
        bool fan_auto  = nvs_config_get_bool(NVS_CONFIG_AUTO_FAN_SPEED);
        float target   = (float) nvs_config_get_u16(NVS_CONFIG_TEMP_TARGET);
        uint16_t v_nvs = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
        float f_nvs    = nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);
        float vcore    = pm->core_voltage;           // gemessene Ist-Vcore (mV)
        float f_act    = pm->actual_frequency;       // real gerampte Frequenz
        bool overheat  = nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE);

        // --- G2: Firmware-Safe-Mode / externe Reduktion erkennen ---
        if (overheat ||
            (last_v > 0 && v_nvs + FW_REDUCE <= last_v) ||
            (last_f > 0 && f_nvs + FW_REDUCE <= last_f)) {
            phase = PH_COOLDOWN;
        }
        // Readback: abgelehnter (out-of-range) V-Write -> NVS ist die Wahrheit,
        // nie auf eine nie-angelegte Spannung aufbauen.
        if (vcore > 0.0f && fabsf(vcore - (float) v_nvs) > 60.0f) {
            last_v = v_nvs;
        }

        switch (phase) {
        case PH_COOLDOWN:
            last_v = v_nvs; last_f = f_nvs;          // reduzierte Werte adoptieren
            if (ceil_f > f_nvs) {                     // Decke auf reduzierte f absenken
                ceil_f = fmaxf(F_MIN, f_nvs);
                nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil_f);
                nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_CEIL_VMV, v_nvs);
            }
            if (!overheat && ema_vr < VR_RECOVER && ema_chip < target) phase = PH_BOOTSTRAP;
            continue;                                 // NIE regeln in COOLDOWN

        case PH_BOOTSTRAP: {
            float cf = nvs_config_get_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ);
            if (cf < F_MIN || cf > F_MAX) cf = F_MAX;
            if (nvs_config_get_u16(NVS_CONFIG_AUTOTUNE_CEIL_VMV) != v_nvs) cf = F_MAX; // stale
            ceil_f = cf;
            last_v = v_nvs; last_f = f_nvs;
            clean = 0; settle = 0; reprobe = 0; veval = 0; warmup = WARMUP_TICKS;
            phase = PH_TRACK;
            continue;                                 // schreibt selbst nichts
        }
        case PH_TRACK:
            break;
        }

        // ============================= TRACK =============================
        if (sys->mining_paused || sys->pools_unavailable || sys->hardware_fault) continue;

        bool ramp_settled = fabsf(f_act - f_nvs) < 3.0f;

        // --- Kuehl-Reserve: im Auto-Fan-Modus haelt der Luefter-PID den Chip auf
        //     target, daher ist die Luefterdrehzahl das Reserve-Signal (nicht die
        //     gepinnte Chip-Temp). Bei manuellem Luefter ist die Chip-Temp wieder frei. ---
        bool fan_ok    = fan_auto && ema_fan > 0.0f;   // Auto-Fan mit gueltiger Drehzahl
        // Kopplung an die Luefterdrehzahl (kein Chip-Guard noetig: die else-if-Kette
        // erreicht cool_room erst NACH thermisch-runter (chip>target+1) -> chip ist
        // hier schon <=target+1; unter Auto-Fan haelt der PID den Chip ohnehin am Ziel).
        bool cool_room  = fan_ok ? (ema_fan < FAN_UP)
                                 : (ema_chip < target - 1.0f);            // Reserve fuer Takt hoch
        bool cool_ample = fan_ok ? (ema_fan < FAN_VUP)
                                 : (ema_chip < target - CHIP_UP_MARGIN);  // Reserve fuer Spannung hoch
        bool cool_sat   = fan_ok ? (ema_fan >= FAN_DOWN)
                                 : (ema_chip > target - 0.5f);            // Kuehlung gesaettigt

        // --- E: Notfall-Backstop (Vorrang; nur Frequenz, Decke UNANGETASTET) ---
        // Thermik/VR/Leistung sind keine Fehler -> Decke nicht senken, sonst
        // deckelt ein Hitze-Spike den Takt dauerhaft. Auf MOMENTANWERTEN pruefen
        // (max aus roh und EMA) -- ein Sicherheits-Backstop darf nicht EMA-verzoegert
        // sein, sonst trippt er einen VR-/Temp-Spike erst Ticks spaeter.
        float chip_now = fmaxf(chip_raw, ema_chip);
        float vr_now   = fmaxf(pm->vr_temp, ema_vr);
        float pw_now   = fmaxf(pm->power, ema_power);
        if (chip_now > target + CHIP_EMERG || vr_now > VR_SOFT || pw_now > P_CAP) {
            float nf = clamp_f(f_nvs - BIG_STEP_MHZ, ceil_f);
            nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, nf); last_f = nf;
            ESP_LOGW(TAG, "NOTFALL %.2f->%.2f MHz chip=%.1f/%.0f vr=%.0f P=%.1fW",
                     f_nvs, nf, chip_now, target, vr_now, pw_now);
            clean = 0; settle = SETTLE_TICKS;
            continue;
        }

        // --- Warmup: nach Boot/Re-Init ist die FEHLERRATE unzuverlaessig (ASIC + Metrik
        //     schwingen ein, gemessen bis >80% Transient -> bit2 lernte dadurch die Decke
        //     kaputt). Erste WARMUP_TICKS nur beobachten: nicht regeln, keine Decke lernen;
        //     EMAs hart auf Momentanwerte, damit der Transient nicht nachhallt. Der
        //     Notfall-Backstop (oben, Temp/Leistung) bleibt aktiv -- der ist beim Boot verlaesslich. ---
        if (warmup > 0) {
            warmup--;
            ema_chip = chip_raw; ema_vr = pm->vr_temp; ema_power = pm->power;
            ema_err = sys->error_percentage; ema_fan = pm->fan_perc;
            continue;
        }

        // --- SETTLE-Sperre nach V-Aenderung (kompensiert fehlende SW-Slew) ---
        if (settle > 0) { settle--; continue; }

        // --- Floor-Recovery: hat die Firmware V unter den Betriebs-Floor gedrueckt
        //     (Overheat-Reduktion -100), in 10-mV-Schritten zurueck in den Bereich
        //     tasten. write_volt clampt nur bis V_HW_MIN -> kein Sprung. ---
        if (v_nvs < V_MIN) {
            uint16_t nv = write_volt(v_nvs + V_STEP);
            if (nv) {
                last_v = nv; settle = SETTLE_TICKS;
                ESP_LOGI(TAG, "V %u->%u mV [Floor-Recovery] chip=%.1f/%.0f", v_nvs, nv, ema_chip, target);
            }
            continue;
        }

        // --- SCHNELLE ACHSE (Frequenz): jeden Tick, genau EIN Schritt ---
        float nf = f_nvs;
        bool changed = false;
        const char * why = NULL;
        if (ema_err > ERR_MAX) {                       // V-limitiert -> Decke LERNEN (runter)
            nf = f_nvs - STEP_MHZ; clean = 0; reprobe = 0; why = "Fehlerrate";
            if (nf < ceil_f) {
                ceil_f = fmaxf(F_MIN, nf);
                nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil_f);
                nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_CEIL_VMV, v_nvs);
            }
            changed = true;
        } else if (ema_chip > target + 1.0f) {         // thermisch runter (Decke intakt)
            nf = f_nvs - STEP_MHZ; clean = 0; reprobe = 0; why = "thermisch"; changed = true;
        } else if (fan_ok && ema_fan >= FAN_HI) {       // Luefter hoch -> Takt zurueck VOR Saettigung
            nf = f_nvs - STEP_MHZ; clean = 0; reprobe = 0; why = "Luefter"; changed = true;
        } else if (cool_room && f_nvs < ceil_f - 0.01f && ema_err < ERR_MAX * 0.5f) {
            // grobe Schritte weit unter der Decke (schnell hoch), Feinschritt nahe der Decke
            float up = (ceil_f - f_nvs > 50.0f) ? BIG_STEP_MHZ : STEP_MHZ;
            nf = f_nvs + up; clean++; why = "Spielraum"; changed = true;   // Kuehl-Reserve
        } else if (ema_err < ERR_MAX) {                 // stabil unter der harten Fehlerwand
            clean++;                                    // zaehlt Richtung V-hoch AUCH nahe der Wand,
                                                        // sonst bleibt die V-Achse an der Fehlerkante
                                                        // blockiert und die Kuehl-Reserve ungenutzt.
            // Reprobe (Decke testweise oeffnen) nur bei SEHR sauberem Betrieb und an der
            // Decke -- nicht an der Fehlerkante, sonst wird f in die Wand geschoben.
            if (f_nvs >= ceil_f - 0.01f && ceil_f < F_MAX && ema_err < ERR_MAX * 0.5f) {
                if (++reprobe >= REPROBE_ITERS) {
                    ceil_f = fminf(F_MAX, ceil_f + STEP_MHZ);
                    nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil_f);
                    nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_CEIL_VMV, v_nvs);
                    nf = f_nvs + STEP_MHZ; why = "Decke-Reprobe"; changed = true; reprobe = 0;
                }
            } else {
                reprobe = 0;                            // nicht an der Decke -> Reprobe ruht
            }
        }
        nf = clamp_f(nf, ceil_f);
        if (changed && fabsf(nf - f_nvs) > 0.01f) {
            nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, nf); last_f = nf;
            ESP_LOGI(TAG, "f %.2f->%.2f MHz [%s] chip=%.1f/%.0f fan=%.0f%% err=%.2f%% P=%.1fW V=%u ceil=%.1f",
                     f_nvs, nf, why, ema_chip, target, ema_fan, ema_err, ema_power, v_nvs, ceil_f);
            continue;                                   // EIN-ACHSEN-REGEL: Tick fertig
        }

        // --- LANGSAME ACHSE (Spannung): nur alle V_EVAL_EVERY Ticks ---
        if (++veval < V_EVAL_EVERY) continue;
        veval = 0;
        if (!ramp_settled) continue;                    // nie V aendern waehrend f-Rampe

        // (a) V HOCH: f klebt an der Decke, Decke < F_MAX, Thermik+Leistung frei,
        //     mehrere saubere Ticks -> Knie anheben (loest die Schwach-Chip-Falle).
        if (f_nvs >= ceil_f - 0.01f && ceil_f < F_MAX &&
            cool_ample && ema_power < P_CAP - 3.0f &&
            clean >= CLEAN_REQ && v_nvs < V_MAX) {
            uint16_t nv = write_volt(v_nvs + V_STEP);   // V ZUERST beim Anheben
            if (nv) {
                last_v = nv;
                ceil_f = F_MAX;   // Decke VOLL oeffnen: bei mehr Spannung klettert der Takt
                                  // frei zur neuen (hoeheren) Fehlerwand, statt +6.25 zu kriechen
                nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil_f);
                nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_CEIL_VMV, nv);
                ESP_LOGI(TAG, "V %u->%u mV [Knie hoch] chip=%.1f/%.0f fan=%.0f%% P=%.1fW ceil->%.1f",
                         v_nvs, nv, ema_chip, target, ema_fan, ema_power, ceil_f);
                settle = SETTLE_TICKS; clean = 0;
            }
            continue;
        }

        // (b) V RUNTER: f liegt deutlich unter der Decke, thermisch/leistungs-
        //     gedeckelt -> Spannung ist nicht bindend -> Hitze sparen. f ist
        //     bereits niedrig, damit ist die f-vor-V-Sequenz erfuellt.
        if (f_nvs < ceil_f - 2.0f * STEP_MHZ && ema_err < ERR_MAX * 0.5f &&
            (cool_sat || ema_power > P_CAP - 2.0f) &&
            v_nvs >= V_MIN + V_STEP) {   // Abwaertsschritt landet nie unter V_MIN
                                         // -> kein Ping-Pong mit der Floor-Recovery
            uint16_t nv = write_volt(v_nvs - V_STEP);
            if (nv) {
                last_v = nv;
                // Decke ist an die Spannung gekoppelt: bei niedrigerer V sinkt die
                // fehler-stabile Grenze -> Decke mit-absenken (symmetrisch zu V-hoch),
                // sonst optimistische Decke -> Fehlerburst beim Abkuehlen, ueberlebt Reboot.
                ceil_f = fmaxf(F_MIN, ceil_f - STEP_MHZ);
                nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil_f);
                nvs_config_set_u16(NVS_CONFIG_AUTOTUNE_CEIL_VMV, nv);
                ESP_LOGI(TAG, "V %u->%u mV [Hitze sparen] chip=%.1f/%.0f fan=%.0f%% f=%.1f ceil->%.1f",
                         v_nvs, nv, ema_chip, target, ema_fan, f_nvs, ceil_f);
                settle = SETTLE_TICKS;
            }
            continue;
        }

        ESP_LOGD(TAG, "halte f=%.1f V=%u (chip=%.1f/%.0f err=%.2f%% P=%.1fW ceil=%.1f clean=%d)",
                 f_nvs, v_nvs, ema_chip, target, ema_err, ema_power, ceil_f, clean);
    }
}
