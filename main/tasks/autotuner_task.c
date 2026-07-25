// ============================================================================
//  autotuner_task.c  --  Load-Line Single-Knob Governor (BM1370 / Gamma)
// ----------------------------------------------------------------------------
//  Redesign nach der Fehlermodus-Analyse (FMEA) der alten Kaskade. Kernidee:
//
//    EIN Regel-Knopf `op` (Index 0..N_OP). Frequenz und Spannung bewegen sich
//    GEMEINSAM entlang einer fest einkalibrierten Load-Line:  V = Vreq(f).
//    -> Zwei-Achsen-Kopplung, V-Spruenge und die ganze "gelernte Fehler-Decke"
//       existieren nicht mehr; die zugehoerigen Bug-Klassen sind strukturell
//       unmoeglich, nicht bloss weggegated.
//
//  KEIN gelernter persistenter Zustand. Persistent ist nur, was ein Mensch
//  bewusst konfiguriert (Stock asicfrequency/asicvoltage = angewandte Stell-
//  groessen; temptarget; Fan). Reboot/Re-Init -> Start vom SICHEREN BODEN
//  (op=0 = F_MIN bei Vreq(F_MIN)), in Minuten hochgetastet. Nichts kann
//  korrumpieren und einen Flash/Reboot ueberleben.
//
//  Regelung (nur im Zustand TRACK, 15-s-Tick):
//   - Notfall-Backstop (Momentanwerte, immer): chip>target+8 | vr>88 | P>30W
//     -> op stark runter (V UND f).
//   - Warmup nach Boot/Resume: Fehlerrate ignorieren (nur beobachten).
//   - Dwell = f(Wandnaehe): ~75 s an der Wand >> Regelstrecken-Totzeit -> kein
//     Ueberschwingen; grob/schnell nur mit grossem Abstand zu ALLEN Grenzen.
//   - EINE op-Entscheidung/Tick: Stress -> op-1 (prompt); bewiesene Reserve
//     (Luefter < 70 %, mit Vorhalt, ueber UP_PROOF Ticks) -> op+ (1 oder grob 4);
//     sonst HALTEN. Reserve-Band 70..85 % Luefter (nie am Anschlag).
//   - Fremdschreiber-/Werksreset-Erkennung (own-write-Echo) -> COOLDOWN, wieder-
//     holt -> PASSIVE-Latch (still, laut geloggt). Genau EIN Regler betreiben.
//   - Telemetrie-Plausibilitaet (hr vs. Soll-Hashrate): unplausibel => Register und
//     damit die Fehlerrate sind Muell; Load-Line exemplarspezifisch anheben (RAM-only,
//     jeden Boot neu ertastet) statt die Fehlerrate zu glauben. Solange unplausibel:
//     Fehler-Term stillgelegt UND kein Aufstieg (nie blind uebertakten).
//   - Fehler-Stress AM BODEN (op=0, Thermik unauffaellig) => ebenfalls V anheben:
//     "runter" ist dort kein Hebel mehr, nur Spannung. Beides zusammen ertastet die
//     Mindest-Betriebsspannung des Exemplars von unten und bleibt bei V_MAX stehen.
//
//  Harte Sicherheits-Caps: V 1000..1300 mV (Never-Exceed 1350), f 400..925 MHz,
//  P 30 W, VR 88 C -- alle unter den HW-Backstops (TPS546 1.0-2.0V/OT105/OC30A).
// ============================================================================
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "global_state.h"
#include "autotuner_task.h"
#include "nvs_config.h"

static const char * TAG = "autotuner";

// --- Takt / Gates ---
#define POLL_MS          15000
#define WARMUP           9        // ~2.25 min: Fehlerrate ignorieren (Boot/Resume-Transient)
#define UP_PROOF         3        // Ticks nachhaltiger Reserve vor einem Aufstieg (~45 s)
#define DWELL_NEAR       5        // ~75 s Settle nahe der Wand (>> Loop-Totzeit)
#define DWELL_FAR        1        // ~15 s im sicheren Tiefland
#define CONFLICT_WINDOW  8        // Ticks-Fenster fuer Fremdschreiber-Zaehlung
#define CONFLICT_MAX     3        // -> PASSIVE
#define PASSIVE_CLEAR    120      // ~30 min konfliktfrei -> PASSIVE verlassen

// --- Frequenz / op ---
#define F_MIN            400.0f
#define F_MAX            925.0f
#define STEP             6.25f
#define N_OP             84       // (925-400)/6.25
static inline float f_of_op(int op){ return F_MIN + op * STEP; }
static inline float clampf(float f){ if(f<F_MIN)f=F_MIN; if(f>F_MAX)f=F_MAX; return f; }

// --- Load-Line  Vreq(f) [mV], monoton, auf 10 mV quantisiert ---
//  Grosszuegig fuer den schwaechsten Chip (bit3: ~1245 mV fuer ~625 MHz). Starke
//  Chips bekommen etwas Ueberspannung -- bewusst (Robustheit > letzte Effizienz;
//  optionaler Abwaerts-V-Trim / menschlicher Per-Unit-Offset spaeter moeglich).
#define V_LL_BASE        1150.0f  // mV bei V_LL_F0
#define V_LL_F0          500.0f
#define V_LL_SLOPE       0.80f    // mV/MHz
#define V_MIN            1100
#define V_MAX            1300
#define V_HW_MIN         1000
#define V_NEVER          1350
#define V_STEP           10

// --- V-Untergrenze pro Exemplar (RAM-only, jeden Boot neu ertastet) ---
//  Manche Chips (hier bit2) liegen bei V_MIN unter ihrer Mindest-Betriebsspannung:
//  die ASIC-Logik liefert dann verstuemmelte Register-Antworten -- die Hashrate
//  liest z.B. 250'000 statt 816 GH/s und die daraus gebildete Fehlerrate ist Muell.
//  Der Governor wuerde das als Dauer-"Stress" sehen und fuer immer am Boden kleben.
//  Deshalb: Telemetrie gegen die Soll-Hashrate plausibilisieren und bei Unsinn die
//  Load-Line exemplarspezifisch anheben, bis sie sauber liest. Nur im RAM -- ein
//  Reboot tastet neu, es kann also nichts Falsches persistieren (Kernprinzip).
#define V_TRIM_STEP      25       // mV je Anhebung
#define V_TRIM_MAX       (V_MAX - V_MIN)
#define TELE_HI          1.5f     // hr > 1.5x Soll  -> Register-Muell
#define TELE_LO          0.4f     // hr < 0.4x Soll  -> ASIC hasht nicht sauber
#define TELE_PROOF       3        // Ticks (~45 s) bevor angehoben wird
#define TELE_SETTLE      5        // Ticks Totzeit nach einer Anhebung: hashrate_1m ist
                                  // ein 60-s-Mittel, das erst leerlaufen muss (sonst
                                  // triggert der alte Muell die naechste Anhebung)

// --- Thermik / Reserve (Band MIT Vorhalt, nicht an Saettigung) ---
#define CHIP_EMERG       8.0f     // target + n -> Notfall
#define FAN_HEADROOM     70.0f    // % : hoch NUR wenn Luefter < 70
#define FAN_HI           85.0f    // % : runter ab Luefter >= 85 (weit unter 99)
#define VR_SOFT          88.0f
#define VR_RECOVER       82.0f
#define P_CAP            30.0f    // W
#define ERR_MAX          2.0f     // %
#define M_FAN            15.0f
#define M_VR             15.0f
#define M_CHIP           8.0f
#define M_PW             8.0f

// --- EMA ---
#define EMA_SLOW         0.30f
#define EMA_ERR          0.40f

// --- Fremdschreiber / Firmware-Safe-Mode ---
#define FW_DROP          95       // MHz|mV-Sturz => Firmware-Reduktion (ASIC_REDUCTION=100)
#define RESET_F          500
#define RESET_V          1125

typedef enum { PH_BOOTSTRAP, PH_TRACK, PH_COOLDOWN, PH_PASSIVE } atphase_t;

// Exemplarspezifische Anhebung der Load-Line [mV]. RAM-only: Boot => 0.
static int g_v_trim = 0;

// Vreq(f): Load-Line + Exemplar-Trim, geclamped, auf 10 mV gerundet.
static int vreq_of_f(float f)
{
    float v = V_LL_BASE + (f - V_LL_F0) * V_LL_SLOPE;
    if (v < V_MIN) v = V_MIN;
    v += (float) g_v_trim;
    if (v > V_MAX) v = V_MAX;
    return (int) lroundf(v / 10.0f) * 10;
}

// Hebt den Exemplar-Trim -- aber nur, wenn das die anliegende Spannung wirklich
// erhoeht. Bei hohen Frequenzen ist die Load-Line schon auf V_MAX geklemmt; dort
// waere ein Trim-Schritt wirkungslos und der Regler wuerde ihn sinnlos wiederholen,
// statt die Frequenz zu senken. Gibt false zurueck => Aufrufer muss anders reagieren.
static bool trim_up(int op)
{
    if (g_v_trim + V_TRIM_STEP > V_TRIM_MAX) return false;
    float f = clampf(f_of_op(op));
    int v_old = vreq_of_f(f);
    g_v_trim += V_TRIM_STEP;
    if (vreq_of_f(f) > v_old) return true;
    g_v_trim -= V_TRIM_STEP;                             // geklemmt -> zuruecknehmen
    return false;
}

// Harter V-Guard: blockt jede TPS546-Provokation; clamp [V_HW_MIN, V_MAX].
static int write_volt(int mv)
{
    if (mv >= V_NEVER) { ESP_LOGE(TAG, "V_NEVER-Guard blockt %d mV", mv); return 0; }
    if (mv < V_HW_MIN) mv = V_HW_MIN;
    if (mv > V_MAX)    mv = V_MAX;
    nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, (uint16_t) mv);   // U16 mV -- NIEMALS float
    return mv;
}

// Setzt f UND V passend zu op (V an f geschient). hoch/gleich -> V zuerst;
// runter -> f zuerst. V bewegt sich nur ~0-10 mV je op-Schritt (keine Spruenge).
// Aktualisiert *last_v/*last_f (Fremdschreiber-Echo). Gibt geclampten op zurueck.
static int apply_op(int newop, int * last_v, float * last_f)
{
    if (newop < 0) newop = 0;
    if (newop > N_OP) newop = N_OP;
    float fw = clampf(f_of_op(newop));
    int   vw = vreq_of_f(fw);
    int   v_now = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
    if (vw >= v_now) {                                   // hoch/gleich: V zuerst
        int w = write_volt(vw); if (w) *last_v = w;
        nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, fw); *last_f = fw;
    } else {                                             // runter: f zuerst
        nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, fw); *last_f = fw;
        int w = write_volt(vw); if (w) *last_v = w;
    }
    return newop;
}

void AUTOTUNER_task(void * pvParameters)
{
    GlobalState * GLOBAL_STATE = (GlobalState *) pvParameters;
    SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;
    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    ESP_LOGI(TAG, "Starting (Load-Line Single-Knob, f %.0f..%.0f, V %d..%d)", F_MIN, F_MAX, V_MIN, V_MAX);

    atphase_t phase = PH_BOOTSTRAP;
    int   op = 0;
    float ema_err = 0, ema_fan = 0, ema_chip = 0, ema_vr = 0, ema_power = 0;
    bool  seeded = false;
    int   dwell = 0, up_streak = 0, warmup = WARMUP;
    int   insane = 0;                                // Ticks mit unplausibler Telemetrie
    int   last_v = 0; float last_f = 0;
    int   conflict_ctr = 0; uint32_t conflict_age = 0, tick = 0;

    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));
        tick++;
        if (!nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_ENABLE)) { seeded = false; continue; }

        // --- Telemetrie + EMAs (RAM, reset bei Reboot) ---
        float chip_raw = pm->chip_temp2_avg > pm->chip_temp_avg ? pm->chip_temp2_avg : pm->chip_temp_avg;
        if (chip_raw <= 0.0f) continue;                  // ASIC/Sensor nicht bereit
        float vr_raw = pm->vr_temp, pw_raw = pm->power, err_raw = sys->error_percentage, fan_raw = pm->fan_perc;
        if (!seeded) {
            ema_chip=chip_raw; ema_vr=vr_raw; ema_power=pw_raw; ema_err=err_raw; ema_fan=fan_raw; seeded=true;
        } else {
            ema_chip += EMA_SLOW*(chip_raw-ema_chip); ema_vr += EMA_SLOW*(vr_raw-ema_vr);
            ema_power += EMA_SLOW*(pw_raw-ema_power);  ema_fan += EMA_SLOW*(fan_raw-ema_fan);
            ema_err  += EMA_ERR *(err_raw-ema_err);
        }
        bool  fan_auto = nvs_config_get_bool(NVS_CONFIG_AUTO_FAN_SPEED);
        float target   = (float) nvs_config_get_u16(NVS_CONFIG_TEMP_TARGET);
        int   v_nvs    = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
        float f_nvs    = nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);
        float vcore    = pm->core_voltage;
        float f_act    = pm->actual_frequency;
        bool  overheat = nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE);
        int   manual_f = nvs_config_get_u16(NVS_CONFIG_MANUAL_FAN_SPEED);
        bool  fan_reserve = fan_auto && ema_fan > 0.0f;

        // --- Fremdschreiber / Firmware-Safe-Mode ---
        bool drop    = (last_v>0 && v_nvs + FW_DROP <= last_v) || (last_f>0 && f_nvs + FW_DROP <= last_f);
        bool ownF    = (last_f>0 && fabsf(f_nvs - last_f) <= STEP + 0.1f);
        bool ownV    = (last_v>0 && abs(v_nvs - last_v) <= V_STEP);
        bool foreign = (last_f>0 && !ownF) || (last_v>0 && !ownV);
        bool reset   = (fabsf(f_nvs - RESET_F) < 1.0f && v_nvs == RESET_V && !ownF);

        if (overheat || drop) {
            phase = PH_COOLDOWN;
        } else if ((foreign || reset) && phase != PH_PASSIVE) {
            if (tick - conflict_age <= CONFLICT_WINDOW) {
                if (++conflict_ctr >= CONFLICT_MAX) phase = PH_PASSIVE;
                else phase = PH_COOLDOWN;
            } else { conflict_ctr = 1; conflict_age = tick; phase = PH_COOLDOWN; }
        }
        if (vcore > 0.0f && fabsf(vcore - (float)v_nvs) > 60.0f) last_v = v_nvs;  // abgelehnter Write

        switch (phase) {
        case PH_PASSIVE:
            ESP_LOGW(TAG, "KONFLIKT/Fremdschreiber -- PASSIV (nur EINEN Tuner betreiben!)");
            if (tick - conflict_age > PASSIVE_CLEAR) { phase = PH_BOOTSTRAP; conflict_ctr = 0; }
            continue;                                    // nie regeln
        case PH_COOLDOWN:
            last_v = v_nvs; last_f = f_nvs;              // reduzierte Werte nur beobachten
            if (!overheat && ema_vr < VR_RECOVER && ema_chip < target && ema_err < ERR_MAX) phase = PH_BOOTSTRAP;
            continue;                                    // nie regeln; keine Decke existiert
        case PH_BOOTSTRAP:
            if (!fan_auto && manual_f >= 100) nvs_config_set_bool(NVS_CONFIG_AUTO_FAN_SPEED, true); // Overheat-Nebenwirkung heilen
            op = apply_op(0, &last_v, &last_f);          // sicherer Boden
            ema_chip=chip_raw; ema_vr=vr_raw; ema_power=pw_raw; ema_err=err_raw; ema_fan=fan_raw;
            up_streak=0; dwell=DWELL_NEAR; warmup=WARMUP;
            // Kommen wir aus hoher Frequenz, hinkt das 60-s-Hashratemittel nach: die
            // Soll-Hashrate faellt sofort auf F_MIN, die gemessene erst in ~1 min.
            // Ohne Totzeit sieht das wie "unplausibel" aus -> unnoetiger Trim-Schritt.
            insane = -TELE_SETTLE;
            phase = PH_TRACK;
            continue;
        case PH_TRACK: break;
        }

        // ===================== TRACK =====================
        if (sys->mining_paused || sys->pools_unavailable || sys->hardware_fault) { warmup = WARMUP; continue; }

        // (E) NOTFALL-BACKSTOP: Momentanwerte max(roh,ema), IMMER (auch Warmup). op stark runter (V+f).
        float chip_now = fmaxf(chip_raw, ema_chip), vr_now = fmaxf(vr_raw, ema_vr), pw_now = fmaxf(pw_raw, ema_power);
        if (chip_now > target + CHIP_EMERG || vr_now > VR_SOFT || pw_now > P_CAP) {
            ESP_LOGW(TAG, "NOTFALL op %d->%d chip=%.1f/%.0f vr=%.0f P=%.1fW", op, (op>4?op-4:0), chip_now, target, vr_now, pw_now);
            op = apply_op(op - 4, &last_v, &last_f); up_streak=0; dwell=DWELL_NEAR;
            continue;
        }
        // (T) TELEMETRIE-PLAUSIBILITAET / V-Untergrenze ertasten.
        //  Liegt die gemessene Hashrate voellig neben der Soll-Hashrate, sind die
        //  ASIC-Register (und damit die Fehlerrate) nicht vertrauenswuerdig. Ursache
        //  in der Praxis: V unter der Mindest-Betriebsspannung dieses Exemplars.
        //  -> Load-Line anheben (RAM-only) und frisch bewerten. Laeuft auch im Warmup.
        float hr_meas = sys->hashrate_1m > 0.0f ? sys->hashrate_1m : sys->current_hashrate;
        float hr_exp  = pm->expected_hashrate;
        bool  tele_sane = true;
        if (hr_exp > 0.0f && hr_meas > 0.0f) {
            float ratio = hr_meas / hr_exp;
            tele_sane = (ratio < TELE_HI && ratio > TELE_LO);
        }
        if (!tele_sane) {
            if (++insane >= TELE_PROOF) {
                if (trim_up(op)) {
                    ESP_LOGW(TAG, "Telemetrie unplausibel (hr=%.0f soll=%.0f) -- Load-Line +%d mV (Trim=%d) f=%.1f",
                             hr_meas, hr_exp, V_TRIM_STEP, g_v_trim, f_nvs);
                    op = apply_op(op, &last_v, &last_f);   // V neu schreiben, f unveraendert
                    warmup = WARMUP; up_streak = 0; dwell = DWELL_NEAR;
                    insane = -TELE_SETTLE;                 // Totzeit: 60-s-Mittel leerlaufen lassen
                } else {
                    ESP_LOGE(TAG, "Telemetrie unplausibel, Trim erschoepft/geklemmt (hr=%.0f soll=%.0f Trim=%d)"
                             " -- op senken", hr_meas, hr_exp, g_v_trim);
                    op = apply_op(op - 1, &last_v, &last_f);   // tiefer => Load-Line loest sich von V_MAX
                    warmup = WARMUP; up_streak = 0; dwell = DWELL_NEAR; insane = 0;
                }
            }
        } else if (insane) {
            insane = 0;
        }

        if (warmup > 0) { warmup--; ema_chip=chip_raw; ema_vr=vr_raw; ema_power=pw_raw; ema_err=err_raw; ema_fan=fan_raw; continue; }
        if (dwell > 0)  { dwell--; continue; }
        if (fabsf(f_act - f_nvs) >= 3.0f) continue;      // nie waehrend f-Rampe

        bool no_headroom_forced = (!fan_reserve && manual_f >= 100);   // kalter Chip taeuscht Headroom
        bool reserve = !no_headroom_forced
            && (fan_reserve ? ema_fan < FAN_HEADROOM : ema_chip < target - 3.0f)
            && ema_power < P_CAP - M_PW && ema_vr < VR_SOFT - 6.0f;
        // Fehlerrate nur bewerten, wenn die Register plausibel lesen (sonst Muell-
        // Stress => Dauer-Kleben am Boden). Thermik/VR stammen aus anderen Sensoren
        // und bleiben immer gueltig.
        bool stress  = (tele_sane && ema_err > ERR_MAX)
            || (fan_reserve ? ema_fan >= FAN_HI : ema_chip > target + 1.0f)
            || (ema_vr > VR_SOFT - 3.0f);

        if (stress) {
            // Fehler und Hitze haben VERSCHIEDENE Ursachen und brauchen verschiedene
            // Antworten: Rechenfehler bei gegebener Frequenz = zu wenig Spannung;
            // Hitze/VR = zu hohe Frequenz. Deshalb bei rein fehlerbedingtem Stress
            // (Thermik unauffaellig, Leistungsreserve da) ZUERST die Load-Line dieses
            // Exemplars anheben -- und erst wenn der Trim erschoepft ist, op senken.
            // Sonst pendelt ein spannungshungriger Chip endlos: hoch, Fehler, runter
            // (bit2 bei 1180 mV: op 1->0 wegen err=2.04 %).
            bool thermal = (fan_reserve ? ema_fan >= FAN_HI : ema_chip > target + 1.0f)
                        || (ema_vr > VR_SOFT - 3.0f);
            if (!thermal && tele_sane && ema_err > ERR_MAX && ema_power < P_CAP - M_PW
                && trim_up(op)) {
                ESP_LOGW(TAG, "Fehler ohne Thermik (err=%.2f%%) -- Load-Line +%d mV (Trim=%d) f=%.1f",
                         ema_err, V_TRIM_STEP, g_v_trim, f_nvs);
                op = apply_op(op, &last_v, &last_f);       // nur V hoch, f unveraendert
                // Spannung wirkt sofort; es muss nur die Fehler-EMA nachziehen.
                warmup = TELE_SETTLE; up_streak = 0; dwell = DWELL_FAR;
                continue;
            }
            // Trim erschoepft/wirkungslos oder Thermik im Spiel -> normaler Abstieg.
            ESP_LOGI(TAG, "op %d->%d [Stress] f=%.1f V=%d chip=%.1f/%.0f fan=%.0f%% vr=%.0f err=%.2f%% P=%.1fW",
                     op, (op>0?op-1:0), f_nvs, v_nvs, ema_chip, target, ema_fan, ema_vr, ema_err, ema_power);
            op = apply_op(op - 1, &last_v, &last_f); up_streak=0; dwell=DWELL_NEAR;
            continue;
        }
        if (reserve && op < N_OP && tele_sane) {          // nie blind (ohne Fehler-Feedback) hoch
            if (++up_streak >= UP_PROOF) {
                // Grobschritt bei GROSSEM Abstand zu allen Grenzen. Im Auto-Fan haelt
                // der PID den Chip am Ziel -> Chip-Temp taugt hier nicht; die
                // Kuehl-Reserve (Luefter deutlich unter FAN_HEADROOM) ist das Signal.
                // Stufenleiter nach Abstand zu den Grenzen. In 6.25er-Schritten waere
                // der Weg 400 -> ~900 MHz > 2 h ("Dümpeln"): weit weg gross, naeher
                // feiner, an der Wand einzeln. Die Fehlerschwelle darf NICHT knapp
                // sein -- ein Chip mit harmlosen ~0.5 % Grundrauschen faellt sonst
                // dauerhaft auf Einzelschritte zurueck (bit1).
                bool err_ok = ema_err < ERR_MAX * 0.5f;                     // < 1 %
                bool far  = err_ok && ema_vr < VR_SOFT - M_VR && ema_power < P_CAP - M_PW
                    && (fan_reserve ? ema_fan < FAN_HEADROOM - M_FAN : ema_chip < target - M_CHIP);
                bool vfar = far && ema_power < P_CAP - 1.5f * M_PW
                    && (fan_reserve ? ema_fan < FAN_HEADROOM - 25.0f : ema_chip < target - 1.5f * M_CHIP);
                int step = vfar ? 8 : (far ? 4 : 1);
                ESP_LOGI(TAG, "op %d->%d [Reserve%s] f=%.1f->%.1f V=%d fan=%.0f%% chip=%.1f/%.0f err=%.2f%% P=%.1fW",
                         op, op+step, vfar?" turbo":(far?" grob":""), f_nvs, f_of_op(op+step), v_nvs,
                         ema_fan, ema_chip, target, ema_err, ema_power);
                op = apply_op(op + step, &last_v, &last_f); up_streak=0; dwell = (step > 1) ? DWELL_FAR : DWELL_NEAR;
            }
            continue;
        }
        up_streak = 0;                                   // in-band -> HALTEN
        ESP_LOGD(TAG, "halte op=%d f=%.1f V=%d (chip=%.1f/%.0f fan=%.0f%% err=%.2f%% P=%.1fW)",
                 op, f_nvs, v_nvs, ema_chip, target, ema_fan, ema_err, ema_power);
    }
}
