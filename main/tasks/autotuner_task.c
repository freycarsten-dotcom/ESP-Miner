// ============================================================================
//  autotuner_task.c  --  autonome Frequenz-Regelung fuer BM1370 (Gamma)
// ----------------------------------------------------------------------------
//  Portiert aus dem extern erprobten Python-Governor. Ziel: die Frequenz an
//  der nachhaltig stabilen Grenze halten, ohne externes AxeLive.
//
//  Regelgroesse: ASIC-Frequenz (Spannung bleibt wie konfiguriert). Der Task
//  liest nur Telemetrie und schreibt die Frequenz nach NVS; der
//  POWER_MANAGEMENT_task wendet sie binnen ~100 ms mit 6.25-MHz-Rampe und
//  UART-Single-Writer-Sicherheit an. Zwei Decken begrenzen nach oben:
//   - Fehler-Decke: steigt errorPercentage ueber ERR_MAX, wird die Frequenz
//     gesenkt und die gelernte Decke (NVS) heruntergesetzt. Kaltes Silizium
//     kann mehr: periodisch wird die Decke testweise wieder angehoben.
//   - thermische Decke: ueberschreitet die Chip-Temp das (Fan-)Ziel, wird
//     gesenkt; der Luefter-PID haelt die Temp, der Autotuner den Takt.
//  Harte Grenzen (F_MIN/F_MAX) plus die HW-Backstops (PLL-Divider, TPS546)
//  liegen darunter. Bei Overheat/Fault/Pause/kein-Pool wird nicht geregelt.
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

#define POLL_MS         20000    // Regelintervall (Thermik aendert sich langsam)
#define STEP_MHZ        6.25f    // = PLL-Rampen-Schritt
#define BIG_STEP_MHZ    25.0f    // Notfall-Absenkung
#define F_MIN           400.0f   // harte Untergrenze
#define F_MAX           700.0f   // harte Obergrenze (BM1370 konservativ)
#define ERR_MAX         2.0f     // % HW-Fehlerrate = Stabilitaetsgrenze
#define VR_SOFT         88.0f    // weit unter Firmware-Cutoff (105 C)
#define CHIP_EMERG      8.0f     // Ziel + n -> Notfall-Absenkung
#define REPROBE_ITERS   90       // ~30 min: Fehler-Decke testweise anheben

void AUTOTUNER_task(void * pvParameters)
{
    GlobalState * GLOBAL_STATE = (GlobalState *) pvParameters;
    SystemModule * sys = &GLOBAL_STATE->SYSTEM_MODULE;
    PowerManagementModule * pm = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    ESP_LOGI(TAG, "Starting");

    // Gelernte Fehler-Decke aus NVS (0 = ungelernt -> volle F_MAX).
    float ceil = nvs_config_get_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ);
    if (ceil < F_MIN || ceil > F_MAX) ceil = F_MAX;
    int reprobe = 0;

    TickType_t wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(POLL_MS));

        if (!nvs_config_get_bool(NVS_CONFIG_AUTOTUNE_ENABLE)) continue;
        // Nur regeln, wenn sauber gemint wird (wie die Guard-Klauseln des Fan-Tasks).
        if (nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE) ||
            sys->mining_paused || sys->pools_unavailable || sys->hardware_fault) continue;

        float chip = pm->chip_temp2_avg > pm->chip_temp_avg ? pm->chip_temp2_avg : pm->chip_temp_avg;
        if (chip <= 0.0f) continue;              // Sensor noch nicht bereit
        float vr = pm->vr_temp;
        float err = sys->error_percentage;
        float pw = pm->power;
        float target = (float) nvs_config_get_u16(NVS_CONFIG_TEMP_TARGET);
        float freq = nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);
        float nf = freq;
        const char * why = NULL;

        if (chip > target + CHIP_EMERG || vr > VR_SOFT) {
            nf = freq - BIG_STEP_MHZ; why = "Notfall Temp/VR";
        } else if (err > ERR_MAX) {
            nf = freq - STEP_MHZ; why = "Fehlerrate";
            if (nf < ceil) {                     // Decke lernen (nur runter)
                ceil = nf;
                nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil);
            }
        } else if (chip > target + 1.0f) {
            nf = freq - STEP_MHZ; why = "thermisch";
        } else if (chip < target - 2.0f && err < ERR_MAX * 0.5f) {
            if (freq < ceil - 0.01f) {
                nf = freq + STEP_MHZ; why = "Spielraum";
            } else if (++reprobe >= REPROBE_ITERS && ceil < F_MAX) {
                ceil = fminf(F_MAX, ceil + STEP_MHZ);   // kaltes Silizium: Decke testen
                nvs_config_set_float(NVS_CONFIG_AUTOTUNE_CEIL_FREQ, ceil);
                nf = freq + STEP_MHZ; why = "Decke-Reprobe"; reprobe = 0;
            }
        }

        if (nf < F_MIN) nf = F_MIN;
        if (nf > F_MAX) nf = F_MAX;
        if (nf > ceil) nf = ceil;                // nie ueber die gelernte Decke

        if (fabsf(nf - freq) > 0.01f) {
            nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, nf);
            ESP_LOGI(TAG, "%.2f -> %.2f MHz [%s] chip=%.1f/%.0f vr=%.0f err=%.2f%% P=%.1fW ceil=%.1f",
                     freq, nf, why, chip, target, vr, err, pw, ceil);
        } else {
            ESP_LOGD(TAG, "halte %.2f MHz (chip=%.1f/%.0f vr=%.0f err=%.2f%% ceil=%.1f)",
                     freq, chip, target, vr, err, ceil);
        }
    }
}
