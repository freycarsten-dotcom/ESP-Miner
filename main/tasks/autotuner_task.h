#ifndef AUTOTUNER_TASK_H_
#define AUTOTUNER_TASK_H_

// On-Device-Autotuner: Kaskaden-Governor, der ASIC-FREQUENZ UND -SPANNUNG
// autonom an den nachhaltig stabilen Betriebspunkt regelt (Thermik / VR-Temp /
// Hardware-Fehlerrate / Leistung) und so externes Tuning (AxeLive/Governor)
// ersetzt. Schnelle Achse Frequenz, langsame Achse Spannung; pro Tick nur eine.
// Setzt Werte ueber NVS, die der POWER_MANAGEMENT_task binnen ~100 ms anwendet.
void AUTOTUNER_task(void * pvParameters);

#endif /* AUTOTUNER_TASK_H_ */
