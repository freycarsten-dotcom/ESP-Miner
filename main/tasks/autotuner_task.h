#ifndef AUTOTUNER_TASK_H_
#define AUTOTUNER_TASK_H_

// On-Device-Autotuner: regelt die ASIC-Frequenz autonom an die stabile Grenze
// (Thermik / VR-Temp / Hardware-Fehlerrate) und ersetzt so externes Tuning
// (AxeLive/Governor). Spannung bleibt unangetastet. Setzt Werte ueber NVS,
// die der POWER_MANAGEMENT_task binnen ~100 ms mit Rampe anwendet.
void AUTOTUNER_task(void * pvParameters);

#endif /* AUTOTUNER_TASK_H_ */
