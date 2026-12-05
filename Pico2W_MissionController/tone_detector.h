#ifndef TONE_DETECTOR_H
#define TONE_DETECTOR_H

#include <stdbool.h>

/*
 * Inicializa ADC, DMA y los dos detectores Goertzel.
 * La calibracion comienza automaticamente y se realiza
 * de forma incremental.
 */
void tone_detector_init(void);

/*
 * Comprueba si DMA termino un bloque.
 * Si termino, procesa las muestras y comienza la siguiente captura.
 * Esta funcion no espera a que termine DMA.
 */
void tone_detector_update(void);

/*
 * Obtiene un evento confirmado:
 *   1 = tono de 1000 Hz
 *   2 = tono de 1500 Hz
 *   0 = no hay evento nuevo
 *
 * El evento se consume al leerlo.
 */
int tone_detector_get_event(void);

/* Indica si la calibracion inicial ya termino. */
bool tone_detector_is_ready(void);

/*
 * Rearma la detección después de terminar una misión.
 * Conserva la calibración y no reinicia ADC ni DMA.
 */
void tone_detector_rearm(void);

#endif