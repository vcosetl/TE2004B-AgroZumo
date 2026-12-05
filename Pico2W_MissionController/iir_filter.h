/* iir_filter.h - Banco IIR pasa-banda previo al Goertzel (portado de dsp_v2_clean_filtros).
 *
 * Cada muestra x se convierte en NUM_TONES senales y[j], una por bin de Goertzel:
 *   y[j] = IIR_j(x)   (el bin j lee la salida de la rama SOS de su propio tono)
 *
 * Cada rama es un Butterworth pasa-banda de orden 10 (5 biquads en cascada, forma
 * directa II transpuesta, aritmetica double). El estado se conserva entre bloques:
 * el flujo de muestras debe ser CONTINUO (ver tone_detector.c).
 */
#ifndef IIR_FILTER_H
#define IIR_FILTER_H

void        iir_filter_reset(void);                    /* estados a cero */
void        iir_filter_process(double x, double y[]);  /* y[0..NUM_TONES-1] */
const char *iir_filter_name(void);

#endif
