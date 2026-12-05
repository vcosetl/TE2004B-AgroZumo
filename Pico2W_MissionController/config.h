/* config.h - Parametros para Pico 2 W (MAX4466 en GP26/ADC0). */

#ifndef CONFIG_H
#define CONFIG_H

#define FS_HZ          8000
#define GOERTZEL_N     256       /* 32 ms; resolucion 31.25 Hz */
#define FFT_N          1024      /* Potencia de 2; resolucion 7.8125 Hz */

#define NUM_TONES      2
#define TONE_FREQS_INIT { 1000.0, 1500.0 }

/* Umbral de deteccion */
#define THRESH_MARGIN  3.0
#define THRESH_MIN     0.002

/* Confirmacion de deteccion */
#define DOMINANCE_ENERGY 4.0
#define CONFIRM_WINDOWS  4

/* Calibracion de ruido: 40 x 32 ms = 1.28 s */
#define CALIB_BLOCKS   40

/* Filtro IIR previo al Goertzel (Butterworth pasa-banda orden 10 por tono).
 *   1 = activo (por defecto) | 0 = sin filtro (comportamiento original, media por bloque)
 * Se puede cambiar al compilar: -DTONE_USE_IIR=0 */
#ifndef TONE_USE_IIR
#define TONE_USE_IIR   1
#endif

/* Bloques descartados tras (re)iniciar el flujo para que el filtro alcance el regimen
 * permanente (la respuesta transitoria del IIR dura ~1000 muestras = 4 bloques). */
#define FILTER_WARMUP_BLOCKS 4

/* 1 = imprime las amplitudes de Goertzel de cada bloque (depuracion). */
#ifndef TONE_DEBUG
#define TONE_DEBUG     0
#endif

#endif
