/* goertzel.h - Algoritmo de Goertzel (Tan & Jiang, sec. 8.11.3, ecs. 8.68-8.77).
 *
 * Recursion (filtro IIR de 2o orden, Forma Directa II):
 *     v(n) = 2*cos(w)*v(n-1) - v(n-2) + x(n),      w = 2*pi*f/Fs = 2*pi*k/N
 *
 * Energia espectral sin aritmetica compleja (ec. 8.74), tras N muestras:
 *     |X|^2 = v(N-1)^2 + v(N-2)^2 - 2*cos(w)*v(N-1)*v(N-2)
 *
 * Es equivalente a la ec. 8.74 del libro (que usa el paso extra x(N)=0, es decir N+1
 * iteraciones): ambas dan el mismo |X|^2 porque difieren solo en un factor de fase
 * de modulo 1. Se usa la forma de N iteraciones, apta para flujo en tiempo real.
 *
 * Amplitud de una senoide: A = (2/N)*sqrt(|X|^2)  (espectro unilateral).
 * El libro define el espectro bilateral A = (1/N)*sqrt(|X|^2); el unilateral es el doble.
 */
#ifndef GOERTZEL_H
#define GOERTZEL_H

typedef struct {
    double freq_hz;   /* frecuencia objetivo                      */
    double coeff;     /* 2*cos(2*pi*f/Fs)                         */
    double cos_w, sin_w;
    double s1, s2;    /* v(n-1), v(n-2)                           */
    int    n_block;   /* longitud del bloque N                    */
    int    count;     /* muestras procesadas en el bloque actual  */
} goertzel_t;

void   goertzel_init(goertzel_t *g, double freq_hz, double fs_hz, int n_block);
void   goertzel_reset(goertzel_t *g);

/* Procesa una muestra. Devuelve 1 cuando completa un bloque de N muestras. */
int    goertzel_feed(goertzel_t *g, double x);

/* Energia |X|^2 y amplitud unilateral del bloque recien completado. */
double goertzel_power(const goertzel_t *g);
double goertzel_amplitude(const goertzel_t *g);

/* Version "del libro" (ecs. 8.70-8.73) con X(k) complejo, para validacion.
 * k: indice de bin (puede ser no entero), x[0..N-1]. Devuelve |X|^2. */
double goertzel_book(const double *x, int N, double k, double *re, double *im);

#endif