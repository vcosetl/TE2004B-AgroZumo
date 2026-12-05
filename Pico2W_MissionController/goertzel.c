#include "goertzel.h"
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void goertzel_init(goertzel_t *g, double freq_hz, double fs_hz, int n_block)
{
    double w = 2.0 * M_PI * freq_hz / fs_hz;
    g->freq_hz = freq_hz;
    g->cos_w   = cos(w);
    g->sin_w   = sin(w);
    g->coeff   = 2.0 * g->cos_w;
    g->n_block = n_block;
    goertzel_reset(g);
}

void goertzel_reset(goertzel_t *g)
{
    g->s1 = 0.0;      /* v(-1) = 0 */
    g->s2 = 0.0;      /* v(-2) = 0 */
    g->count = 0;
}

int goertzel_feed(goertzel_t *g, double x)
{
    double v = g->coeff * g->s1 - g->s2 + x;   /* ec. 8.71 */
    g->s2 = g->s1;
    g->s1 = v;
    g->count++;
    return g->count >= g->n_block;
}

double goertzel_power(const goertzel_t *g)
{
    /* ec. 8.74: v(N-1)^2 + v(N-2)^2 - 2cos(w) v(N-1) v(N-2) */
    return g->s1 * g->s1 + g->s2 * g->s2 - g->coeff * g->s1 * g->s2;
}

double goertzel_amplitude(const goertzel_t *g)
{
    double p = goertzel_power(g);
    if (p < 0.0) p = 0.0;                       /* proteccion numerica */
    return 2.0 * sqrt(p) / (double)g->n_block;
}

double goertzel_book(const double *x, int N, double k, double *re, double *im)
{
    double w = 2.0 * M_PI * k / N;
    double c = 2.0 * cos(w);
    double v = 0.0, v1 = 0.0, v2 = 0.0;         /* v(n), v(n-1), v(n-2) */
    double yr = 0.0, yi = 0.0;
    for (int n = 0; n <= N; n++) {              /* N+1 iteraciones, x(N) = 0 */
        double xn = (n < N) ? x[n] : 0.0;
        v = c * v1 - v2 + xn;                   /* ec. 8.71 */
        /* y(n) = v(n) - W^k v(n-1), W^k = cos(w) - j sin(w)  (ec. 8.72) */
        yr = v - cos(w) * v1;
        yi =     sin(w) * v1;
        v2 = v1;
        v1 = v;
    }
    /* Tras el bucle: v1 = v(N), v2 = v(N-1) */
    if (re) *re = yr;
    if (im) *im = yi;
    return v1 * v1 + v2 * v2 - c * v1 * v2;     /* ec. 8.74 */
}