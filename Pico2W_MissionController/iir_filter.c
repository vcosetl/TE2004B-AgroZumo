#include "iir_filter.h"
#include "config.h"
#include "filter_coeffs.h"

_Static_assert(NUM_TONES == IIR_BRANCHES,
               "El banco IIR tiene una rama por cada tono");
_Static_assert(FS_HZ == 8000,
               "Los coeficientes IIR estan disenados para Fs = 8000 Hz");

/* Cascada de biquads en forma directa II transpuesta (double):
 *   y = b0 x + z1 ;  z1 = b1 x - a1 y + z2 ;  z2 = b2 x - a2 y          */
static double iir_z1[IIR_BRANCHES][IIR_SECTIONS];
static double iir_z2[IIR_BRANCHES][IIR_SECTIONS];

static double iir_step(int branch, double x)
{
    for (int i = 0; i < IIR_SECTIONS; i++) {
        const double *c = IIR_SOS[branch][i];
        double y = c[0] * x + iir_z1[branch][i];
        iir_z1[branch][i] = c[1] * x - c[3] * y + iir_z2[branch][i];
        iir_z2[branch][i] = c[2] * x - c[4] * y;
        x = y;
    }
    return x;
}

void iir_filter_reset(void)
{
    for (int j = 0; j < IIR_BRANCHES; j++) {
        for (int i = 0; i < IIR_SECTIONS; i++) {
            iir_z1[j][i] = 0.0;
            iir_z2[j][i] = 0.0;
        }
    }
}

void iir_filter_process(double x, double y[])
{
    for (int j = 0; j < IIR_BRANCHES; j++) {
        y[j] = iir_step(j, x);
    }
}

const char *iir_filter_name(void)
{
    return "IIR Butterworth BP orden 10 (2 x 5 biquads, double)";
}
