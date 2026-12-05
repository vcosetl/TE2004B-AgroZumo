// plant.h - Modelo fisico del Zumo 2040 + camara + sensores (cabecera unica, C puro).
// Convenciones: x,y en mm; theta en rad, CCW positivo, 0 = +x (igual que la camara).
// Comandos de motor en las unidades de motors_set_speeds() (+-6000).
#ifndef PLANT_H
#define PLANT_H
#include <math.h>
#include <stdint.h>
#include <string.h>

#define PL_PI 3.14159265358979323846

typedef struct { uint64_t s; } rng_t;
static inline uint64_t rng_next(rng_t *r){ r->s ^= r->s<<13; r->s ^= r->s>>7; r->s ^= r->s<<17; return r->s; }
static inline double rng_u(rng_t *r){ return (rng_next(r)>>11) * (1.0/9007199254740992.0); }
static inline double rng_n(rng_t *r){ double u=rng_u(r)+1e-12,v=rng_u(r); return sqrt(-2*log(u))*cos(2*PL_PI*v); }

typedef struct {
    // --- parametros del robot (nominales, ver README: valores supuestos, no medidos) ---
    double k_v;        // mm/s por unidad de motor por encima de la zona muerta
    double dead_str;   // zona muerta en recta (unidades)
    double dead_spin;  // zona muerta en giro sobre su eje (friccion de orugas)
    double track_w;    // separacion entre orugas (mm)
    double tau;        // constante de tiempo del motor (s)
    double asym;       // desbalance derecha/izquierda (1.0 = simetrico)
    double turn_eff;   // eficiencia de giro (deslizamiento de orugas), <1
    double stick;      // amplitud de stick-slip (fraccion de velocidad)
    // --- giroscopio ---
    double gyro_bias_dps, gyro_noise_dps, gyro_scale;
    // --- camara ---
    double cam_period_s, cam_lat_s, cam_lat_jit_s, cam_sxy_mm, cam_sth_deg, cam_drop;
    // --- estado ---
    double x, y, th, vl, vr, t;
    int cmdL, cmdR;
    double stick_l, stick_r, stick_t;   // factores de stick-slip actuales
    rng_t rng;
} plant_t;

static inline void plant_defaults(plant_t *p, uint64_t seed)
{
    memset(p, 0, sizeof *p);
    p->k_v=0.110; p->dead_str=420; p->dead_spin=900; p->track_w=92; p->tau=0.06;
    p->asym=1.0; p->turn_eff=0.80; p->stick=0.10;
    p->gyro_bias_dps=0.35; p->gyro_noise_dps=0.25; p->gyro_scale=1.0;
    p->cam_period_s=0.100; p->cam_lat_s=0.170; p->cam_lat_jit_s=0.025;
    p->cam_sxy_mm=2.0; p->cam_sth_deg=0.8; p->cam_drop=0.02;
    p->stick_l=p->stick_r=1.0;
    p->rng.s = seed*2654435761ULL + 88172645463325252ULL;
    for(int i=0;i<8;i++) rng_next(&p->rng);
}

// Variacion aleatoria de parametros (para pruebas de robustez). amp = 0..1
static inline void plant_randomize(plant_t *p, double amp)
{
    #define VAR(f,rel) p->f *= 1.0 + amp*(rel)*(2*rng_u(&p->rng)-1)
    VAR(k_v,0.20); VAR(dead_str,0.25); VAR(dead_spin,0.20); VAR(track_w,0.06);
    VAR(tau,0.4); VAR(asym,0.06); VAR(turn_eff,0.15); VAR(stick,0.5);
    VAR(cam_lat_s,0.25); VAR(cam_sxy_mm,0.5); VAR(cam_sth_deg,0.5);
    p->gyro_bias_dps *= 1.0 + amp*(2*rng_u(&p->rng)-1);
    p->gyro_scale *= 1.0 + amp*0.04*(2*rng_u(&p->rng)-1);
    #undef VAR
}

static inline void plant_place(plant_t *p, double x, double y, double th_deg)
{
    p->x=x; p->y=y; p->th=th_deg*PL_PI/180.0; p->vl=p->vr=0; p->cmdL=p->cmdR=0;
}

static inline double pl_wrap(double a){ while(a>PL_PI)a-=2*PL_PI; while(a<-PL_PI)a+=2*PL_PI; return a; }

// velocidad objetivo de una oruga para el comando u (zona muerta + ganancia)
static inline double pl_track_target(const plant_t *p, double u, double dead, double gain, double stick)
{
    double a = fabs(u) - dead;
    if (a <= 0) return 0.0;
    return (u>0?1:-1) * a * p->k_v * gain * stick;
}

// avanza la simulacion dt segundos con los comandos actuales
static inline void plant_step(plant_t *p, double dt)
{
    double uL=p->cmdL, uR=p->cmdR;
    double s = fabs(uL-uR) / (fabs(uL)+fabs(uR)+1e-9);   // 0 recta ... 1 giro puro
    if (uL*uR >= 0) s = (fabs(uL)+fabs(uR) < 1e-9) ? 0 : fabs(uL-uR)/(fabs(uL)+fabs(uR));
    else s = 1.0;
    double dead = p->dead_str + (p->dead_spin - p->dead_str) * s;
    p->stick_t += dt;
    if (p->stick_t > 0.12) {            // stick-slip: factor aleatorio por tramo de 120 ms
        p->stick_t = 0;
        p->stick_l = 1.0 + p->stick*(2*rng_u(&p->rng)-1);
        p->stick_r = 1.0 + p->stick*(2*rng_u(&p->rng)-1);
    }
    double tl = pl_track_target(p, uL, dead, 1.0, p->stick_l);
    double tr = pl_track_target(p, uR, dead, p->asym, p->stick_r);
    double a = dt/(p->tau+dt);
    p->vl += a*(tl-p->vl); p->vr += a*(tr-p->vr);
    double v = 0.5*(p->vl+p->vr);
    double w = (p->vr-p->vl)/p->track_w * p->turn_eff;      // rad/s, CCW +
    p->x += v*cos(p->th)*dt; p->y += v*sin(p->th)*dt; p->th = pl_wrap(p->th + w*dt);
    p->t += dt;
}

static inline double plant_yaw_rate_dps(const plant_t *p)
{
    return ((p->vr-p->vl)/p->track_w*p->turn_eff) * 180.0/PL_PI;
}

// ---- Sensores IR del piso: barra de 5 al frente. Valor crudo (mas alto = mas oscuro) ----
// Zona blanca: esquina (kind=1). Gris en el resto.
typedef struct { double wx0, wy1; } floor_t;       // blanco si x >= wx0 && y <= wy1
static const double PL_GRAY[5] = {84,74,54,60,98};
static inline void plant_ir(plant_t *p, const floor_t *f, uint16_t out[5])
{
    static const double lat[5] = {-36,-18,0,18,36};
    double fwd = 30.0;
    for (int i=0;i<5;i++){
        double sx = p->x + fwd*cos(p->th) - lat[i]*sin(p->th);
        double sy = p->y + fwd*sin(p->th) + lat[i]*cos(p->th);
        int white = (sx >= f->wx0 && sy <= f->wy1);
        double v = white ? 5.0 + 2.0*rng_n(&p->rng) : PL_GRAY[i] + 3.0*rng_n(&p->rng);
        if (v<0) v=0; if (v>1024) v=1024;
        out[i] = (uint16_t)(v+0.5);
    }
}
#endif
