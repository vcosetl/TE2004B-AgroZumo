// rfsim.h - Simulacion a nivel de seguidor de ruta (sin RTOS): robot + camara + route_follow.h.
// Reproduce la logica de run_trip() del firmware: una pose fresca -> rf_update -> comando de motor
// (con pulso opcional) -> pose timeout. Se usa para el algoritmo genetico y para validar.
#ifndef RFSIM_H
#define RFSIM_H
#include <stdio.h>
#include <stdlib.h>
#include "plant.h"
#include "../v6/route_follow.h"
#include "../src_orig/ZumitoConFritos/waypoints.h"
#include "../src_orig/ZumitoConFritos/mission2_waypoints.h"

#define MAXR 96
typedef struct { rf_wp_t wp[MAXR]; int n; int op[MAXR]; const char *name; } route_t;

static double wrap180d(double a){ while(a>=180)a-=360; while(a<-180)a+=360; return a; }
static double heading_of_xy(double dx,double dy){ return wrap180d(atan2(dy,dx)*180/PL_PI + 1.0); }   // modelo de rumbo del firmware: theta = +1*bearing + 1.0
static void r_add(route_t*r,double x,double y,double th,int op){ r->wp[r->n]=(rf_wp_t){x,y,th}; r->op[r->n]=op; r->n++; }
static void r_leg(route_t*r,double x0,double y0,double x1,double y1){ if(hypot(x1-x0,y1-y0)<30) return; double h=heading_of_xy(x1-x0,y1-y0); r_add(r,x0,y0,h,0); r_add(r,x1,y1,h,0); }

static const double BX[3]={0,-660,670}, BY[3]={0,1160,-1120};

static void route_m1(route_t*r){
    r->n=0; r->name="M1";
    r_leg(r,BX[1],BY[1],WAYPOINTS[0].x_mm,WAYPOINTS[0].y_mm);
    for(int i=0;i<NUM_WAYPOINTS;i++){
        int op=0; const char*nm=WAYPOINTS[i].name;
        if(!strcmp(nm,"P4A")||!strcmp(nm,"P7A")||!strcmp(nm,"P10A")||!strcmp(nm,"P13A")) op=1;
        r_add(r,WAYPOINTS[i].x_mm,WAYPOINTS[i].y_mm,WAYPOINTS[i].theta_cdeg/100.0,op); }
    r_leg(r,WAYPOINTS[NUM_WAYPOINTS-1].x_mm,WAYPOINTS[NUM_WAYPOINTS-1].y_mm,BX[1],BY[1]);
}
static void route_m2lap(route_t*r){
    r->n=0; r->name="M2lap";
    for(int i=0;i<MISSION2_NUM_WAYPOINTS;i++) r_add(r,MISSION2_WAYPOINTS[i].x_mm,MISSION2_WAYPOINTS[i].y_mm,MISSION2_WAYPOINTS[i].theta_cdeg/100.0,0);
    r_leg(r,MISSION2_WAYPOINTS[MISSION2_NUM_WAYPOINTS-1].x_mm,MISSION2_WAYPOINTS[MISSION2_NUM_WAYPOINTS-1].y_mm,MISSION2_WAYPOINTS[0].x_mm,MISSION2_WAYPOINTS[0].y_mm);
}

typedef struct {
    double T;            // duracion (s)
    int    fail;         // 1 = RF_ERROR / timeout
    double arr_rms, arr_max;   // error de llegada en rectas (mm)
    double op_max;       // error maximo en waypoints con operacion
    double final_err;    // error en el ultimo waypoint
    double xt_max;       // cross-track maximo en rectas (mm)
    double piv_max;      // error de rumbo al terminar giros (deg)
    int    n_arr;
} met_t;

static met_t rf_run(const route_t*R,const rf_params_t*prm,uint64_t seed,double amp,double tmax_s)
{
    met_t m; memset(&m,0,sizeof m);
    plant_t P; plant_defaults(&P,seed); if(amp>0) plant_randomize(&P,amp);
    rng_t g; g.s=seed*6364136223846793005ULL+1442695040888963407ULL; for(int i=0;i<4;i++) rng_next(&g);
    plant_place(&P,R->wp[0].x_mm,R->wp[0].y_mm,R->wp[0].theta_deg+16*(rng_u(&g)-0.5));
    rf_t rf; rf_init(&rf,R->wp,R->n,prm);
    typedef struct{double t,x,y,th;} hs_t; static __thread hs_t H[512]; int hn=0;
    double next_cam=0.05; double deliver_t=-1, dx=0,dy=0,dth=0; int pend=0;
    int pulse_active=0; double pulse_end=0; double last_fresh=0; int prev_idx=0; rf_state_t prev_state=rf.state;
    double sse=0;
    for(long step=0; step*0.001<tmax_s; step++){
        double t=step*0.001;
        plant_step(&P,0.001);
        H[hn%512]=(hs_t){P.t,P.x,P.y,P.th}; hn++;
        if(t>=next_cam){
            next_cam+=P.cam_period_s;
            double lat=P.cam_lat_s+P.cam_lat_jit_s*(2*rng_u(&P.rng)-1), tq=P.t-lat; hs_t s=H[(hn-1)%512];
            for(int k=1;k<=hn&&k<512;k++){ s=H[(hn-k)%512]; if(s.t<=tq) break; }
            if(rng_u(&P.rng)>=P.cam_drop){ dx=s.x+P.cam_sxy_mm*rng_n(&P.rng); dy=s.y+P.cam_sxy_mm*rng_n(&P.rng);
                dth=s.th*180/PL_PI+P.cam_sth_deg*rng_n(&P.rng); deliver_t=t+0.004; pend=1; }
        }
        if(pend && t>=deliver_t){
            pend=0; last_fresh=t;
            rf_pose_t p={dx,dy,wrap180d(dth)}; rf_cmd_t cmd;
            uint32_t now_ms=(uint32_t)(t*1000);
            int running=rf_update(&rf,&p,now_ms,&cmd);
            P.cmdL=cmd.left; P.cmdR=cmd.right; pulse_active=cmd.pulse_ms>0; pulse_end=t+cmd.pulse_ms/1000.0;
            // metricas al cambiar de segmento
            if(rf.idx!=prev_idx){
                int i=prev_idx;
                if(prev_state==RF_STRAIGHT && i+1<R->n){
                    double e=hypot(P.x-R->wp[i+1].x_mm,P.y-R->wp[i+1].y_mm);
                    m.arr_rms+=e*e; m.n_arr++; if(e>m.arr_max)m.arr_max=e; if(R->op[i+1]&&e>m.op_max)m.op_max=e;
                } else if(prev_state==RF_PIVOT && i+2<R->n){
                    double tgt=atan2(R->wp[i+2].y_mm-R->wp[i+1].y_mm,R->wp[i+2].x_mm-R->wp[i+1].x_mm)*180/PL_PI;
                    double e=fabs(wrap180d(P.th*180/PL_PI-tgt)); if(e>m.piv_max)m.piv_max=e;
                }
                prev_idx=rf.idx; prev_state=rf.state;
            }
            if(rf.state==RF_STRAIGHT){ const rf_wp_t*a=&R->wp[rf.idx],*b=&R->wp[rf.idx+1]; double L=hypot(b->x_mm-a->x_mm,b->y_mm-a->y_mm);
                double ux=(b->x_mm-a->x_mm)/L, uy=(b->y_mm-a->y_mm)/L, rx=P.x-a->x_mm, ry=P.y-a->y_mm, s=rx*ux+ry*uy, ect=fabs(ux*ry-uy*rx);
                if(s>40&&s<L-40&&ect>m.xt_max) m.xt_max=ect; }
            prev_state=rf.state;
            if(!running){
                P.cmdL=P.cmdR=0;
                if(rf.state==RF_DONE){ m.T=(rf.end_ms-rf.start_ms)/1000.0; m.final_err=hypot(P.x-R->wp[R->n-1].x_mm,P.y-R->wp[R->n-1].y_mm); break; }
                m.fail=1; m.T=t; break; }
        }
        if(pulse_active && t>=pulse_end){ P.cmdL=P.cmdR=0; pulse_active=0; }
        if(t-last_fresh>0.300) { P.cmdL=P.cmdR=0; pulse_active=0; }
        if((step+1)*0.001>=tmax_s){ m.fail=1; m.T=tmax_s; }
    }
    if(m.n_arr) m.arr_rms=sqrt(m.arr_rms/m.n_arr);
    return m;
}

// Costo (segundos equivalentes): tiempo + penalizaciones de precision / fallo.
// RFPREC=1 (variable de entorno) usa limites mas estrictos = perfil "preciso".
static int rf_prec_mode(void){ static int v=-1; if(v<0){ const char*e=getenv("RFPREC"); v=(e&&e[0]=='1'); } return v; }
static double rf_cost(const met_t*m){
    double J=m->T;
    if(m->fail) return J+3000.0;
    #define EX(v,lim) ((v)>(lim)?(v)-(lim):0.0)
    if(rf_prec_mode()){
        J += 0.60*EX(m->arr_max,30) + 0.80*EX(m->op_max,20) + 0.80*EX(m->final_err,25) + 0.20*EX(m->xt_max,50) + 0.80*EX(m->piv_max,6);
        J += 0.05*m->arr_rms;
    } else {
        J += 0.20*EX(m->arr_max,45) + 0.40*EX(m->op_max,30) + 0.50*EX(m->final_err,40) + 0.10*EX(m->xt_max,70) + 0.50*EX(m->piv_max,8);
        J += 0.02*m->arr_rms;
    }
    return J;
}
#endif
