// sim_main.c - Harness: ejecuta el firmware REAL (ZumitoConFritos.c) en PC con un robot simulado.
#define _GNU_SOURCE
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include "plant.h"
#include "simcore.h"
#include "mcp2515.h"

extern int fw_main(void);
unsigned g_sim_bz_wrap, g_sim_bz_level;
spi_hw_t g_sim_spi0;
uint16_t line_sensors[5];

// ---------------- Modelo fisico compartido ----------------
static plant_t P; static floor_t FL = { 400.0, -960.0 };
static pthread_mutex_t PM = PTHREAD_MUTEX_INITIALIZER;
static double last_sync_s = 0;
static void sync_locked(void){
    double now = sim_now_us()/1e6;
    while (last_sync_s < now - 1e-9) { double dt = now-last_sync_s; if (dt>0.002) dt=0.002; plant_step(&P, dt); last_sync_s += dt; }
}
// ---- estadisticas de la verdad ----
static double g_dist_mm = 0, g_prev_x, g_prev_y; static int g_prev_ok=0;
static FILE *g_truth;

void sim_motors(int l,int r){ pthread_mutex_lock(&PM); sync_locked(); if(l>6000)l=6000; if(l<-6000)l=-6000; if(r>6000)r=6000; if(r<-6000)r=-6000; P.cmdL=l; P.cmdR=r; pthread_mutex_unlock(&PM); }
void sim_lines(uint16_t o[5]){ pthread_mutex_lock(&PM); sync_locked(); plant_ir(&P,&FL,o); pthread_mutex_unlock(&PM); }
double sim_gyro_dps(void){ pthread_mutex_lock(&PM); sync_locked(); double v=plant_yaw_rate_dps(&P)*P.gyro_scale+P.gyro_bias_dps+P.gyro_noise_dps*rng_n(&P.rng); pthread_mutex_unlock(&PM); return v; }
static volatile int g_btn_c;
int sim_buttons(int w){ return (w==2)?g_btn_c:0; }
int sim_getchar(void){ return -1; }
void sim_gpio_led(int on){ (void)on; }
void sim_buzzer(unsigned hz){ (void)hz; }

int i2c_write_timeout_us(void*i,uint8_t a,const uint8_t*s,size_t n,int ns,unsigned t){ (void)i;(void)a;(void)ns;(void)t; extern uint8_t g_i2c_reg; if(n>=1) g_i2c_reg=s[0]; return (int)n; }
uint8_t g_i2c_reg;
int i2c_read_timeout_us(void*i,uint8_t a,uint8_t*d,size_t n,int ns,unsigned t){
    (void)i;(void)a;(void)ns;(void)t;
    if (g_i2c_reg==0x0F){ d[0]=0x6C; return (int)n; }
    if (g_i2c_reg==0x26 && n==2){ double dps=sim_gyro_dps(); int v=(int)lround(dps/0.0175); if(v>32767)v=32767; if(v<-32768)v=-32768; d[0]=v&0xFF; d[1]=(v>>8)&0xFF; return 2; }
    memset(d,0,n); return (int)n; }

// ---------------- CAN simulado ----------------
typedef struct { uint32_t id; uint8_t dlc, d[8]; } cf_t;
static cf_t rxq[256]; static int rx_h, rx_n; static pthread_mutex_t CM = PTHREAD_MUTEX_INITIALIZER;
static void can_push(uint32_t id,uint8_t dlc,const uint8_t*d){ pthread_mutex_lock(&CM); if(rx_n<256){ cf_t*f=&rxq[(rx_h+rx_n)%256]; f->id=id; f->dlc=dlc; memcpy(f->d,d,dlc); rx_n++; } pthread_mutex_unlock(&CM); }
int sim_can_available(void){ pthread_mutex_lock(&CM); int r=rx_n>0; pthread_mutex_unlock(&CM); return r; }
int sim_can_read(uint32_t*id,uint8_t*dlc,uint8_t d[8]){ pthread_mutex_lock(&CM); if(!rx_n){pthread_mutex_unlock(&CM);return 0;} cf_t f=rxq[rx_h]; rx_h=(rx_h+1)%256; rx_n--; pthread_mutex_unlock(&CM); *id=f.id; *dlc=f.dlc; memcpy(d,f.d,8); return 1; }
static volatile int n_finished, n_running, last_status=-1;
int sim_can_send(uint32_t id,uint8_t dlc,const uint8_t d[8]){ (void)dlc; if(id==0x202){ if(d[0]==0){ n_finished++; } else n_running++; last_status=d[0]; } return 1; }
void mcp2515_init(void){} void mcp2515_reset(void){}
uint8_t mcp2515_read_register(uint8_t a){(void)a;return 0;} void mcp2515_write_register(uint8_t a,uint8_t v){(void)a;(void)v;}
void mcp2515_modify_register(uint8_t a,uint8_t m,uint8_t v){(void)a;(void)m;(void)v;} uint8_t mcp2515_read_status(void){return 0;}
bool mcp2515_set_mode(uint8_t m){(void)m;return true;} bool mcp2515_set_bitrate_500kbps_8mhz(void){return true;}
bool mcp2515_send_message(const can_frame_t*f){ return sim_can_send(f->id,f->dlc,f->data); }
bool mcp2515_message_available(void){ return sim_can_available(); }
bool mcp2515_read_message(can_frame_t*f){ uint32_t id; uint8_t dlc; if(!sim_can_read(&id,&dlc,f->data)) return false; f->id=id; f->dlc=dlc; return true; }

// ---------------- printf del firmware (capturado) ----------------
#define MAXW 16
static char *watch_pat[MAXW]; static volatile int watch_cnt[MAXW]; static int nwatch;
static FILE *g_log; static pthread_mutex_t LM = PTHREAD_MUTEX_INITIALIZER;
int watch_add(const char*p){ watch_pat[nwatch]=strdup(p); return nwatch++; }
int sim_printf(const char *fmt, ...){
    char b[1024]; va_list ap; va_start(ap,fmt); int n=vsnprintf(b,sizeof b,fmt,ap); va_end(ap);
    pthread_mutex_lock(&LM);
    fprintf(g_log,"[%8.3f] %s",sim_now_us()/1e6,b);
    for(int i=0;i<nwatch;i++) if(strstr(b,watch_pat[i])) watch_cnt[i]++;
    pthread_mutex_unlock(&LM); return n; }
int sim_putchar(int c){ (void)c; return c; }

// ---------------- Camara + registro de la verdad ----------------
typedef struct { double t,x,y,th; } hs_t; static hs_t hist[400]; static int hn;
static volatile int cam_mode = 0;     // 0 normal, 1 tapada (flags=0), 2 sin tramas
static uint8_t cam_seq;
static void *cam_thread(void *a){
    (void)a; double next_cam=0.05; hs_t *H=hist;
    for(;;){
        sim_sleep_us(5000);
        pthread_mutex_lock(&PM); sync_locked();
        double t=P.t; H[hn%400]=(hs_t){t,P.x,P.y,P.th}; hn++;
        if (g_prev_ok) g_dist_mm += hypot(P.x-g_prev_x,P.y-g_prev_y); g_prev_x=P.x; g_prev_y=P.y; g_prev_ok=1;
        static double next_truth=0; if(t>=next_truth){ next_truth=t+0.02; if(g_truth) fprintf(g_truth,"S,%.3f,%.1f,%.1f,%.2f,%d,%d\n",t,P.x,P.y,P.th*180/PL_PI,P.cmdL,P.cmdR); }
        if (t>=next_cam){
            next_cam += P.cam_period_s;
            double lat = P.cam_lat_s + P.cam_lat_jit_s*(2*rng_u(&P.rng)-1), tq=t-lat; hs_t s=H[(hn-1)%400];
            for(int k=1;k<=hn && k<400;k++){ hs_t c=H[(hn-k)%400]; s=c; if(c.t<=tq) break; }
            double x=s.x+P.cam_sxy_mm*rng_n(&P.rng), y=s.y+P.cam_sxy_mm*rng_n(&P.rng), th=s.th*180/PL_PI+P.cam_sth_deg*rng_n(&P.rng);
            int drop = rng_u(&P.rng) < P.cam_drop;
            pthread_mutex_unlock(&PM);
            if (!drop && cam_mode!=2){
                uint8_t d[8]; int16_t xi=(int16_t)lround(x), yi=(int16_t)lround(y); double w=fmod(th+540.0,360.0)-180.0; int16_t ti=(int16_t)lround(w*100.0);
                d[0]= (cam_mode==1)?0x00:0x03; d[1]=xi>>8; d[2]=xi&255; d[3]=yi>>8; d[4]=yi&255; d[5]=ti>>8; d[6]=ti&255; d[7]=cam_seq++;
                can_push(0x200,8,d);
            }
        } else pthread_mutex_unlock(&PM);
    }
    return NULL; }

// ---------------- Escenarios ----------------
static double barn_x[3]={0,-660,670}, barn_y[3]={0,1160,-1120};
static void place_barn(int b,double th){ pthread_mutex_lock(&PM); sync_locked(); plant_place(&P,barn_x[b],barn_y[b],th); pthread_mutex_unlock(&PM); }
static void tone(int c){ uint8_t d[8]={0}; d[0]=c; can_push(0x201,1,d); }
static double now_s(void){ return sim_now_us()/1e6; }
static double SC_T0;
static int wait_finished(int prev,double timeout_s){ double t0=now_s(); while(now_s()-t0<timeout_s){ if(n_finished>prev) return 1; sim_sleep_us(50000);} return 0; }
static int wait_watch(int id,int cnt,double timeout_s){ double t0=now_s(); while(now_s()-t0<timeout_s){ if(watch_cnt[id]>=cnt) return 1; sim_sleep_us(50000);} return 0; }
static void report(const char*what){
    pthread_mutex_lock(&PM); sync_locked();
    double d1=hypot(P.x-barn_x[1],P.y-barn_y[1]), d2=hypot(P.x-barn_x[2],P.y-barn_y[2]);
    printf("@ %-34s t=%7.2f s  pose=(%7.1f,%7.1f,%7.1f deg)  d_barn1=%6.0f d_barn2=%6.0f  recorrido=%.1f m\n",what,now_s(),P.x,P.y,P.th*180/PL_PI,d1,d2,g_dist_mm/1000.0);
    pthread_mutex_unlock(&PM); }

static int W_M1DONE, W_M2LAP, W_ERR, W_M1COMP, W_M2WHITE, W_M2DONE;
static void scenario_boot(int barn,double th){ place_barn(barn,th); sim_sleep_us(9000000); }  // 3 s de arranque + deteccion de barn
static double run_m1(const char*lbl,double to){ int f0=n_finished; double t0=now_s(); tone(1); int ok=wait_finished(f0,to); char b[96]; snprintf(b,sizeof b,"%s %s (%.1f s)",lbl,ok?"FINISHED":"TIMEOUT/ERR",now_s()-t0); report(b); return ok? now_s()-t0 : -1; }
static double run_m2(const char*lbl,int laps,double to){
    int f0=n_finished; double t0=now_s(); int l0=watch_cnt[W_M2LAP]; tone(2);
    if(!wait_watch(W_M2LAP,l0+laps,to)){ report("M2: no llego a completar vueltas"); return -1; }
    cam_mode=1; char b[96]; snprintf(b,sizeof b,"%s camara tapada tras %d vueltas",lbl,laps); report(b);
    int ok=wait_finished(f0,90.0); cam_mode=0; snprintf(b,sizeof b,"%s %s (%.1f s)",lbl,ok?"FINISHED":"TIMEOUT/ERR",now_s()-t0); report(b); return ok?now_s()-t0:-1; }

static void *scenario_thread(void *arg){
    const char *name=(const char*)arg;
    W_M1DONE=watch_add("TRIP COMPLETE"); W_M2LAP=watch_add("complete"); W_ERR=watch_add("ERROR"); W_M1COMP=watch_add("MISSION 1"); W_M2WHITE=watch_add("WHITE CORNER REACHED"); W_M2DONE=watch_add("M2: done");
    sim_sleep_us(200000);
    if(!strcmp(name,"m1")){ scenario_boot(1,-20); run_m1("M1 desde barn1",300); }
    else if(!strcmp(name,"m2")){ scenario_boot(2,120); run_m2("M2 desde barn2",2,400); }
    else if(!strcmp(name,"m2_m1_nomove")){ scenario_boot(2,120); run_m2("M2",1,400); sim_sleep_us(3000000); run_m1("M1 (robot en esquina blanca, sin moverlo)",300); }
    else if(!strcmp(name,"m2_m1_barn1")){ scenario_boot(2,120); run_m2("M2",1,400); sim_sleep_us(2000000); place_barn(1,-20); sim_sleep_us(2000000); run_m1("M1 (robot puesto a mano en barn1)",300); }
    else if(!strcmp(name,"m2_m1_barn2")){ scenario_boot(2,120); run_m2("M2",1,400); sim_sleep_us(2000000); place_barn(2,120); sim_sleep_us(2000000); run_m1("M1 (robot puesto a mano en barn2)",300); }
    else if(!strcmp(name,"m1_m2")){ scenario_boot(1,-20); run_m1("M1",300); sim_sleep_us(2000000); run_m2("M2 (desde barn1 tras M1)",1,400); }
    else if(!strcmp(name,"m1_m1")){ scenario_boot(1,-20); run_m1("M1 #1",300); sim_sleep_us(2000000); run_m1("M1 #2",300); }
    else printf("@ escenario desconocido\n");
    { extern volatile int sim_stalls; extern volatile uint64_t sim_stall_max_us; printf("@ SIMSTALL n=%d max=%.0f ms\n",sim_stalls,sim_stall_max_us/1000.0); }
    printf("@ FIN escenario %s\n",name); fflush(stdout); fflush(g_log); fflush(g_truth); exit(0);
    return NULL; }

int main(int argc,char**argv){
    const char *name = argc>1?argv[1]:"m1"; uint64_t seed = argc>2?strtoull(argv[2],0,10):1; double amp = argc>3?atof(argv[3]):0.0;
    if(getenv("SIM_SPEED")) sim_speed=atof(getenv("SIM_SPEED"));
    char fn[256]; snprintf(fn,sizeof fn,"out/%s_s%llu.log",name,(unsigned long long)seed); g_log=fopen(fn,"w");
    snprintf(fn,sizeof fn,"out/%s_s%llu.truth.csv",name,(unsigned long long)seed); g_truth=fopen(fn,"w");
    plant_defaults(&P,seed); if(amp>0) plant_randomize(&P,amp);
    sim_now_us();
    pthread_t t1,t2; pthread_create(&t1,NULL,cam_thread,NULL); pthread_create(&t2,NULL,scenario_thread,(void*)name);
    fw_main(); return 0; }
