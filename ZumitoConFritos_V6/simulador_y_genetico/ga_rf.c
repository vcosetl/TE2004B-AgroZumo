// ga_rf.c - Algoritmo genetico para sintonizar rf_params_t (route_follow.h) sobre simulacion por conjunto
// de robots perturbados. Uso:
//   ./ga_rf ga   <m1|m2> <salida.txt> <wide|trust> <generaciones> [semilla_ga]
//   ./ga_rf eval <m1|m2> <params.txt|base> <n_robots> <amp>   -> estadisticas (semillas distintas a las de entrenamiento)
#include "rfsim.h"
#include <time.h>
#define NG 21
static const char *GN[NG]={"v_cruise","v_approach","accel_mm","brake_mm","arrive_tol_mm","final_tol_mm","arrive_frac","kth","kc","kc_max","diff_max","head_slow_deg","ct_slow_mm","latency_ms","pivot_kp","pivot_max","pivot_min","pivot_pulse_deg","pivot_pulse_ms","pivot_tol_deg","pivot_confirm"};
static const double LO[NG]={1500,700,10,50,15,10,0.20,4,1,50,300,30,40,0,8,1500,800,3,20,2,1};
static const double HI[NG]={5200,2600,150,520,60,40,0.60,30,20,400,2000,120,200,250,40,3500,1400,20,100,8,2};
static void to_params(const double*g,rf_params_t*p){
    double*d=(double*)p; for(int i=0;i<NG-1;i++) d[i]=g[i];
    p->pivot_confirm=(int)(g[NG-1]+0.5); p->motor_limit=6000.0; }
static void from_params(const rf_params_t*p,double*g){ const double*d=(const double*)p; for(int i=0;i<NG-1;i++) g[i]=d[i]; g[NG-1]=p->pivot_confirm; }
static const rf_params_t BASE=RF_PARAMS_BASE;

static int NSEED=40; static route_t RT; static double AMP_LO=0.4, AMP_HI=2.5;   // plantas de entrenamiento: amplitudes mezcladas
static double amp_of(int k){ return AMP_LO+(AMP_HI-AMP_LO)*(double)k/(NSEED-1); }
static int cmpd(const void*a,const void*b){ double x=*(const double*)a,y=*(const double*)b; return (x<y)-(x>y); }
// Costo = media + 0.5 * media de las 6 peores plantas (empuja la robustez en el peor caso)
static double fitness(const double*g, met_t*avg){
    rf_params_t p; to_params(g,&p); double Jk[64]; met_t a; memset(&a,0,sizeof a); double sum=0;
    for(int k=0;k<NSEED;k++){ met_t m=rf_run(&RT,&p,1000+k,amp_of(k),240.0); Jk[k]=rf_cost(&m); sum+=Jk[k];
        a.T+=m.T; a.fail+=m.fail; a.arr_max+=m.arr_max; a.arr_rms+=m.arr_rms; a.op_max+=m.op_max; a.final_err+=m.final_err; a.xt_max+=m.xt_max; a.piv_max+=m.piv_max; }
    if(avg){ a.T/=NSEED;a.arr_max/=NSEED;a.arr_rms/=NSEED;a.op_max/=NSEED;a.final_err/=NSEED;a.xt_max/=NSEED;a.piv_max/=NSEED; *avg=a; }
    qsort(Jk,NSEED,sizeof(double),cmpd); double w=0; for(int k=0;k<6;k++) w+=Jk[k];
    return sum/NSEED + 0.5*w/6.0; }
static void load_route(const char*w){ if(!strcmp(w,"m1")) route_m1(&RT); else route_m2lap(&RT); }
static double clampd(double v,double lo,double hi){return v<lo?lo:v>hi?hi:v;}

int main(int argc,char**argv){
    if(argc<3){ fprintf(stderr,"uso\n"); return 1; }
    load_route(argv[2]);
    if(!strcmp(argv[1],"eval")){
        rf_params_t p=BASE;
        if(strcmp(argv[3],"base")){ double g[NG]; FILE*f=fopen(argv[3],"r"); if(!f){perror("params");return 1;} for(int i=0;i<NG;i++){ char nm[64]; if(fscanf(f,"%63s %lf",nm,&g[i])!=2){fprintf(stderr,"formato\n");return 1;} } fclose(f); to_params(g,&p); }
        int n=atoi(argv[4]); double amp=atof(argv[5]);
        double sT=0,sT2=0,worstT=0,sa=0,sop=0,sfe=0,sxt=0,spv=0,cmax=0,sam=0; int nf=0,viol=0; static double am_[4096]; int nam=0;
        for(int k=0;k<n;k++){ met_t m=rf_run(&RT,&p,5000+k,amp,240.0); if(m.fail){nf++; if(getenv("SHOWFAIL")) fprintf(stderr,"FAIL seed=%d\n",5000+k); continue;} sT+=m.T; sT2+=m.T*m.T; if(m.T>worstT)worstT=m.T; sa+=m.arr_rms; if(m.op_max>sop)sop=m.op_max; sfe+=m.final_err; sxt+=m.xt_max; spv+=m.piv_max; if(m.xt_max>cmax)cmax=m.xt_max; if(m.arr_max>45||m.final_err>40)viol++; sam+=m.arr_max; am_[nam++]=m.arr_max; }
        int ok=n-nf; double mT=sT/ok, sd=sqrt(fmax(0,sT2/ok-mT*mT));
        for(int i=0;i<nam;i++) for(int j=i+1;j<nam;j++) if(am_[j]<am_[i]){double t=am_[i];am_[i]=am_[j];am_[j]=t;}
        double p95=nam?am_[(int)(0.95*(nam-1))]:0;
        printf("%s n=%d amp=%.2f fallos=%d  T=%.1f+-%.1f s (peor %.1f)  arr_rms=%.1f mm  op_max=%.1f mm  final=%.1f mm  xt_prom=%.1f xt_max=%.1f mm  piv_max_prom=%.1f deg  arr_max_prom=%.1f p95=%.1f mm  fuera_tol=%d\n",
               argv[2],n,amp,nf,mT,sd,worstT,sa/ok,sop,sfe/ok,sxt/ok,cmax,spv/ok,sam/ok,p95,viol);
        return 0; }
    // ---------- GA ----------
    int trust=!strncmp(argv[4],"trust",5); double tspan=(strlen(argv[4])>5)?atof(argv[4]+5)/100.0:0.30; int gens=atoi(argv[5]); uint64_t gs=argc>6?strtoull(argv[6],0,10):7;
    rng_t R={gs*1000003ULL+12345ULL}; for(int i=0;i<8;i++) rng_next(&R);
    double base[NG]; from_params(&BASE,base); double lo[NG],hi[NG];
    for(int i=0;i<NG;i++){ if(trust){ double span=(i==NG-1)?0:tspan*fabs(base[i]); lo[i]=clampd(base[i]-span,LO[i],HI[i]); hi[i]=clampd(base[i]+span,LO[i],HI[i]); } else { lo[i]=LO[i]; hi[i]=HI[i]; } }
    if(trust){ lo[NG-1]=1; hi[NG-1]=1; }
    #define PSZ 96
    const int PS=PSZ; static double pop[PSZ][NG], fit[PSZ]; static double np[PSZ][NG];
    for(int i=0;i<PS;i++){ for(int j=0;j<NG;j++) pop[i][j]= (i==0)?base[j]: lo[j]+(hi[j]-lo[j])*rng_u(&R); pop[i][NG-1]=(i==0)?base[NG-1]:(trust?1:1+(rng_u(&R)<0.5)); }
    met_t am; double J0=fitness(base,&am);
    fprintf(stderr,"[%s %s] base: J=%.2f T=%.1f arr_max=%.0f op=%.0f fin=%.0f xt=%.0f\n",argv[2],argv[4],J0,am.T,am.arr_max,am.op_max,am.final_err,am.xt_max);
    double bestJ=1e18; double best[NG]; time_t t0=time(0);
    for(int g=0;g<gens;g++){
        for(int i=0;i<PS;i++) fit[i]=fitness(pop[i],NULL);
        int idx[PSZ]; for(int i=0;i<PS;i++) idx[i]=i;
        for(int i=0;i<PS;i++) for(int j=i+1;j<PS;j++) if(fit[idx[j]]<fit[idx[i]]){int t=idx[i];idx[i]=idx[j];idx[j]=t;}
        if(fit[idx[0]]<bestJ){ bestJ=fit[idx[0]]; memcpy(best,pop[idx[0]],sizeof best); }
        if(g%5==0||g==gens-1){ met_t b; double jb=fitness(best,&b); fprintf(stderr,"gen %3d  mejorJ=%.2f (T=%.1f arr_max=%.0f op=%.0f fin=%.0f xt=%.0f piv=%.1f)  [%lds]\n",g,jb,b.T,b.arr_max,b.op_max,b.final_err,b.xt_max,b.piv_max,(long)(time(0)-t0)); }
        for(int e=0;e<3;e++) memcpy(np[e],pop[idx[e]],sizeof np[e]);          // elitismo
        for(int i=3;i<PS;i++){
            int a=idx[0],b=idx[0]; { int t1=rng_next(&R)%PS,t2=rng_next(&R)%PS,t3=rng_next(&R)%PS; a=fit[t1]<fit[t2]?t1:t2; a=fit[a]<fit[t3]?a:t3; t1=rng_next(&R)%PS;t2=rng_next(&R)%PS;t3=rng_next(&R)%PS; b=fit[t1]<fit[t2]?t1:t2; b=fit[b]<fit[t3]?b:t3; }
            for(int j=0;j<NG;j++){
                double x=pop[a][j],y=pop[b][j],mn=fmin(x,y),mx=fmax(x,y),d=mx-mn; double c=mn-0.3*d+(d*1.6)*rng_u(&R);   // BLX-0.3
                if(rng_u(&R)<0.18) c+=rng_n(&R)*0.10*(hi[j]-lo[j]);                                                    // mutacion gaussiana
                np[i][j]=clampd(c,lo[j],hi[j]); }
            np[i][NG-1]=(int)(np[i][NG-1]+0.5); }
        memcpy(pop,np,sizeof pop); }
    FILE*f=fopen(argv[3],"w"); for(int i=0;i<NG;i++) fprintf(f,"%s %.6f\n",GN[i],best[i]); fclose(f);
    return 0; }
