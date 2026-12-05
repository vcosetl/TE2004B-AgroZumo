// rtos.c - FreeRTOS minimo sobre pthreads, con tiempo virtual acelerado.
#define _GNU_SOURCE
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#include <errno.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "simcore.h"

double sim_speed = 8.0;
static uint64_t t_base_ns;
static uint64_t real_ns(void){ struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return (uint64_t)t.tv_sec*1000000000ull+t.tv_nsec; }
uint64_t sim_now_us(void){ if(!t_base_ns) t_base_ns=real_ns(); return (uint64_t)((real_ns()-t_base_ns)/1000.0*sim_speed); }
volatile int sim_stalls=0; volatile uint64_t sim_stall_max_us=0;   // despertares tardios (>100 ms virtuales): artefacto del anfitrion, no del firmware
static void note_late(uint64_t req_us, uint64_t t0){ uint64_t el=sim_now_us()-t0; if(el>req_us+100000){ sim_stalls++; if(el-req_us>sim_stall_max_us) sim_stall_max_us=el-req_us; } }
void sim_sleep_us(uint64_t v){ uint64_t t0=sim_now_us(); uint64_t ns=(uint64_t)(v*1000.0/sim_speed); struct timespec t={ns/1000000000ull, ns%1000000000ull}; nanosleep(&t,NULL); note_late(v,t0); }
static void abs_deadline(struct timespec *ts, TickType_t ms){ uint64_t ns=real_ns()+(uint64_t)(ms*1e6/sim_speed); ts->tv_sec=ns/1000000000ull; ts->tv_nsec=ns%1000000000ull; }
static pthread_condattr_t g_ca; static int g_ca_init;
static void cond_init(pthread_cond_t *c){ if(!g_ca_init){pthread_condattr_init(&g_ca);pthread_condattr_setclock(&g_ca,CLOCK_MONOTONIC);g_ca_init=1;} pthread_cond_init(c,&g_ca); }
static int cond_wait(pthread_cond_t *c, pthread_mutex_t *m, TickType_t t){
    if(t==portMAX_DELAY) return pthread_cond_wait(c,m);
    struct timespec ts; abs_deadline(&ts,t); uint64_t vdl=sim_now_us()+(uint64_t)t*1000;
    int r=pthread_cond_timedwait(c,m,&ts);
    if(r==ETIMEDOUT){ uint64_t n=sim_now_us(); if(n>vdl+100000){ sim_stalls++; if(n-vdl>sim_stall_max_us) sim_stall_max_us=n-vdl; } }
    return r; }

// ---- tareas ----
typedef struct { TaskFunction_t fn; char name[24]; void *arg; unsigned core; } tsk_t;
static tsk_t tasks[16]; static int ntasks;
static __thread unsigned t_core;
unsigned get_core_num(void){ return t_core; }
static void *tramp(void *a){ tsk_t *t=a; t_core=t->core; t->fn(t->arg); return NULL; }
BaseType_t xTaskCreateAffinitySet(TaskFunction_t fn,const char*name,uint32_t st,void*arg,UBaseType_t pr,uint32_t aff,TaskHandle_t*h){
    (void)st;(void)pr;(void)h; tsk_t *t=&tasks[ntasks++]; t->fn=fn; strncpy(t->name,name,23); t->arg=arg; t->core=(aff&2)?1:0; return pdPASS; }
void vTaskStartScheduler(void){ for(int i=0;i<ntasks;i++){ pthread_t th; pthread_create(&th,NULL,tramp,&tasks[i]); pthread_detach(th);} for(;;) sim_sleep_us(1000000); }
void vTaskDelay(TickType_t t){ sim_sleep_us((uint64_t)t*1000); }
TickType_t xTaskGetTickCount(void){ return (TickType_t)(sim_now_us()/1000); }
void vTaskDelayUntil(TickType_t *last, TickType_t inc){
    TickType_t target=*last+inc, now=xTaskGetTickCount();
    if((int32_t)(target-now)>0) vTaskDelay(target-now);
    *last=target; }
void vTaskDelete(TaskHandle_t h){ (void)h; pthread_exit(NULL); }

// ---- colas ----
typedef struct { pthread_mutex_t m; pthread_cond_t cr, cs; size_t sz; unsigned len, n, head; unsigned char *buf; } q_t;
QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item){
    q_t *q=calloc(1,sizeof *q); pthread_mutex_init(&q->m,NULL); cond_init(&q->cr); cond_init(&q->cs);
    q->sz=item; q->len=len; q->buf=calloc(len,item); return q; }
BaseType_t xQueueSend(QueueHandle_t h,const void*it,TickType_t t){
    q_t *q=h; pthread_mutex_lock(&q->m);
    while(q->n==q->len){ if(t==0 || cond_wait(&q->cs,&q->m,t)==ETIMEDOUT){ pthread_mutex_unlock(&q->m); return pdFAIL; } }
    memcpy(q->buf+((q->head+q->n)%q->len)*q->sz,it,q->sz); q->n++;
    pthread_cond_signal(&q->cr); pthread_mutex_unlock(&q->m); return pdPASS; }
BaseType_t xQueueOverwrite(QueueHandle_t h,const void*it){
    q_t *q=h; pthread_mutex_lock(&q->m);
    if(q->n==q->len){ q->head=(q->head+1)%q->len; q->n--; }
    memcpy(q->buf+((q->head+q->n)%q->len)*q->sz,it,q->sz); q->n++;
    pthread_cond_signal(&q->cr); pthread_mutex_unlock(&q->m); return pdPASS; }
BaseType_t xQueueReceive(QueueHandle_t h,void*it,TickType_t t){
    q_t *q=h; pthread_mutex_lock(&q->m);
    while(q->n==0){ if(t==0 || cond_wait(&q->cr,&q->m,t)==ETIMEDOUT){ pthread_mutex_unlock(&q->m); return pdFAIL; } }
    memcpy(it,q->buf+q->head*q->sz,q->sz); q->head=(q->head+1)%q->len; q->n--;
    pthread_cond_signal(&q->cs); pthread_mutex_unlock(&q->m); return pdPASS; }
BaseType_t xQueueReset(QueueHandle_t h){ q_t *q=h; pthread_mutex_lock(&q->m); q->n=0; q->head=0; pthread_cond_broadcast(&q->cs); pthread_mutex_unlock(&q->m); return pdPASS; }

// ---- semaforos ----
typedef struct { pthread_mutex_t m; pthread_cond_t c; int cnt; int is_mutex; } s_t;
SemaphoreHandle_t xSemaphoreCreateBinary(void){ s_t*s=calloc(1,sizeof*s); pthread_mutex_init(&s->m,NULL); cond_init(&s->c); return s; }
SemaphoreHandle_t xSemaphoreCreateMutex(void){ s_t*s=calloc(1,sizeof*s); pthread_mutex_init(&s->m,NULL); cond_init(&s->c); s->cnt=1; s->is_mutex=1; return s; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t h,TickType_t t){
    s_t*s=h; pthread_mutex_lock(&s->m);
    while(s->cnt==0){ if(t==0 || cond_wait(&s->c,&s->m,t)==ETIMEDOUT){ pthread_mutex_unlock(&s->m); return pdFAIL; } }
    s->cnt--; pthread_mutex_unlock(&s->m); return pdPASS; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t h){ s_t*s=h; pthread_mutex_lock(&s->m); if(s->cnt<1) s->cnt++; pthread_cond_signal(&s->c); pthread_mutex_unlock(&s->m); return pdPASS; }

// ---- grupos de eventos ----
typedef struct { pthread_mutex_t m; pthread_cond_t c; EventBits_t b; } e_t;
EventGroupHandle_t xEventGroupCreate(void){ e_t*e=calloc(1,sizeof*e); pthread_mutex_init(&e->m,NULL); cond_init(&e->c); return e; }
EventBits_t xEventGroupSetBits(EventGroupHandle_t h,EventBits_t b){ e_t*e=h; pthread_mutex_lock(&e->m); e->b|=b; EventBits_t r=e->b; pthread_cond_broadcast(&e->c); pthread_mutex_unlock(&e->m); return r; }
EventBits_t xEventGroupClearBits(EventGroupHandle_t h,EventBits_t b){ e_t*e=h; pthread_mutex_lock(&e->m); EventBits_t r=e->b; e->b&=~b; pthread_mutex_unlock(&e->m); return r; }
EventBits_t xEventGroupGetBits(EventGroupHandle_t h){ e_t*e=h; pthread_mutex_lock(&e->m); EventBits_t r=e->b; pthread_mutex_unlock(&e->m); return r; }
EventBits_t xEventGroupWaitBits(EventGroupHandle_t h,EventBits_t b,BaseType_t clr,BaseType_t all,TickType_t t){
    e_t*e=h; pthread_mutex_lock(&e->m);
    for(;;){
        int ok = all ? ((e->b&b)==b) : ((e->b&b)!=0);
        if(ok){ EventBits_t r=e->b; if(clr) e->b&=~b; pthread_mutex_unlock(&e->m); return r; }
        if(t==0 || cond_wait(&e->c,&e->m,t)==ETIMEDOUT){ EventBits_t r=e->b; pthread_mutex_unlock(&e->m); return r; }
    } }
