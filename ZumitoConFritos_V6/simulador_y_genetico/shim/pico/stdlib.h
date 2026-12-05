#ifndef PICO_STDLIB_SHIM
#define PICO_STDLIB_SHIM
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "../simcore.h"
#define PICO_ERROR_TIMEOUT (-1)
typedef uint64_t absolute_time_t;
static inline absolute_time_t get_absolute_time(void){ return sim_now_us(); }
static inline uint32_t to_ms_since_boot(absolute_time_t t){ return (uint32_t)(t/1000); }
static inline uint64_t time_us_64(void){ return sim_now_us(); }
static inline void sleep_ms(uint32_t ms){ sim_sleep_us((uint64_t)ms*1000); }
static inline void stdio_init_all(void){ setvbuf(stdout,NULL,_IOLBF,0); }
static inline int getchar_timeout_us(uint32_t us){ (void)us; return sim_getchar(); }
static inline void tight_loop_contents(void){}
#define GPIO_OUT 1
#define GPIO_FUNC_PWM 4
#define GPIO_FUNC_I2C 3
static inline void gpio_init(unsigned p){(void)p;}
static inline void gpio_set_dir(unsigned p,int d){(void)p;(void)d;}
static inline void gpio_put(unsigned p,int v){ if(p==25) sim_gpio_led(v); }
static inline void gpio_set_function(unsigned p,int f){(void)p;(void)f;}
static inline void gpio_pull_up(unsigned p){(void)p;}
#endif
