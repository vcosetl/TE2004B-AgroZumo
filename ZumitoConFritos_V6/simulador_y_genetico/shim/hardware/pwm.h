#ifndef HW_PWM_SHIM
#define HW_PWM_SHIM
#include <stdint.h>
#include "../simcore.h"
extern unsigned g_sim_bz_wrap, g_sim_bz_level;
static inline unsigned pwm_gpio_to_slice_num(unsigned p){(void)p;return 3;}
static inline unsigned pwm_gpio_to_channel(unsigned p){(void)p;return 1;}
static inline void pwm_set_clkdiv_int_frac(unsigned s,unsigned i,unsigned f){(void)s;(void)i;(void)f;}
static inline void pwm_set_chan_level(unsigned s,unsigned c,uint16_t l){(void)s;(void)c;g_sim_bz_level=l;}
static inline void pwm_set_enabled(unsigned s,int e){(void)s;(void)e;}
static inline void pwm_set_wrap(unsigned s,uint16_t w){(void)s;g_sim_bz_wrap=(unsigned)w+1;}
#endif
