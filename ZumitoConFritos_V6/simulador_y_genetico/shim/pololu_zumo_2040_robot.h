#ifndef ZUMO_SHIM
#define ZUMO_SHIM
#include <stdint.h>
#include <stdbool.h>
#include "simcore.h"
typedef struct { uint8_t red, green, blue; } rgb_color;
extern uint16_t line_sensors[5];
static inline void motors_init(void){}
static inline void motors_set_speeds(int l,int r){ sim_motors(l,r); }
static inline void line_sensors_read(void){ sim_lines(line_sensors); }
static inline bool button_a_is_pressed(void){ return sim_buttons(0); }
static inline bool button_c_is_pressed(void){ return sim_buttons(2); }
static inline void rgb_leds_init(void){}
static inline void rgb_leds_write(rgb_color*c,unsigned n,uint8_t b){(void)c;(void)n;(void)b;}
#endif
