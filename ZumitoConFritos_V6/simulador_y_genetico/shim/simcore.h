// simcore.h - nucleo del simulador en PC: reloj virtual acelerado + hooks hacia el modelo fisico.
#ifndef SIMCORE_H
#define SIMCORE_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
uint64_t sim_now_us(void);                 // tiempo virtual (us)
void     sim_sleep_us(uint64_t virt_us);   // duerme tiempo virtual
extern double sim_speed;                   // factor de aceleracion
// hooks implementados por el harness
void     sim_motors(int l, int r);
void     sim_lines(uint16_t out[5]);
int      sim_buttons(int which);           // 0=A 1=B 2=C
int      sim_getchar(void);                // -1 = nada
double   sim_gyro_dps(void);
void     sim_printf_line(const char *s);
int      sim_can_available(void);
int      sim_can_read(uint32_t *id, uint8_t *dlc, uint8_t d[8]);
int      sim_can_send(uint32_t id, uint8_t dlc, const uint8_t d[8]);
void     sim_gpio_led(int on);
void     sim_buzzer(unsigned hz);
#ifdef __cplusplus
}
#endif
#endif
