#ifndef HW_I2C_SHIM
#define HW_I2C_SHIM
#include <stdint.h>
#include <stddef.h>
#define i2c0 ((void*)0)
static inline void i2c_init(void*i,unsigned b){(void)i;(void)b;}
int i2c_write_timeout_us(void*i,uint8_t a,const uint8_t*s,size_t n,int nostop,unsigned t);
int i2c_read_timeout_us(void*i,uint8_t a,uint8_t*d,size_t n,int nostop,unsigned t);
#endif
