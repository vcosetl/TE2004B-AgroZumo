#ifndef HW_SPI_SHIM
#define HW_SPI_SHIM
#include <stdint.h>
typedef struct { uint32_t cpsr, cr0; } spi_hw_t;
extern spi_hw_t g_sim_spi0;
#define spi0_hw (&g_sim_spi0)
#define spi0 ((void*)0)
#endif
