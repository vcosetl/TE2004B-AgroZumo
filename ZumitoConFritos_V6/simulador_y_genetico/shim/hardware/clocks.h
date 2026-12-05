#ifndef HW_CLOCKS_SHIM
#define HW_CLOCKS_SHIM
enum { clk_sys=5 };
static inline unsigned long clock_get_hz(int c){ (void)c; return 125000000UL; }
#endif
