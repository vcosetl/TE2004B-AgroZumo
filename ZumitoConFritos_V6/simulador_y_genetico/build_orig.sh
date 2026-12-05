#!/bin/bash
# Compila un firmware (directorio SRC con ZumitoConFritos.c y demas fuentes) contra el simulador.
# Uso: ./build_orig.sh SRC OUT [archivos .c extra del firmware...]
SRC=${1:-../src_orig/ZumitoConFritos}; OUT=${2:-simfw_orig}; shift 2
FWC=${@:-ZumitoConFritos.c}
set -e
OBJS=""
for f in $FWC; do
  o=/tmp/fw_$(basename $f .c)_$$.o
  gcc -O1 -g -std=gnu11 -w -I shim -I $SRC -I . $EXTRA -D_FORTIFY_SOURCE=0 -Dmain=fw_main -Dprintf=sim_printf -Dputchar=sim_putchar \
      -include stdio.h -c $SRC/$f -o $o
  OBJS="$OBJS $o"
done
gcc -O1 -g -std=gnu11 -w -I shim -I $SRC -I . -c sim_main.c -o /tmp/sim_main_$$.o
gcc -O1 -g -std=gnu11 -w -I shim -c shim/rtos.c -o /tmp/rtos_$$.o
gcc $OBJS /tmp/sim_main_$$.o /tmp/rtos_$$.o -o $OUT -lm -lpthread
