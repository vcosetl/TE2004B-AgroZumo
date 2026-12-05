#!/bin/bash
# mcpar.sh BIN SC AMP FROM TO -> mc_out/BIN_SC_AMP.txt (paralelo)
BIN=$1; SC=$2; AMP=$3
seq $4 $5 | xargs -P 2 -I{} bash -c "SIM_SPEED=40 timeout 900 ./$BIN $SC {} $AMP 2>&1 | grep -E '^@' | tr '\n' '|'; echo ' seed={}'" > mc_out/${BIN}_${SC}_${AMP}.txt
