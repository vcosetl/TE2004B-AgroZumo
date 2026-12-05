#!/bin/bash
# mcsave.sh BIN SC AMP FROM TO : MC paralelo (2). Una corrida con SIMSTALL>0 (el anfitrion se atraso >100 ms virtuales)
# no cuenta: se repite hasta 6 veces. Guarda log/truth de corridas fallidas VALIDAS en fails/.
cd /home/claude/zumo/sim
BIN=$1; SC=$2; AMP=$3
seq $4 $5 | xargs -P2 -I{} bash -c '
  for try in 1 2 3 4 5 6; do
    o=$(SIM_SPEED=${SPEED:-20} timeout 900 ./'$BIN' '$SC' {} '$AMP' 2>&1 | grep "^@")
    st=$(echo "$o" | grep -o "SIMSTALL n=[0-9]*" | grep -o "[0-9]*$")
    if [ -n "$o" ] && [ "${st:-1}" = "0" ]; then break; fi
    echo "RETRY seed={} (stall o corrida vacia)"
  done
  if [ -z "$o" ] || [ "${st:-1}" != "0" ]; then echo "INVALID seed={}"; fi
  if echo "$o" | grep -q "TIMEOUT\|no llego"; then cp out/'$SC'_s{}.log fails/'$BIN'_'$SC'_'$AMP'_s{}.log; cp out/'$SC'_s{}.truth.csv fails/'$BIN'_'$SC'_'$AMP'_s{}.csv; echo "FAIL seed={} $o" | cut -c1-200; fi'
echo "done $BIN $SC $AMP $4-$5"
