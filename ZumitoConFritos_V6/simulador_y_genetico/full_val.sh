#!/bin/bash
cd /home/claude/zumo/sim; rm -f fails/*; : > full_val.out; export SPEED=5
run(){ b=$1; sc=$2; amp=$3; f=$4; t=$5; ./mcsave.sh $b $sc $amp $f $t > /tmp/mcs.txt 2>&1; nf=$(grep -c "^FAIL" /tmp/mcs.txt); nr=$(grep -c "^RETRY" /tmp/mcs.txt); ni=$(grep -c "^INVALID" /tmp/mcs.txt); echo "$b $sc amp=$amp seeds $f-$t n=$((t-f+1)) fallas=$nf reintentos=$nr invalidas=$ni" >> full_val.out; grep "^FAIL" /tmp/mcs.txt >> full_val.out; }
run simfw_v6p1 m1_m1 2.0 207 207; run simfw_v6p1 m2_m1_nomove 2.0 207 207
for amp in 1.0 1.5 2.0; do run simfw_v6p1 m1 $amp 2000 2059; done
for amp in 1.0 2.0; do run simfw_v6p1 m2 $amp 2000 2049; done
run simfw_v6p2 m1 1.5 2000 2039; run simfw_v6p2 m2 1.5 2000 2039
for sc in m2_m1_barn1 m2_m1_barn2 m2_m1_nomove m1_m2 m1_m1; do for amp in 1.0 2.0; do run simfw_v6p1 $sc $amp 2000 2011; done; done
for sc in m1 m2; do run simfw_v6 $sc 0.5 2000 2019; done
echo ALLDONE >> full_val.out
