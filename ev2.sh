~/loc_ws/b.sh; source ~/loc_ws/env.sh
for s in 11 12 13; do THREADS=3 OMP_NUM_THREADS=3 timeout 160 $T/eval_global $PLY $CACHE 38 $s ~/loc_ws/results/h$s.csv & done
(OMP_NUM_THREADS=3 timeout 100 $T/map_localization_test --gtest_filter='Search.*' 2>&1 | grep -E "OK|FAILED|Failure|accepted") & wait
