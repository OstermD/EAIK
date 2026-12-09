#!/usr/bin/env bash
# Headless EAIK replication demo: C++ unit/system tests, upstream Python examples,
# and the paper evaluation (docker/eval_paper.py). Prints "[demo] RESULT: PASS|FAIL".
set -u
cd /opt/EAIK
RES=${RESULTS:-/results}; mkdir -p "$RES"
export URDF_DIR=/tmp/urdf; mkdir -p $URDF_DIR
fail=0
echo "[demo] host: $(nproc) visible CPUs, load $(cut -d' ' -f1-3 /proc/loadavg)"
echo "[demo] ===== C++ unit tests ====="
/opt/eaik_cpp_build/Unit_Tests 2>&1 | tee $RES/cpp_unit_tests.log | tail -n 25
grep -q "FAIL" $RES/cpp_unit_tests.log && { echo "[demo] C++ unit tests: FAIL"; fail=1; } || echo "[demo] C++ unit tests: no FAIL"
echo "[demo] ===== C++ system tests (1000 random poses per robot, timing in ns) ====="
/opt/eaik_cpp_build/System_Tests > $RES/cpp_system_tests.log 2>&1
grep -E "Test \[|Average solution time|Maximum error|Num NO" $RES/cpp_system_tests.log | paste - - - - | \
  sed -E 's/=+ Test \[([^]]*)\]: \[([A-Z]+)\] =+/\1 [\2]/; s/\t+/ | /g; s/ +/ /g'
tail -n 4 $RES/cpp_system_tests.log
grep -q "ALL PASSING" $RES/cpp_system_tests.log || { echo "[demo] C++ system tests: FAIL"; fail=1; }

echo "[demo] ===== upstream Python examples (generated URDFs for Puma560 / Panda) ====="
python3 docker/make_urdfs.py $URDF_DIR >/dev/null
EX=/tmp/examples; rm -rf $EX; cp -r examples $EX; cp $URDF_DIR/*.urdf $EX/
for f in dh_ik_example.py hp_parameters_example.py load_urdf.py load_urdf_7dof.py batched_IK.py; do
  echo "--- examples/$f"
  (cd $EX && timeout 600 python3 $f > $RES/example_${f%.py}.log 2>&1) || { echo "[demo] example $f FAILED"; fail=1; }
  grep -vE "^\s*\[|^\s*$" $RES/example_${f%.py}.log | tail -n 6
done

echo "[demo] ===== paper evaluation ====="
python3 docker/eval_paper.py 2>&1 | tee $RES/eval_paper.log; [ ${PIPESTATUS[0]} -eq 0 ] || fail=1
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
