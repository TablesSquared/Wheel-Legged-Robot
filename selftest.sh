#!/usr/bin/env bash
# [cheesecake] runs every offline selftest; no robot, ROS or Gazebo needed
# [cheesecake] usage: ./selftest.sh            (PY=python3.12 ./selftest.sh to pick the interpreter)
set -uo pipefail
cd "$(dirname "$0")" || exit 1
PY=${PY:-python3}
pass=0 fail=0 skip=0

run() {
  local dir=$1 file=$2
  printf '%-34s' "$dir/$file"
  if out=$(cd "$dir" && "$PY" "$file" --selftest 2>&1); then
    echo "ok"; pass=$((pass + 1))
  else
    echo "FAIL"; echo "$out" | tail -15 | sed 's/^/    /'; fail=$((fail + 1))
  fi
}

for f in config.py web_view.py scan_objects.py panel.py; do run "SLAM Navigation" "$f"; done

# [cheesecake] sim maths needs numpy + scipy
if "$PY" -c "import numpy, scipy" 2>/dev/null; then
  for f in balance.py calibrate.py twin.py; do run Simulation "$f"; done
else
  echo "Simulation selftests skipped: pip install numpy scipy"; skip=3
fi

echo "passed $pass, failed $fail, skipped $skip"
[ "$fail" -eq 0 ]
