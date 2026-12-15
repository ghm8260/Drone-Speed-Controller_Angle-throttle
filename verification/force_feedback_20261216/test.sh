#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
b=../../sitl/generated/feedback_20261216
export TMPDIR="$PWD/$b/tmp"
sha256sum --check --quiet "$b/hash.txt"
for x in unit replay; do
  g++ -O2 -Werror -Wall -Wextra -pedantic -DT022_AMAX_THRUST_LUT -std=c++17 -I"$b/src/controller" -include aero_thrust_altitude_controller.hpp "../force_shadow_20261215/$x.cpp" -o "$b/$x"
done
"$b/unit"
python3 -B - <<'PY'
from prepare import *
import sys
sys.path.insert(0,str(HERE.parent/'force_shadow_20261215'))
import compare as c
c.BUILD=BUILD
for k in ['REF','X2','X3']:
    d=c.RUNS/next(r.run for r in c.pd.read_csv(c.OUT/'flights.csv').itertuples() if r.case==k)
    x,_,_=c.inputs(d,next(d.rglob('*.ulg')))
    print(k,c.compare(x)[1]['max_thrust_N'])
PY
g++ -O2 -Werror -Wall -Wextra -pedantic -DT022_AMAX_THRUST_LUT -std=c++17 -I"$b/src/controller" integration_test.cpp -o "$b/integration_test"
mkdir -p "$b/test_output"
(cd "$b/test_output" && ../integration_test)

