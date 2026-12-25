#!/bin/bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/.."
source ../scripts/env.sh
label=${1:-still}
seconds=${2:-25}
[[ "$label" =~ ^[a-z0-9_-]+$ && "$seconds" =~ ^[0-9]{1,3}$ ]] || exit 2
if [[ "$label" == selftest ]]; then root="$here/selftest"; else
 root="pitch_runs/$label"
 if pgrep -x 'standard_mpc_ul|standard_mpc|pitch_capture' >/dev/null; then echo 'Camera may be busy. Stop previous vision process first.'; exit 1; fi
fi
"$here/build_ul/pitch_capture" "$label" "$seconds"
dir=$(ls -td "$root"/20*/ | head -1)
echo "DATA: $dir"
python3 "$here/verify.py" "$dir"
