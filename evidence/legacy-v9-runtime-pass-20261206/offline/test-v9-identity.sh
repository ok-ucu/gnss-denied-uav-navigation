#!/bin/bash
set -u
d=$(cd "$(dirname "$0")" && pwd)
root=$(dirname "$d")
image=sha256:1653eb3241db282628fab9a528328aede57d556c0f16bdaa3e0d7ef3c49faed9
result=0
for lane in candidate derotation; do
 tree=$d/$lane
 docker run --rm --pull=never --network none --read-only --cap-drop ALL --tmpfs /tmp:rw,exec,mode=1777 --mount "type=bind,src=$root,dst=$root,readonly" --workdir "$tree" -e HOME=/tmp -e "PYTHONPATH=$tree/integration:$tree/integration/tests:$tree/vio" -e GIT_CONFIG_COUNT=1 -e GIT_CONFIG_KEY_0=safe.directory -e GIT_CONFIG_VALUE_0='*' --entrypoint /bin/bash "$image" -ec '
 set -x
 python3 -VV
 git show -s --format="commit=%H%ntree=%T"
 test -z "$(git status --porcelain=v1)"
 python3 -B -m unittest -v test_heartbeat_witness.WitnessAdmissionTests.test_shell_dispatch_precedes_prerequisites_and_preserves_legacy_body
 test -z "$(git status --porcelain=v1)"
 ' > "$d/$lane-clean-identity.log" 2>&1
 rc=$?
 printf "exit=%s\n" "$rc" >> "$d/$lane-clean-identity.log"
 cat "$d/$lane-clean-identity.log"
 if (( rc )); then result=$rc; fi
done
exit "$result"
