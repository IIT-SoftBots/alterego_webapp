#!/bin/bash
# 2026-12-14: Pausa's KILL_SPEECH must stop the voice node when speech2text is already gone. No ROS: a rosnode stub
# with the real rule (any unknown name = nothing stopped, exit 1). bash tests/kill_speech_20261214.test.sh [constants.js]
C=${1:-$(dirname "$0")/../src/js/constants.js}
T=$(mktemp -d); trap 'kill $V 2>/dev/null; rm -rf $T' EXIT
CMD=$(grep -oP "LAUNCH_COMMANDS.KILL_SPEECH = '\K[^']+" "$C" | tail -1)
mkdir $T/bin; echo /robot_adriano/text2speech > $T/registry
cat > $T/bin/rosnode <<'R'
#!/bin/bash
[ "$1" = kill ] || exit 2; shift
for n in "$@"; do grep -qx "$n" "$REG" || { echo "ERROR: Unknown node(s): $n" >&2; exit 1; }; done
for n in "$@"; do kill "$(cat "$REG.pid")"; done
R
chmod +x $T/bin/rosnode
sleep 300 & V=$!; echo $V > $T/registry.pid
CMD=${CMD//\/home\/alterego-vision\/kill_speech.sh/true}   # the robot's copy is not executable: it never runs
REG=$T/registry PATH=$T/bin:$PATH bash -c "$CMD" >/dev/null 2>&1
sleep 0.2
if kill -0 $V 2>/dev/null; then echo "FAIL: voice node still running"; exit 1; fi
echo "ok kill_speech: voice node stopped"
