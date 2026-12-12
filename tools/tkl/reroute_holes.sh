#!/bin/bash
# reroute_holes.sh SPLIT_TKL_DIR SIDE PY CLI
#   After eco_fasteners_boss.py ripped the copper inside the new holes' keep-outs: rejoin the broken nets (ratsnest
#   pairs, add_nogo.py's no-go areas incl. the keep-outs, incroute.py), trim loose ends, dedupe vias, refill, DRC +
#   parity and bar_match.  reroute_half.sh without its bar-swap steps.  KiCad's python runs without the 3 GB cap.
set -e
D=$(realpath $1); SIDE=$2; PY=$3; CLI=$4; T=$(dirname $(dirname $(realpath $0)))
cd $D/$SIDE; B=$SIDE.kicad_pcb; W=$(mktemp -d)
q() { grep -v -E "Debug|swig" || true; }
route() { GR_GRID=0.0625 GR_EDGE=0.3 GR_CLR=${GR_CLR:-0.165} GR_MAXEXP=3000000 $PY $T/incroute.py $B $1 $B 2>&1 | grep -E "FAIL|incremental|routed" || true; }
drc() { $CLI pcb drc --format json --severity-all -o $W/drc.json $B >/dev/null 2>&1; }
$CLI pcb drc --refill-zones --save-board -o $W/r.rpt $B >/dev/null 2>&1
for round in 1 2 3; do
  echo '{"route": [], "width": {}}' > $W/base.json; $PY $T/add_nogo.py $B $W/base.json 2>&1 | q | tail -1
  drc; python3 $T/ratsnest_plan.py $W/drc.json $W/base.json $W/fix.json
  python3 -c "import json; p=json.load(open('$W/fix.json')); print('round $round pairs', [x[0] for x in p.get('pairs', [])][:20])"
  grep -q '"pairs": \[\]' $W/fix.json && break
  route $W/fix.json
  $CLI pcb drc --refill-zones --save-board -o $W/r.rpt $B >/dev/null 2>&1
done
for i in $(seq 1 ${TRIM:-8}); do
  drc; o=$($PY $T/tkl/drop_dangling_safe.py $B $W/drc.json 2>&1 | q); echo "  $o"
  case "$o" in *"removed 0") break;; esac
done
$PY $T/dedupe_vias.py $B 2>&1 | q
$CLI pcb drc --refill-zones --save-board --schematic-parity --format json --severity-all -o $W/drc.json $B >/dev/null 2>&1
echo "== $SIDE"
N=12 python3 $T/drcsum.py $W/drc.json
python3 -c "
import json; d=json.load(open('$W/drc.json')); print('PARITY', len(d.get('schematic_parity', [])), [ (v['type'], v['description'][:80]) for v in d.get('schematic_parity', [])][:6])"
$PY $T/tkl/bar_match.py $D $SIDE 2>&1 | q | tail -4
cp $W/drc.json $D/../../../.work/grid/drc-$SIDE.json
rm -rf $W
