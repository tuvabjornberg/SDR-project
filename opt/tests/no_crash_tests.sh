#!/usr/bin/env bash
# AI GENERATED

set -u

BIN=
for c in ./txrx ./build/txrx; do
    [[ -f $c && -x $c ]] && { BIN=$c; break; }
done
[[ -n $BIN ]] || BIN=$(find . -type f -name txrx -executable -print -quit)
[[ -n $BIN ]] || { echo "txrx not found under $PWD (build it first)"; exit 2; }
BIN=$(realpath "$BIN")
echo "binary: $BIN"

TX_SERIAL=${TX_SERIAL:-31993E7}
RX_SERIAL=${RX_SERIAL:-31993F0}
TIMEOUT=${TIMEOUT:-180}
REPO=$PWD
RECORDINGS=$(realpath -m "${RECORDINGS:-$REPO/tests/recordings}")
[[ -n ${JPG:-} ]] && JPG=$(realpath "$JPG")

WORK=$(mktemp -d /tmp/txrx_smoke.XXXXXX)
mkdir -p "$WORK/logs" "$WORK/in"
cd "$WORK" || exit 2

# Makes sanitizer builds abort instead of carrying on
export ASAN_OPTIONS=${ASAN_OPTIONS:-abort_on_error=1}
export UBSAN_OPTIONS=${UBSAN_OPTIONS:-halt_on_error=1:abort_on_error=1:print_stacktrace=1}

# ---------- test inputs ----------
for i in $(seq 1 12); do echo "line $i: the quick brown fox jumps over the lazy dog"; done > in/a.txt
# for i in $(seq 1 5);  do echo "row $i: pack my box with five dozen liquor jugs";      done > in/b.txt
echo "not supported" > in/bad.bin

if [[ -z ${JPG:-} ]]; then
    if python3 -c 'from PIL import Image' 2>/dev/null; then
        python3 -c 'from PIL import Image; Image.radial_gradient("L").resize((64,64)).convert("RGB").save("in/img.jpg")'
        JPG=$WORK/in/img.jpg
    elif command -v convert >/dev/null; then
        convert -size 64x64 gradient:red-blue in/img.jpg && JPG=$WORK/in/img.jpg
    fi
fi

# ---------- runner ----------
PASS=0; FAIL=0; SKIP=0; FAILED=()

report() { # status name detail
    printf '  %-6s %-34s %s\n' "$1" "$2" "$3"
    case $1 in
        PASS) PASS=$((PASS+1)) ;;
        SKIP) SKIP=$((SKIP+1)) ;;
        *)    FAIL=$((FAIL+1)); FAILED+=("$2  ->  $WORK/logs/$2.log") ;;
    esac
}

# run <name> <expect> <args...>
#   results : exit 0 and TEST RESULTS printed
#   exact   : results, and every PDR (bit-exact) line is 100 %
#   runs    : exit 0 (modes that evaluate nothing)
#   reject  : bad input, must exit with an error code, not crash
run() {
    local name=$1 expect=$2; shift 2
    local log=$WORK/logs/$name.log
    echo "\$ $BIN $*" > "$log"
    timeout -k 5 "$TIMEOUT" "$BIN" "$@" >> "$log" 2>&1
    local rc=$?

    if [[ $rc == 124 || $rc == 137 ]]; then
        report HANG "$name" "no exit after ${TIMEOUT}s"
    elif (( rc >= 128 )); then
        report CRASH "$name" "signal $(kill -l $((rc-128)) 2>/dev/null) (exit $rc)"
    elif grep -qE 'runtime error:|ERROR: (Address|Leak)Sanitizer' "$log"; then
        report CRASH "$name" "sanitizer report"
    elif [[ $expect == reject ]]; then
        if (( rc != 0 )); then report PASS "$name" "rejected (exit $rc)"
        else report FAIL "$name" "bad input was accepted"; fi
    elif (( rc != 0 )); then
        report FAIL "$name" "exit $rc"
    elif [[ $expect != runs ]] && ! grep -q 'TEST RESULTS' "$log"; then
        report FAIL "$name" "finished without results"
    elif [[ $expect == exact ]] && grep 'PDR (bit-exact)' "$log" | grep -qvE ': +100 %'; then
        report FAIL "$name" "PDR below 100 % without noise"
    else
        report PASS "$name" ""
    fi
}

# same_file <name> <original> <outdir>: reconstructed file must be identical
same_file() {
    local name=$1 orig=$2 dir=$3 base ext
    base=$(basename "$orig"); ext=${base##*.}; base=${base%.*}
    if cmp -s "$orig" "$dir/${base}_reconstructed.$ext"; then report PASS "$name" ""
    else report FAIL "$name" "reconstructed file differs or is missing"; fi
}

# ---------- offline: loopback ----------
echo "== loopback =="
for mode in loopback loopback-noise; do
    expect=exact; [[ $mode == loopback-noise ]] && expect=results
    for ch in 1 2; do
        run "${mode}_tx${ch}" $expect --$mode --tx-channels $ch --input 20
    done
    run "${mode}_mu"        $expect --$mode --mu --input 20 20
    run "${mode}_mu_uneven" $expect --$mode --mu --input 25 7
    for size in 1 200; do
        run "${mode}_payload${size}" $expect --$mode --input 10 --payload-size $size
    done
    run "${mode}_300pkts" $expect --$mode --input 300   # counter wraps past 255

    run "${mode}_txt" $expect --$mode --input "$WORK/in/a.txt" --output "$WORK/out_${mode}_txt"
    [[ $mode == loopback ]] && same_file "${mode}_txt_identical" "$WORK/in/a.txt" "$WORK/out_${mode}_txt"
    run "${mode}_mu_txt" $expect --$mode --mu --input "$WORK/in/a.txt" "$WORK/in/b.txt"

    if [[ -n ${JPG:-} ]]; then
        run "${mode}_jpg" $expect --$mode --input "$JPG" --output "$WORK/out_${mode}_jpg"
        [[ $mode == loopback ]] && same_file "${mode}_jpg_identical" "$JPG" "$WORK/out_${mode}_jpg"
    else
        report SKIP "${mode}_jpg" "no JPEG (set JPG=...)"
    fi

    run "${mode}_mu_txt_number" $expect --$mode --mu --input "$WORK/in/a.txt" 5
    run "${mode}_mu_number_txt" $expect --$mode --mu --input 5 "$WORK/in/a.txt"
    run "${mode}_mu_two_txt" $expect --$mode --mu --input "$WORK/in/a.txt" "$WORK/in/b.txt"
done

# ---------- offline: bad input ----------
echo "== bad input =="
run no_args            reject
run unknown_arg        reject --nope
run no_input           reject --loopback
run zero_packets       reject --loopback --input 0
run bad_extension      reject --loopback --input "$WORK/in/bad.bin"
run missing_file       reject --loopback --input "$WORK/in/nope.txt"
run two_inputs_non_mu  reject --loopback --input 5 5
run mu_one_input       reject --loopback --mu --input 5
run not_a_number       reject --loopback --tx-channels abc --input 5
run replay_missing_dir reject --replay "$WORK/does_not_exist"

---------- offline: replay of recordings already in the repo ----------
echo "== replay of existing recordings =="
found=0
for meta in "$RECORDINGS"/*/metadata.csv; do
    [[ -f $meta ]] || continue
    dir=$(dirname "$meta"); found=1
    run "replay_$(basename "$dir" | tr ' ' '_')" results --replay "$dir"
done
[[ $found == 1 ]] || report SKIP replay_existing "none in $RECORDINGS"

# ---------- hardware: live, record, replay ----------
# hw <name> <expect> <args...>: live run with --record, then replay that recording
hw() {
    local name=$1 expect=$2; shift 2
    run "$name" "$expect" --tx-serial "$TX_SERIAL" --rx-serial "$rx" \
        --record --label "$name" "$@"
    if [[ -f $WORK/tests/recordings/$name/metadata.csv ]]; then
        run "${name}_replay" "$expect" --replay "$WORK/tests/recordings/$name"
    else
        report FAIL "${name}_replay" "nothing was recorded"
    fi
}

# hw_suite <setup name> <rx serial>
hw_suite() {
    local setup=$1 rx=$2 spec m t r expect ch
    echo "== hardware: $setup B210 =="
    name:tx:rx:expect   (miso has no evaluate() branch, so it prints no results)
    for spec in siso:1:1:results simo:1:2:results mimo:2:2:results; do
        IFS=: read -r m t r expect <<< "$spec"
        ch=(--tx-channels "$t" --rx-channels "$r")
        hw "${setup}_${m}_data" "$expect" "${ch[@]}" --input 20
        # hw "${setup}_${m}_txt"  "$expect" "${ch[@]}" --input "$WORK/in/a.txt"
        if [[ -n ${JPG:-} ]]; then hw "${setup}_${m}_jpg" "$expect" "${ch[@]}" --input "$JPG"; fi
    done
    hw "${setup}_mu_data" results --mu --input 20 20
    hw "${setup}_mu_uneven" results --mu --input 25 7
    hw "${setup}_mu_mixed" results --mu --input 25 "$JPG"
    # hw "${setup}_mu_txt" results --mu --input "$WORK/in/a.txt" "$WORK/in/b.txt"
    run "${setup}_mimo_no_record" results --tx-serial "$TX_SERIAL" --rx-serial "$rx" --input 20
}

hw_suite two "$RX_SERIAL"
hw_suite one "$TX_SERIAL"    # same serial for TX and RX = single SDR

# ---------- summary ----------
echo
echo "passed $PASS, failed $FAIL, skipped $SKIP"
if (( FAIL > 0 )); then
    printf '  %s\n' "${FAILED[@]}"
    exit 1
fi
rm -rf "$WORK"