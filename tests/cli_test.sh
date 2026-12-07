#!/usr/bin/env bash
# End-to-end checks for the command-line interface: repeatability, CSV shape,
# seed sensitivity, reference steps, help and error handling.
set -euo pipefail

binary="${1:?usage: cli_test.sh path/to/gimbal_sim}"
work="$(pwd)/build/cli-test"
rm -rf "$work"
mkdir -p "$work"
trap 'rm -rf "$work"' EXIT

header="time_s,pan_ref_deg,pan_angle_deg,pan_rate_dps,pan_torque_nm,pan_saturated,tilt_ref_deg,tilt_angle_deg,tilt_rate_dps,tilt_torque_nm,tilt_saturated"

"$binary" --duration 2 --seed 7 --output "$work/a.csv" --quiet
"$binary" --duration 2 --seed 7 --output "$work/b.csv" --quiet

if ! cmp -s "$work/a.csv" "$work/b.csv"; then
    echo "FAIL: same arguments produced different CSV output" >&2
    exit 1
fi

if [ "$(head -n 1 "$work/a.csv")" != "$header" ]; then
    echo "FAIL: unexpected CSV header" >&2
    exit 1
fi

rows=$(( $(wc -l < "$work/a.csv") - 1 ))
if [ "$rows" -ne 201 ]; then
    echo "FAIL: expected 201 data rows, got $rows" >&2
    exit 1
fi

"$binary" --duration 2 --seed 8 --output "$work/c.csv" --quiet
if cmp -s "$work/a.csv" "$work/c.csv"; then
    echo "FAIL: changing the seed did not change the trace" >&2
    exit 1
fi

"$binary" --duration 3 --seed 1 --scenario step --output "$work/step.csv" --quiet
if ! awk -F, 'NR > 1 && $2 == "10.000000" { found = 1 } END { exit !found }' "$work/step.csv"; then
    echo "FAIL: step scenario never commanded the 10 deg pan reference" >&2
    exit 1
fi
if ! awk -F, 'NR > 1 && $7 == "-8.000000" { found = 1 } END { exit !found }' "$work/step.csv"; then
    echo "FAIL: step scenario never commanded the -8 deg tilt reference" >&2
    exit 1
fi

"$binary" --duration 2 --seed 7 --output "$work/summary.csv" > /dev/null 2> "$work/summary.txt"
if ! grep -q "samples=201" "$work/summary.txt"; then
    echo "FAIL: summary did not report the expected sample count" >&2
    exit 1
fi

"$binary" --help > "$work/help.txt"
if ! grep -q "Usage:" "$work/help.txt"; then
    echo "FAIL: --help did not print usage" >&2
    exit 1
fi

if "$binary" --definitely-not-a-flag > /dev/null 2>&1; then
    echo "FAIL: unknown option exited successfully" >&2
    exit 1
fi

# Duration must be a whole number of physics steps and must stay bounded.
for bad_duration in 1000000000000 1.0055 0.000000001 nan inf; do
    if "$binary" --duration "$bad_duration" --quiet > /dev/null 2>&1; then
        echo "FAIL: duration $bad_duration was accepted" >&2
        exit 1
    fi
done

# Negative, signed, or whitespace-prefixed seeds must be rejected.
for bad_seed in -1 " -1" +42 " 42" abc; do
    if "$binary" --duration 1 --seed "$bad_seed" --quiet > /dev/null 2>&1; then
        echo "FAIL: seed '$bad_seed' was accepted" >&2
        exit 1
    fi
done

if "$binary" --duration 1 --noise-deg inf --quiet > /dev/null 2>&1; then
    echo "FAIL: non-finite noise-deg was accepted" >&2
    exit 1
fi

# Seeds that differ only in the top bits must produce different traces.
"$binary" --duration 1 --seed 1 --noise-deg 0.2 --noise-rate-dps 1.0 \
    --output "$work/seed-low.csv" --quiet
"$binary" --duration 1 --seed 9223372036854775809 --noise-deg 0.2 \
    --noise-rate-dps 1.0 --output "$work/seed-high.csv" --quiet
if cmp -s "$work/seed-low.csv" "$work/seed-high.csv"; then
    echo "FAIL: seed high bits did not change the trace" >&2
    exit 1
fi

# Summary metrics are accumulated every physics step, so the log rate must not
# change them.
"$binary" --duration 2 --seed 7 --log-hz 10 \
    --output "$work/log10.csv" > /dev/null 2> "$work/log10.txt"
"$binary" --duration 2 --seed 7 --log-hz 1000 \
    --output "$work/log1000.csv" > /dev/null 2> "$work/log1000.txt"
tail -n +2 "$work/log10.txt" > "$work/log10-metrics.txt"
tail -n +2 "$work/log1000.txt" > "$work/log1000-metrics.txt"
if ! cmp -s "$work/log10-metrics.txt" "$work/log1000-metrics.txt"; then
    echo "FAIL: summary metrics changed with the log rate" >&2
    exit 1
fi

echo "CLI tests passed"
