#!/usr/bin/env bash
# The gate.
#
#   scripts/check.sh              full: fmt, deps, clippy, tests, docs, all targets, Kani
#                                 (Kani skips crates unchanged since their last pass;
#                                 KANI_FORCE=1 re-proves all; KANI_CORES caps the cores)
#   scripts/check.sh --fast       fmt, deps, clippy, tests, targets; no docs, no Kani
#   scripts/check.sh -p <crate>   scope clippy/tests/targets/Kani to <crate> (+ its models);
#                                 <crate> is a package, lib or dependency-key name (`nvme`, `halos-nvme`)
#
# Crate sets come from `[package.metadata.drivers]` via scripts/crates.sh.
# Iterate with `--fast -p <crate>`; run the full gate once before declaring done.
# QEMU scenarios are a separate step: scripts/qemu-run.sh, scripts/qemu-run-x86.sh.
set -euo pipefail
cd "$(dirname "$0")/.."

fast=0; crate=""
while (($#)); do
  case "$1" in
    --fast) fast=1; shift ;;
    -p) crate="$2"; shift 2 ;;
    *) echo "unknown arg $1" >&2; exit 2 ;;
  esac
done

t0=$(date +%s)
step() { local name=$1; shift; local s=$(date +%s); echo "==> $name"; "$@"; echo "    ($(( $(date +%s) - s ))s)"; }
inshell() { nix-shell -A shell --run "$*"; }

# One nix-shell entry for every crate-set query.
q='scripts/crates.sh nostd | sed "s/^/nostd /"; scripts/crates.sh harness | sed "s/^/harness /"'
if [[ -n "$crate" ]]; then
  q+="; p=\$(scripts/crates.sh resolve $(printf %q "$crate")) && echo pkg \$p && scripts/crates.sh models \$p | sed 's/^/model /'"
fi
sets=$(inshell "$q")
all_nostd=$(awk '$1 == "nostd" {print $2}' <<<"$sets")
harness=$(awk '$1 == "harness" {print $2}' <<<"$sets")
if [[ -n "$crate" ]]; then
  pkg=$(awk '$1 == "pkg" {print $2}' <<<"$sets")
  [[ -n "$pkg" ]] || exit 2
  models=$(awk '$1 == "model" {print $2}' <<<"$sets")
  pkgs="-p $pkg$(for m in $models; do printf ' -p %s' "$m"; done)"
  # Only a no_std crate is built for the bare targets and proved.
  nostd_crates=$(grep -Fx -- "$pkg" <<<"$all_nostd" || true)
else
  pkgs="--workspace"
  nostd_crates=$all_nostd
fi
nostd_pkgs=$(for c in $nostd_crates; do printf -- '-p %s ' "$c"; done)
harness_pkgs=$(for c in $harness; do printf -- '-p %s ' "$c"; done)

if [[ "$pkgs" == --workspace ]]; then fmt_scope=--all; else fmt_scope=$pkgs; fi
step fmt     inshell "cargo fmt $fmt_scope -- --check"
step deps    inshell 'scripts/crates.sh deps'
step halos   inshell 'scripts/halos.sh --check'
step clippy  inshell "cargo clippy $pkgs --all-targets -- -D warnings"
# nextest runs test binaries in parallel; doctests still go through cargo test.
step tests   inshell "cargo nextest run $pkgs --no-fail-fast --no-tests=pass && cargo test $pkgs --doc"
if [[ -n "$nostd_pkgs" ]]; then
  step wasm32  inshell "cargo build $nostd_pkgs --target wasm32-unknown-unknown"
fi
step nostd   inshell "cargo build $nostd_pkgs $harness_pkgs --target x86_64-unknown-none"
if [[ -z "$crate" ]]; then
  step aarch64 inshell "cargo build $harness_pkgs --target aarch64-unknown-none"
  # Every crate at its public path. The bare targets above built them already.
  step facade  inshell "cargo clippy -p halos --features full -- -D warnings && cargo build -p halos --features full --target wasm32-unknown-unknown && cargo build -p halos --features full --target x86_64-unknown-none"
fi
if (( ! fast )); then
  # Only the warnings matter here. Rendering takes half an hour: every rustdoc
  # rewrites the search index they all share, one at a time. `--check` is not
  # stable yet, so it gets a target dir of its own.
  step docs    inshell "RUSTC_BOOTSTRAP=1 RUSTDOCFLAGS='-D warnings -Zunstable-options --check' cargo doc $pkgs --no-deps --target-dir target/doc-check"

  fail=0
  if [[ -x "$HOME/.cargo/bin/cargo-kani" ]]; then
    # Kani: skip crates whose sources (and their path deps') match the last
    # passing run (KANI_FORCE=1 re-proves everything). Most crates keep one
    # core busy most of the time, so the pool counts running processes, not
    # crates: another crate starts while there is a core for it. The ones that
    # took longest last time go first, so none is left to finish alone.
    mkdir -p target/logs target/kani/logs target/kani/stamps
    s=$(date +%s)
    fp_file=$(mktemp target/logs/kani-fp.XXXXXX)
    inshell "scripts/kani-fingerprint.sh $(echo $nostd_crates)" > "$fp_file"
    ordered=$(while read -r c fp; do
      echo "$(grep -h 'Verification Time' "target/kani/logs/$c.log" 2>/dev/null |
        awk '{s += $3} END {print int(s)}') $c $fp"
    done < "$fp_file" | sort -rn | cut -d' ' -f2-)
    todo=(); cached=0; declare -A seen=()
    while read -r c fp; do
      # A crate is proved at most once per run (two concurrent Kani runs of
      # one crate share its target dir).
      [[ -n "${seen[$c]:-}" ]] && continue; seen[$c]=1
      if [[ -z "${KANI_FORCE:-}" && "$fp" != none && -f "target/kani/stamps/$c" && "$(cat "target/kani/stamps/$c")" == "$fp" ]]; then
        cached=$((cached + 1))
      else
        todo+=("$c")
      fi
    done <<<"$ordered"
    export KANI_JOBS=${KANI_JOBS:-4}
    cores=${KANI_CORES:-$(nproc)}
    # At most this many crates, whatever the processes say: a crate that has
    # just started does not show yet.
    par=$(( cores / 2 > 1 ? cores / 2 : 1 ))
    full() { (( $(pgrep -cx 'cbmc|goto-.*|kani-compiler|rustc|kissat' || true) >= cores )); }
    echo "==> kani (${#todo[@]} to prove, $cached unchanged since last pass; $cores cores)"
    for c in "${todo[@]}"; do
      # One of ours always runs, however busy others keep the machine.
      while running=$(jobs -rp | wc -l)
        (( running >= par )) || { (( running > 0 )) && full; }; do sleep 0.5; done
      (
        if nice scripts/kani.sh --package "$c" > "target/kani/logs/$c.log" 2>&1; then
          # Record the pass; a missing fingerprint only costs a re-prove next time.
          fp=$(grep "^$c " "$fp_file" | cut -d' ' -f2) || fp=""
          if [[ -n "$fp" ]]; then echo "$fp" > "target/kani/stamps/$c"; else rm -f "target/kani/stamps/$c"; fi
          printf '    %-20s %s\n' "$c" "$(grep -E '^Complete -' "target/kani/logs/$c.log" | tail -1)"
        else
          rm -f "target/kani/stamps/$c"
          # First, and whatever the log says: a proof that was killed leaves no
          # line to find, and an unrecorded failure would pass the gate.
          echo "$c" >> "$fp_file.failed"
          printf '    %-20s FAILED (see target/kani/logs/%s.log)\n' "$c" "$c"
          grep -E 'Verification failed|FAILED|error' "target/kani/logs/$c.log" | head -5 || true
        fi
      ) &
    done
    # Failures are in the file: most jobs are long gone, and their exit
    # status with them.
    wait
    [[ ! -s "$fp_file.failed" ]] || { fail=1; echo "    NOT PROVED: $(sort "$fp_file.failed" | xargs)"; }
    echo "    ($(( $(date +%s) - s ))s)"
  else
    echo "(kani not installed; run scripts/kani-setup.sh)"
  fi
  (( fail )) && { echo "GATE FAILED"; exit 1; }
fi
echo "ALL GREEN ($(( $(date +%s) - t0 ))s)"
