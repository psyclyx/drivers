#!/usr/bin/env bash
# Measure the cohesion-pass-4 boilerplate categories (docs/cohesion-pass-4.md
# §1.1, B1-B12) over one tree. Usage:
#   measure.sh TREE_ROOT            > out.tsv     (key<TAB>value lines)
#   measure.sh TREE_ROOT -v                       (also list crates per class)
# Works on both layouts:
#   flat   (<= 4ce0405): crates/pure-*, crates/pure-*-model, crates/boot-qemu*, crates/hal-baremetal
#   nested (cohesion 4): base/{hw,probe,sim}, spec/*, subsys/*, drivers/<class>/<dev>,
#                        any */model, harness/*
# Classes:
#   drv     driver crates comparable across trees: every driver/subsys/spec crate
#           that existed at 4ce0405 (flat: pure-* minus hw, sim, *-model; 38 crates)
#   new     shared crates added by pass 4: family/intel-eth, spec/{eth,hid,rtc}
#   model   device models (*-model / */model)
#   harn    boot-qemu, boot-qemu-x86, scenarios ; halbm = hal-baremetal
#   hw sim probe
# All "lines" are physical lines of .rs files; "non-test" removes #[cfg(test)]
# items. Code greps ignore comments (strings kept). target/ and reference/ skipped.
set -eo pipefail
ROOT=$(cd "${1:?tree root}" && pwd)
VERBOSE=${2:-}
HERE=$(cd "$(dirname "$0")" && pwd)
L="perl $HERE/lib.pl"
NEW_SHARED_NAMES="intel-eth eth hid rtc"

declare -a DRV NEW MODEL HARN HALBM HW SIM PROBE
if [[ -d $ROOT/crates/pure-hw ]]; then
    LAYOUT=flat
    for d in "$ROOT"/crates/*/; do
        d=${d%/}; b=$(basename "$d")
        [[ -f $d/Cargo.toml ]] || continue
        case $b in
            pure-hw) HW+=("$d") ;;
            pure-sim) SIM+=("$d") ;;
            pure-probe) PROBE+=("$d") ;;
            *-model) MODEL+=("$d") ;;
            boot-qemu|boot-qemu-x86|scenarios) HARN+=("$d") ;;
            hal-baremetal) HALBM+=("$d") ;;
            pure-*) DRV+=("$d") ;;
        esac
    done
else
    LAYOUT=nested
    HW=("$ROOT/base/hw"); SIM=("$ROOT/base/sim")
    [[ -d $ROOT/base/probe ]] && PROBE=("$ROOT/base/probe")
    while IFS= read -r c; do
        d=$(dirname "$c")
        rel=${d#"$ROOT"/}
        b=$(basename "$d")
        case $rel in
            base/*) ;;
            */model) MODEL+=("$d") ;;
            harness/hal-baremetal) HALBM+=("$d") ;;
            harness/*) HARN+=("$d") ;;
            drivers/*/*|subsys/*|spec/*)
                if [[ " $NEW_SHARED_NAMES " == *" $b "* ]]; then NEW+=("$d"); else DRV+=("$d"); fi ;;
        esac
    done < <(find "$ROOT" \( -name target -o -name reference -o -name .git \) -prune -o -name Cargo.toml -print | sort)
fi

# rs files of crates ($@), optional subdir filter in $SUB (src|tests|benches|''),
# never descending into a nested model/ (it is its own crate).
rs() {
    local d
    for d in "$@"; do
        local base=$d
        [[ -n ${SUB:-} ]] && base=$d/$SUB
        [[ -d $base ]] || continue
        find "$base" \( -name target -o -name reference \) -prune -o \
            -path "$d/model" -prune -o -name '*.rs' -type f -print
    done | sort
}
g() { grep "$@" || true; }
out() { printf '%s\t%s\n' "$1" "$2"; }
first() { echo "$1"; }
second() { echo "$2"; }
third() { echo "$3"; }
# run lib.pl on a file list read from stdin; empty list -> "0 0"
run() { local f; f=$(cat); if [[ -z $f ]]; then echo "0 0 0"; else $L "$@" $f; fi; }
pair() { # key run-args...  -> key.n key.m
    local key=$1; shift
    local r; r=$(run "$@")
    out "$key.n" "$(first $r)"; out "$key.m" "$(second $r)"
}

out layout $LAYOUT
out crates.drv ${#DRV[@]}; out crates.new ${#NEW[@]}; out crates.model ${#MODEL[@]}
out crates.harn ${#HARN[@]}
if [[ $VERBOSE == -v ]]; then
    for v in DRV NEW MODEL HARN HALBM HW SIM PROBE; do
        eval "printf '# %s: ' $v; for x in \"\${$v[@]}\"; do printf '%s ' \"\${x#$ROOT/}\"; done; echo" >&2
    done
fi

########## totals
r=$(SUB=src rs "${DRV[@]}" | run -tests lines);   out total.drv_src_lines "$(second $r)"
r=$(SUB=src rs "${DRV[@]}" | run lines);          out total.drv_src_nontest_lines "$(second $r)"
r=$(SUB=src rs "${NEW[@]}" | run -tests lines);   out total.new_src_lines "$(second $r)"
r=$(SUB=src rs "${NEW[@]}" | run lines);          out total.new_src_nontest_lines "$(second $r)"
r=$(SUB= rs "${DRV[@]}" | run -tests lines);      out total.drv_all_rs_lines "$(second $r)"
r=$(SUB=src rs "${MODEL[@]}" | run -tests lines); out total.model_src_lines "$(second $r)"
r=$(SUB= rs "${MODEL[@]}" | run -tests lines);    out total.model_all_rs_lines "$(second $r)"
r=$(SUB= rs "${HARN[@]}" | run -tests lines);     out total.harn_lines "$(second $r)"
r=$(SUB= rs "${HALBM[@]}" | run -tests lines);    out total.halbm_lines "$(second $r)"
for c in HW SIM PROBE; do
    eval "set -- \"\${$c[@]}\""
    if [[ $# -gt 0 ]]; then r=$(SUB=src rs "$@" | run -tests lines); else r="0 0"; fi
    out "total.${c,,}_src_lines" "$(second $r)"
done
# test files (tests/ + benches/) of driver crates
r=$(SUB=tests rs "${DRV[@]}" | run -tests lines);   out total.drv_tests_dir_lines "$(second $r)"

########## kani
k() { local r; r=$(run -tests grep '#\[kani::proof\]'); second $r; }
out kani.drv "$(SUB= rs "${DRV[@]}" | k)"
out kani.new "$(SUB= rs "${NEW[@]}" | k)"
out kani.hw "$(SUB= rs "${HW[@]}" | k)"
out kani.all "$(find "$ROOT" \( -name target -o -name reference -o -name .git \) -prune -o -name '*.rs' -print | run -tests grep '#\[kani::proof\]' | awk '{print $2}')"
out tests.static_test_attrs "$(find "$ROOT" \( -name target -o -name reference -o -name .git \) -prune -o -name '*.rs' -print | run -tests grep '#\[(tokio::)?test\]' | awk '{print $2}')"

DSRC=$(SUB=src rs "${DRV[@]}")
DERR=$(grep '/error\.rs$' <<<"$DSRC" || true)
DNOERR=$(grep -v '/error\.rs$' <<<"$DSRC" || true)
MSRC=$(SUB=src rs "${MODEL[@]}")
DISPLAY_RE='impl(<[^>]*>)?\s+(core::fmt::|fmt::)?Display\s+for\b'
FROM_RE='impl(<[^>]*>)?\s+(core::convert::)?From<'

########## B1 error plumbing (driver crates, non-test)
out B1.error_rs_files "$(wc -l <<<"$DERR" | awk -v e="$DERR" '{print (e==""?0:$1)}')"
r=$(run lines <<<"$DERR"); out B1.error_rs_nontest_lines "$(second $r)"
pair B1.display_impls_error_rs blocks "$DISPLAY_RE" <<<"$DERR"
pair B1.display_impls_all_src blocks "$DISPLAY_RE" <<<"$DSRC"
r=$(run arms "$DISPLAY_RE" <<<"$DSRC"); out B1.display_arms_all_src "$(first $r)"
pair B1.from_impls_error_rs blocks "$FROM_RE" <<<"$DERR"
pair B1.from_impls_all_src blocks "$FROM_RE" <<<"$DSRC"
pair B1.wait_helpers blocks 'fn (from_wait|timed_out|wait_err)\b' <<<"$DSRC"
pair B1.errors_macro_uses grep '\b(hw|pure_hw)::errors!\s*\{|^\s*errors!\s*\{' <<<"$DSRC"
# lines inside errors! { .. } invocations and the "=> \"..\"" arms they carry
r=$(run blocks '\berrors!\s*\{' <<<"$DSRC"); out B1.errors_macro_lines "$(second $r)"
r=$(run grep '=>\s*"' <<<"$DERR"); out B1.errors_table_arms_in_error_rs "$(first $r)"
# shared cost: hw error.rs (non-test)
r=$(SUB=src rs "${HW[@]}" | g '/error\.rs$' | run lines); out B1.shared.hw_error_rs_nontest "$(second $r)"
r=$(SUB=src rs "${NEW[@]}" | g '/error\.rs$' | run lines); out B1.new_crates_error_rs_nontest "$(second $r)"

########## B2 wait call glue (driver crates src, non-test)
pair B2.direct_wait_calls calls '(?<![.\w])(wait_for|wait_bit|wait_field)\(' <<<"$DSRC"
pair B2.new_wait_calls calls '\bwait::(until|field|bit|backoff)\(' <<<"$DSRC"
pair B2.paced_start calls '\bPaced::start\(' <<<"$DSRC"
pair B2.local_dot_wait_bit calls '\.wait_bit\(' <<<"$DSRC"
pair B2.local_dot_wait calls '\.wait\(' <<<"$DSRC"
pair B2.local_wrapper_fns blocks '\bfn (wait|wait_bit)\s*[<(]' <<<"$DSRC"
r=$(run grep '\bt\.[a-z0-9_]+_poll\b' <<<"$DSRC");   out B2.t_dot_x_poll_refs "$(second $r)"
r=$(run grep '\.[a-z0-9_]+_poll\b' <<<"$DSRC");      out B2.any_dot_x_poll_refs "$(second $r)"
r=$(run grep 'let\s+t\s*=\s*[^;]*(timeouts|\bhw\.t)\b[^;]*;' <<<"$DSRC"); out B2.let_t_timeouts "$(first $r)"
r=$(run grep '\bWaitError::|\bfrom_wait\b' <<<"$DNOERR"); out B2.waiterror_lines_outside_error_rs "$(first $r)"
r=$(run grep 'Err\(t\)\s*=>' <<<"$DSRC"); out B2.err_t_arms "$(first $r)"
r=$(SUB=src rs "${HW[@]}" | g '/wait\.rs$' | run lines); out B2.shared.hw_wait_rs_nontest "$(second $r)"

########## B3 Timeouts structs (driver crates src, non-test)
pair B3.timeouts_structs blocks 'pub struct Timeouts\b' <<<"$DSRC"
# fields: "pub name:" lines inside Timeouts structs
TF=$(perl -ne '
    if (/pub struct Timeouts\b/) { $in=1; $d=0; }
    if ($in) { $d += () = /\{/g; $d -= () = /\}/g;
        if (/^\s*pub\s+([a-z0-9_]+)\s*:/) { $f++; $p++ if $1 =~ /_poll$/; $b++ if /:\s*(hw::|pure_hw::)?(wait::)?Bound\b/; }
        if ($d <= 0 && /\}/) { $in=0 } }
    END { printf "%d %d %d\n", $f//0, $p//0, $b//0 }' $DSRC /dev/null)
out B3.fields "$(first $TF)"; out B3.poll_fields "$(second $TF)"; out B3.bound_fields "$(third $TF)"
pair B3.impl_timeouts_blocks blocks '^\s*impl\s+Timeouts\b' <<<"$DSRC"
# impl Default whose body is Self::LINUX / ::LINUX (any type)
DEF=$(perl -0ne 'while (/impl\s+Default\s+for\s+(\w+)\s*\{(?:[^{}]|\{(?:[^{}]|\{[^{}]*\})*\})*\}/g) { $n++ if $& =~ /LINUX/ }; END { print $n//0, "\n" }' $DSRC /dev/null)
out B3.impl_default_linux "$DEF"
ALLTB=$( { SUB=tests rs "${DRV[@]}" "${NEW[@]}" "${MODEL[@]}"; SUB=benches rs "${DRV[@]}" "${NEW[@]}" "${MODEL[@]}"; SUB=src rs "${DRV[@]}" "${NEW[@]}" "${MODEL[@]}"; } )
pair B3.fast_helpers -tests blocks '\bfn (fast|fast_cfg|fast_timeouts|short|short_timeouts|quick_timeouts)\s*[<(]' <<<"$ALLTB"

########## B4 log! (driver crates src, non-test)
r=$(run logs <<<"$DSRC"); out B4.log_calls "$(first $r)"; out B4.log_with_typed_prefix "$(second $r)"; out B4.log_lines "$(third $r)"
r=$(SUB=src rs "${NEW[@]}" | run logs); out B4.new_crates_log_calls "$(first $r)"

########## B5 test scaffolding
CM=$(find "$ROOT" \( -name target -o -name reference -o -name .git \) -prune -o -path '*/tests/common/mod.rs' -print | sort)
out B5.common_mod_files "$(grep -c . <<<"$CM" || true)"
r=$(run -tests lines <<<"$CM"); out B5.common_mod_lines "$(second $r)"
pair B5.common_world_helpers -tests blocks '\bfn (world|world_with|bring_up|ms|us)\s*[<(]' <<<"$CM"
ALLRS=$(find "$ROOT" \( -name target -o -name reference -o -name .git \) -prune -o -name '*.rs' -print | sort)
r=$(run -tests grep 'BusAddr\(0x1000_0000\)' <<<"$ALLRS"); out B5.busaddr_1000_0000_literals "$(second $r)"
r=$(run -tests grep 'BusAddr\(0x1000_0000\)' <<<"$CM"); out B5.busaddr_1000_0000_in_common_mod "$(second $r)"
TESTS=$(grep '/tests/' <<<"$ALLRS" || true)
r=$(run -tests files 'Access::(Read|Write)\b' <<<"$TESTS"); out B5.test_files_matching_access "$(first $r)"; out B5.access_read_write_sites "$(second $r)"
r=$(run -tests grep '\btrace::' <<<"$TESTS"); out B5.trace_helper_refs_in_tests "$(second $r)"

########## B6 boot harness
out B6.harness_crates "$(for d in "${HARN[@]}"; do basename "$d"; done | tr '\n' ' ')"
r=$(SUB= rs "${HARN[@]}" | run -tests lines); out B6.harness_lines "$(second $r)"
for d in "${HARN[@]}"; do r=$(SUB= rs "$d" | run -tests lines); out "B6.lines.$(basename "$d")" "$(second $r)"; done
# lines identical between boot-qemu and boot-qemu-x86 files of the same relative path
BQ= ; BX=
for d in "${HARN[@]}"; do case $(basename "$d") in boot-qemu) BQ=$d ;; boot-qemu-x86) BX=$d ;; esac; done
DUP=0; SAMEF=0
if [[ -n $BQ && -n $BX ]]; then
    while IFS= read -r f; do
        rel=${f#"$BQ"/}
        if [[ -f $BX/$rel ]]; then
            SAMEF=$((SAMEF+1))
            common=$(diff --unchanged-line-format='%L' --old-line-format= --new-line-format= "$f" "$BX/$rel" | wc -l || true)
            DUP=$((DUP+common))
        fi
    done < <(SUB= rs "$BQ")
fi
out B6.same_path_files_bq_vs_x86 $SAMEF; out B6.identical_lines_bq_vs_x86 $DUP
r=$(SUB= rs "${HALBM[@]}" | run -tests lines); out B6.hal_baremetal_lines "$(second $r)"

########## B7 Intel Ethernet
for n in igb igc e1000e r8169; do
    d=$(printf '%s\n' "${DRV[@]}" | g -E "/(pure-)?$n$" || true)
    r=$(SUB=src rs $d | run -tests lines); out "B7.src_lines.$n" "$(second $r)"
done
for d in "${NEW[@]}"; do r=$(SUB=src rs "$d" | run -tests lines); out "B7.shared.src_lines.$(basename "$d")" "$(second $r)"; done
# functions with byte-identical bodies (whitespace-normalised, >=3 lines) between igb and igc src
IGB=$(printf '%s\n' "${DRV[@]}" | g -E '/(pure-)?igb$' || true); IGC=$(printf '%s\n' "${DRV[@]}" | g -E '/(pure-)?igc$' || true)
IDENT=$(perl -e '
  sub fns { my %h; for my $f (@_) { open my $fh, "<", $f or next; local $/; my $t = <$fh>;
      while ($t =~ /^[ \t]*(?:pub(?:\([^)]*\))?\s+)?(?:const\s+)?(?:async\s+)?fn\s+(\w+)[^{;]*(\{(?:[^{}]++|(?2))*\})/mg) {
        my ($n,$b) = ($1,$2); my $lines = () = $b =~ /\n/g; next if $lines < 3; (my $k = $b) =~ s/\s+/ /g; $h{$k} = $lines + 1; } } \%h }
  my @a = split /\n/, $ARGV[0]; my @b = split /\n/, $ARGV[1];
  my $x = fns(@a); my $y = fns(@b); my ($n,$l) = (0,0);
  for (keys %$x) { if (exists $y->{$_}) { $n++; $l += $x->{$_} } } print "$n $l\n";' \
  "$(SUB=src rs $IGB)" "$(SUB=src rs $IGC)")
out B7.igb_igc_identical_fns "$(first $IDENT)"; out B7.igb_igc_identical_fn_lines "$(second $IDENT)"

########## B8 model scaffolding
r=$(run -tests grep '\b(gone|vanished)\s*:\s*bool' <<<"$MSRC"); out B8.gone_vanished_bool_fields "$(first $r)"
r=$(run -tests grep '\bgone\b' <<<"$MSRC"); out B8.ident_gone_refs "$(second $r)"
r=$(run -tests grep '\bvanished\b' <<<"$MSRC"); out B8.ident_vanished_refs "$(second $r)"
r=$(run -tests files '\bif\s+(self\.)?(gone|vanished)\b|\bself\.(gone|vanished)\b' <<<"$MSRC"); out B8.model_files_with_gone_vanished_checks "$(first $r)"
r=$(run -tests grep '\bPresence\b|\.presence\b' <<<"$MSRC"); out B8.presence_refs "$(second $r)"
pair B8.dwordregs_impls -tests blocks 'impl(<[^>]*>)?\s+(\w+::)*DwordRegs\s+for\b' <<<"$MSRC"
r=$(run -tests grep '\bDwordRegs\b' <<<"$MSRC"); out B8.dwordregs_refs "$(second $r)"
# hex register-offset consts typed in models: const NAME: u32|u64|usize|u16 = 0x..
HEXM=0; HEXC=0
for d in "${MODEL[@]}"; do
    c=$(SUB=src rs "$d" | run -tests grep '^\s*(pub(\([^)]*\))?\s+)?const\s+[A-Z][A-Z0-9_]*\s*:\s*(u16|u32|u64|usize)\s*=\s*0x[0-9a-fA-F_]+\s*;' | awk '{print $1}')
    [[ ${c:-0} -gt 0 ]] && HEXM=$((HEXM+1)); HEXC=$((HEXC+${c:-0}))
done
out B8.models_with_hex_consts $HEXM; out B8.hex_consts_in_models $HEXC
r=$(run -tests files '\b(pure_)?[a-z0-9_]+::regs::' <<<"$MSRC"); out B8.model_files_importing_driver_regs "$(first $r)"
r=$(SUB=src rs "${SIM[@]}" | run -tests lines); out B8.shared.sim_src_lines "$(second $r)"

########## B9 PCI glue (driver crates src, non-test)
pair B9.for_pci_config_fns blocks '\bfn for_pci_config\b' <<<"$DSRC"
r=$(run grep '\bconst\s+\w+\s*:\s*u16\s*=\s*0x8086\b' <<<"$DSRC"); out B9.const_0x8086_defs "$(first $r)"
r=$(run grep '0x8086\b' <<<"$DSRC"); out B9.any_0x8086 "$(second $r)"
r=$(SUB=src rs "${HW[@]}" | run grep '0x8086\b'); out B9.hw_0x8086 "$(second $r)"
r=$(run grep '\bfn for_pci\b' <<<"$DSRC"); out B9.for_pci_fns "$(first $r)"

########## B10 small shared algorithms: definitions per class
B10() { # key regex
    local key=$1 re=$2 r
    r=$(run -tests grep "$re" <<<"$DSRC"); out "B10.$key.drv" "$(first $r)"
    r=$(run -tests grep "$re" <<<"$MSRC"); out "B10.$key.model" "$(first $r)"
    r=$( { SUB=src rs "${NEW[@]}" "${HW[@]}" "${SIM[@]}"; } | run -tests grep "$re"); out "B10.$key.shared" "$(first $r)"
}
B10 calendar_fns '\bfn (is_leap_year|days_in_month|month_days|year_days|days_from_civil|civil_from_days|mktime64|time64_to_tm|date_from_days|split_secs|split_day_seconds)\b'
B10 bcd_fns '\bfn (bcd|bcd2bin|bin2bcd|from_bcd|to_bcd|bcd_to_bin|bin_to_bcd)\b'
B10 tag_free_mask_idiom 'let\s+(mut\s+)?free\s*=\s*!\s*self\.'
B10 tagset_uses '\bTagSet\b'
B10 eth_crc_fns '\bfn (ether_crc|ether_crc_le|ether_crc_be|crc32_be_lsb_first|crc32_le|crc32_be|ether_crc32)\b'
B10 eth_crc_poly_consts '0x(EDB8_?8320|edb8_?8320|04C1_?1DB7|04c1_?1db7)\b'
B10 ext_cap_walk_fns '\bfn (find_ext_capability|ext_capabilities)\b|\bstruct ExtCapabilities\b'
B10 pcie_devctl_fns '\bfn (set_readrq|readrq_encoding|set_mps|pcie_set_readrq)\b'

########## B11 docs and accessors (driver crates src)
r=$(run -tests grepraw '^\s*//!' <<<"$DSRC"); out B11.inner_doc_lines "$(first $r)"
r=$(g '/src/lib\.rs$' <<<"$DSRC" | run -tests grepraw '^\s*//!'); out B11.inner_doc_lines_lib_rs "$(first $r)"
pair B11.accessors blocks '\bpub\s+(const\s+)?fn (config|quirks|timeouts|mmio)\s*\(\s*&(mut\s+)?self\s*\)' <<<"$DSRC"

########## B12 register maps and quirk tables (driver crates)
REGF=$(grep -E '/regs\.rs$|/regs/' <<<"$DSRC" || true); QF=$(grep -E '/quirks\.rs$|/quirks/' <<<"$DSRC" || true)
r=$(run -tests lines <<<"$REGF"); out B12.regs_lines "$(second $r)"
r=$(run -tests lines <<<"$QF"); out B12.quirks_lines "$(second $r)"
r=$(g -E '/regs\.rs$' <<<"$DSRC" | run -tests lines); out B12.regs_rs_only_lines "$(second $r)"
r=$(g -E '/quirks\.rs$' <<<"$DSRC" | run -tests lines); out B12.quirks_rs_only_lines "$(second $r)"
r=$(run lines <<<"$REGF"); out B12.regs_nontest_lines "$(second $r)"
r=$(run lines <<<"$QF"); out B12.quirks_nontest_lines "$(second $r)"
r=$(run -tests grep '\bregs!\s*\{' <<<"$DSRC"); out B12.regs_macro_uses "$(first $r)"
r=$(SUB=src rs "${NEW[@]}" | g -E '/regs\.rs$' | run -tests lines); out B12.new_crates_regs_lines "$(second $r)"

########## shared cost summary (src lines incl. tests)
for f in error.rs wait.rs regmap.rs tags.rs event.rs lifecycle.rs exec.rs time.rs; do
    r=$(SUB=src rs "${HW[@]}" | g "/$f\$" | run -tests lines); out "shared.hw.$f" "$(second $r)"
done
