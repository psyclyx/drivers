#!/usr/bin/env bash
# Crate sets for the scripts, read from `cargo metadata` by each crate's
# `[package.metadata.drivers] role` (docs/cohesion-pass-4.md D1), never
# inferred from names or paths.
#
#   scripts/crates.sh resolve <name>   package name for a package, lib or dependency-key name
#                                      (`nvme`, `pure-nvme`, `bt-hci`, `bt_hci_model` ...)
#   scripts/crates.sh nostd            no_std crates: roles core/spec/subsys/family/driver
#                                      without `std = true` (the wasm32, x86_64-none and Kani set)
#   scripts/crates.sh models <pkg>     the models of <pkg> (`model-of = "<pkg>"`)
#   scripts/crates.sh harness          workspace members with role harness
#   scripts/crates.sh deps             check every dependency edge against D2 (exit 1 on a violation)
#
# Every list is sorted and has each package once. Runs inside the nix shell
# (re-enters it when cargo or jq is missing).
set -euo pipefail
cd "$(dirname "$0")/.."
if ! command -v jq >/dev/null || ! command -v cargo >/dev/null; then
  exec nix-shell -A shell --run "$(printf '%q ' "scripts/crates.sh" "$@")"
fi

meta() { cargo metadata --no-deps --format-version 1 2>/dev/null; }

# Edges D2 forbids today, each removed by a later phase of cohesion pass 4.
# `deps` reports these as known; an entry whose edge no longer exists is an
# error, so the list only shrinks. Format: "<from-package> <to-package>".
known_violations=(
  # subsys -> driver: XhciHost moves into xhci as `hcd` behind feature `usb`
  # (Phase 3, family F3, finding C10).
  "pure-usb pure-xhci"
)

case "${1:-}" in
  resolve)
    name=${2:?usage: crates.sh resolve <name>}
    us=${name//-/_}
    meta | jq -r --arg n "$name" --arg u "$us" --arg p "pure-$name" '
      [.packages[] | select(.name == $n or .name == $p
        or any(.targets[]; (.kind | index("lib")) and .name == $u)) | .name] | unique
      | if length == 1 then .[0] else empty end' | grep . ||
      { echo "crates.sh: no unique workspace package for '$name'" >&2; exit 2; }
    ;;
  nostd)
    meta | jq -r '.packages[] | .metadata.drivers as $d
      | select(($d.role // "") | IN("core", "spec", "subsys", "family", "driver"))
      | select(($d.std // false) | not) | .name' | sort -u
    ;;
  models)
    pkg=${2:?usage: crates.sh models <package>}
    meta | jq -r --arg p "$pkg" '.packages[] | select(.metadata.drivers."model-of" == $p) | .name' | sort -u
    ;;
  harness)
    meta | jq -r '.packages[] | select(.metadata.drivers.role == "harness") | .name' | sort -u
    ;;
  deps)
    # D2 as data: the roles a normal or build dependency may point at.
    # Dev-dependencies (tests, benches, examples) may use anything but a
    # harness, like a model. A no_std crate may never depend on a std one.
    mkdir -p target
    known=$(printf '%s\n' "${known_violations[@]}" | jq -R . | jq -s .)
    meta | jq -r --argjson known "$known" '
      def allowed: {
        core: ["core"], spec: ["core"], subsys: ["core", "spec"],
        family: ["core", "spec"], driver: ["core", "spec", "family", "subsys"],
        model: ["core", "spec", "subsys", "family", "driver", "model"],
        harness: ["core", "spec", "subsys", "family", "driver", "model", "harness"]
      };
      def nostd: .metadata.drivers as $d | (($d.role // "") | IN("core", "spec", "subsys", "family", "driver")) and (($d.std // false) | not);
      (reduce .packages[] as $p ({}; .[$p.name] = $p)) as $pkgs
      | [ .packages[] as $p
          | ($p.metadata.drivers.role // null) as $role
          | if $role == null or (allowed[$role] == null) then "BAD  \($p.name): no valid [package.metadata.drivers] role (\($role))" else
            ( $p.dependencies[] | select(.path != null) | . as $d
              | $pkgs[$d.name] as $t | ($t.metadata.drivers.role // "?") as $trole
              | ($d.kind // "normal") as $kind
              | "\($p.name) \($d.name)" as $edge
              | (if $kind == "dev" then ($trole != "harness")
                 else ((allowed[$role] | index($trole)) != null)
                   and ((($p | nostd) and ($t.metadata.drivers.std // false)) | not)
                 end) as $ok
              | if $ok then empty
                elif ($known | index($edge)) != null then "KNOWN \($edge) (\($role) -> \($trole), \($kind))"
                else "BAD  \($p.name) -> \($d.name): \($role) -> \($trole) (\($kind)) breaks D2" end )
            end ] as $lines
      | ([ .packages[] as $p | $p.dependencies[] | select(.path != null) | "\($p.name) \(.name)" ] | unique) as $edges
      | $lines + [ $known[] | select(($edges | index(.)) == null) | "BAD  stale known-violation entry \"\(.)\": the edge is gone, remove it from scripts/crates.sh" ]
      | .[]' | sort -u > target/deps-check.txt
    grep -c '^KNOWN' target/deps-check.txt | xargs -I{} echo "    {} known violation(s), each removed by a later phase:"
    grep '^KNOWN' target/deps-check.txt | sed 's/^KNOWN /      /' || true
    if grep -q '^BAD' target/deps-check.txt; then grep '^BAD' target/deps-check.txt; exit 1; fi
    ;;
  *) sed -n '2,15p' "$0" >&2; exit 2 ;;
esac
