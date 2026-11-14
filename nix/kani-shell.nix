{
  mkShell,
  rustup,
  patchelf,
}:
# Kani (bounded model checker for Rust) is not in nixpkgs and pins its own
# nightly, so it lives in a separate shell driven by rustup. `cargo kani
# setup` detects NixOS and patchelfs the downloaded binaries itself.
# Run `scripts/kani-setup.sh` once, then `scripts/kani.sh -p pure-hw`.
mkShell {
  packages = [
    rustup
    patchelf
  ];
  KANI_VERSION = "0.68.0";
  shellHook = ''
    export PATH="$HOME/.cargo/bin:$PATH"
  '';
}
