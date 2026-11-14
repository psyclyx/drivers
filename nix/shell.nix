{
  mkShell,
  writeShellScriptBin,
  rust-bin,
  cargo-nextest,
  wasmtime,
  wasm-tools,
  treefmt,
  nixfmt,
  taplo,
}:
let
  # Pinned stable toolchain with every target the pure crates must build for.
  toolchain = rust-bin.stable.latest.default.override {
    extensions = [
      "rust-src"
      "rust-analyzer"
      "clippy"
      "rustfmt"
      "llvm-tools"
    ];
    targets = [
      "wasm32-unknown-unknown"
      "wasm32-wasip1"
      "x86_64-unknown-none"
      "aarch64-unknown-none"
    ];
  };

  # Miri is nightly-only. Rather than putting a second `cargo` on PATH, expose a
  # single `cargo-miri-nightly` wrapper that runs the nightly toolchain's miri.
  nightly = rust-bin.selectLatestNightlyWith (
    t:
    t.minimal.override {
      extensions = [
        "miri"
        "rust-src"
      ];
    }
  );
  miri = writeShellScriptBin "miri" ''
    export PATH="${nightly}/bin:$PATH"
    exec cargo miri "$@"
  '';
in
mkShell {
  packages = [
    toolchain
    miri
    cargo-nextest
    wasmtime
    wasm-tools
    treefmt
    nixfmt
    taplo
  ];
}
