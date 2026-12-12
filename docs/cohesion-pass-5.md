# Cohesion pass 5: shared layers

Branch `cohesion-5` (from `wave-10` at 31a4900). Every roadmap row is ✓;
this pass lifts the duplication the new crates recorded in their READMEs
into the lowest layer whose charter fits (ARCHITECTURE.md "Layers of the
workspace"), so a reader of one driver can read the next. Standing
instructions: `docs/agent-brief.md`. Behaviour must not change: every
test, audit, removal sweep, QEMU scenario stays green and Kani counts
never drop (harnesses move with the code they prove).

| Lane | Lift | Consumers |
|---|---|---|
| A | `spec/ieee80211` (frame control, rx status fields, AC→queue mapping, tx completion status — only what ≥2 drivers really share); a Realtek family crate for rtw88/rtw89's shared ring index and descriptor arithmetic if it carries its weight | iwlwifi, ath11k, mt76, rtw88, rtw89 |
| B | HD Audio core: `spec/hda` (pure: BDL codec, stream descriptor/verb codecs) and/or a `drivers/sound/hda-core` family crate (stream/link register handling) | hda, sof |
| C | Intel AdminQ (Linux `libie`): descriptor codec, control queue generic over its register set, capability records, bit packing — into `intel-eth` or a new Intel family crate | i40e, ice |
| D | `spec/mpi2` (MPI2 request/reply descriptors, IOC INIT, SGEs); RSS key/indirection packing into `spec/eth`; usb-audio onto `usb::wire::ch9::max_periodic_payload` | megaraid-sas, mpt3sas; r8169, intel-eth, mlx5, i40e/ice where they pack RSS; usb-audio |

Rules: each lane owns the new crate(s) and the consumer crates listed in
its row (lane C and D both touch i40e/ice only for different modules:
coordinate by re-reading before each edit; D's RSS change in i40e/ice is
one small call-site edit). Register new crates in the root `Cargo.toml`,
README and ARCHITECTURE.md's layer table. Scope gates with `-p`; run the
unscoped gate only with `--fast`; no Kani on crates you don't own; format
only your crates; never `while pgrep -f`; don't commit. Report lines
removed vs added and what you decided not to lift and why.
