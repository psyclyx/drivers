# halos-qcom-csiphy

Qualcomm CSI PHY v1.2.5 and v2.4.0 for D-PHY pairs and C-PHY trios. The driver
takes a receiver register mapping, a physical lane description and
timings for each sensor. No platform pin or receiver selection is stored.

## Scope and Linux references

- `cam_csiphy_core.c` and `cam_csiphy_dev.h` define lane assignments,
  shared clocks, lane enables, timing substitution and stream changes.
- `cam_csiphy_soc.c` defines reset and interrupt handling.
- `cam_csiphy_update_secure_info` and `cam_csiphy_notify_secure_mode`
  describe the per-source masks and monitor requests. Downstream
  `drivers/firmware/qcom_scm-smc.c` returns transport status directly
  from `__qcom_scm_camera_protect_phy_lanes`.
- `include/cam_csiphy_1_2_5_hwreg.h` provides common controls, analogue
  tuning, the separate D-PHY split configuration, three C-PHY bandwidth
  ranges, pulse durations and reserved IRQ mask bits.

Ordinary D-PHY supports one to four data lanes. In split mode lanes 0
and 1 use the dedicated clock. Lane 2 uses bank 6 as a second clock.
C-PHY supports a multi-trio source or up to three separate single-trio
sources. Each configured source retains its own settle count and data
rate. Shared clock and lane conflicts fail before MMIO.

The `v24` module is revision 2.4.0, the six receivers of SM8850 (OnePlus
15). It is a module and not a table row because the register map and the
start order differ. Digital and analogue words share a lane bank, a
reference generator must settle first, a second sensor is programmed
without a reset, and reset is released last.

- `include/cam_csiphy_2_4_0_hwreg.h`, `_infiniti_main.h` and
  `_infiniti_tele.h` give the lane programs, 29 C-PHY rates up to 6
  Gsymbols/s (folded into 13 rows) and the per-camera analogue words.
- `cam_csiphy_core.c`: `CAM_START_DEV`, `cam_csiphy_config_dev`,
  `cam_csiphy_release_from_reset_state`, `cam_csiphy_get_settle_count`.

## Layout and ownership

`wire` validates sources and derives a `Plan`. `regs` and `lanes`
describe the common controls and digital and analogue banks. `ctrl`
uses fixed delays plus a bounded lane-enable readback. `irq` snapshots
eleven W1C banks and merges diagnostics at the owner. The block does
not initiate DMA. Serialize each receiver instance with one owner.
Keep split IRQ snapshots ordered with respect to resets.

## Integrating

1. Map the receiver and supply power, resets, the source and receiver
   clocks, and required interconnect votes. Linux selects its static
   clock vote for this revision. External clock and domain providers
   own those resources. Hold all sensor streams idle.
2. Build a `csi2::Link` and call `Input::from_link` with a register-ready
   settle count. C-PHY uses the hardware table's rounded multiplier of
   2.28 on the per-trio symbol rate. Alternatively `from_techpack`
   accepts raw fields and applies the Linux settle divisor 200000000.
   D-PHY has eight counter bits, C-PHY sixteen.
3. Construct `Config` with an optional set of independent sources.
   Call `Controller::new`, then `start` or `start_selected`. Source
   bit zero refers to `first`. Bits 1 and 2 address `additional`.
   `set_active` changes only the lane enables. Stop source traffic on
   lanes before disabling them.
4. Deliver `irq_handle().take_irq()` to `on_irq` or use `poll`.
   Retrieve accumulated raw diagnostics through `take_events` and
   correlate them with decoder status. Disable traffic, synchronize
   outstanding handlers and call `stop` before releasing resources.
   Recovery after a failed or cancelled operation requires quiet
   sources and a complete reset.

For revision 2.4.0 use `v24::Config::new(board, source)` with
`v24::Board::for_compatible` of the node's first compatible string.
`v24::dphy_settle` and `v24::cphy_settle` compute a settle count that the
sensor's settings leave at zero, from the PHY timer clock. The clock vote
needs a receiver clock above the lane rate divided by 8 (D-PHY) or 32
(C-PHY). After `start`, `trio_status` should read 0 or 8 on used trios.

## Protected sensor lanes

After obtaining platform authorization and checking the secure camera
feature, use `secure::Protected::new` with a hardware PHY index and the
bitmap of sources that require protection. Each receiver occupies one
byte in the SCM mask. The low three bits cover C-PHY and the next four
cover D-PHY. Clock lanes are excluded. Use a 64-bit SCM conduit for
PHY indices 4 and 5. A session cannot change its policy.

Call `activate` to start or change active sources. The owner protects
new lanes first. Keep affected sensors idle until both lane readback and
all old mask releases succeed. `device` exposes status and the IRQ
handle. Deliver its snapshots to the protected owner. Serialize all
requests over the same monitor and retain the CPAS and clock votes.

On a failed or cancelled transition, quiesce all sources. `held` includes
every confirmed or uncertain grant. Once any outstanding monitor call
has settled, `stop` resets the receiver before clearing those masks.
If a release fails, retry `stop`. A vanished receiver or a reset that
cannot complete requires external isolation before terminal cleanup via
`after_isolation`. Check `into_inner` for outstanding obligations.
Protection of downstream routes, memory and consumers is separate.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Lane and rate planning | T3 | Four properties and nine Kani proofs covering assignment, split clocks, tuning, counter truncation and diagnostic merging |
| Control | T2 | Nine model scenarios for ordinary and split links, per-trio bands, delays, interrupts, dropped writes, recovery and cancellation |
| Protection | T2 | Nine tests cover split and mixed-policy sources, cancellation, unavailable monitors, failed disable, retry, isolation and removal at all eight simulated SMCCC accesses |
| Revision 2.4.0 | T3 | Twelve tests against its own model: start order and power-up delays, split D-PHY without a reset, rate rows, dead reference generator, cancellation, status, `Send`, clean audits and removal at every access. Two Kani proofs and one property |
| Integration | T2 | Three tests covering `Send`, fence and sync audits and removal over 412 accesses through both PHY modes |

On x86-64 debug with `ZeroMmio` and `NopHal`, start, set-active and
stop futures use 448, 384 and 384 B. With the scripted SCM transport,
activation, stop and terminal release use 480, 440 and 232 B.
`qcom_csiphy_wasm_demo` exercises two independent receivers and a
protected source. The Criterion target compiles idle IRQ and
plan-generation cases. No benchmark numbers are available.

## Known gaps

Revision 2.4.0 has run only against its model. Its table has no reset
release for split C-PHY or for C-PHY beside D-PHY, so both are refused.
The vendor's preamble checker (BIST), CDR sweep, always-on camera
selection and lane protection through the TrustZone object interface are
not implemented, and `secure` covers 1.2.5 only.

No combined D-PHY and C-PHY mode or cross-PHY register broadcast.
Whole-camera secure setup remains external. The v1.2.5 Linux tables provide separate
programs for differential and three-phase operation. Hardware-specific
settle calibration, analogue margins, link integrity and handling of
individual diagnostic bits require physical validation. The model
checks register sequencing, timing and enabled lane configuration.
