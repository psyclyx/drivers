# halos-lpass-lpi

## Scope and Linux sources

LPASS Low Power Island pinmux, GPIO and drive slew controls.
The register layout and glitch-free GPIO handoff follow
[upstream pinctrl-lpass-lpi.c](https://github.com/torvalds/linux/tree/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/pinctrl/qcom/pinctrl-lpass-lpi.c)
and [its header](https://github.com/torvalds/linux/tree/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/pinctrl/qcom/pinctrl-lpass-lpi.h).
The optional separate slew mapping and audio-service restart timing
follow [the Qualcomm pinctrl-lpi driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/soc/pinctrl-lpi.c).

## Layout and integration

- `regs` defines 32 pad slots of 4 KiB, and a separate optional
  4 KiB slew window. Each logical descriptor names a physical slot,
  a mask of supported selectors, and a two-bit slew location.
  Use `Local` for a field in the pad control word or `Auxiliary` for
  a shared or dedicated dword in the second mapping. Normalize that
  mapping to start at the first slew register. Omit unused fields.
- `wire` encodes bias, bus keeper, drive from 2 to 16 mA, direction,
  selector and rate. The caller supplies the SoC's mux capabilities
  and electrical settings. GPIO is selector zero.
- `ctrl` owns the mappings and verifies each group before the first
  write. A failed device operation can leave a group partially
  applied. Save owned pins before a live change. `restore` keeps
  neighboring slew fields and unrelated register bits intact.
- Hold the LPASS power and clock vote before `start`. Output data is
  written and its latch checked before enabling the driver. Mux handoff to an already driven
  GPIO preloads the sampled level. The GPIO interface reads bit 0
  of the value register and drives bit 1. Output enable is bit 9
  in the control word.
- On DSP shutdown call `offline` before removing the vote. Bring
  the hardware votes back first, then call `resume` with snapshots
  saved before shutdown. A cancelled resume can be retried after
  another `offline`. On normal `stop`, supply the original firmware
  snapshots or an empty slice to leave the configured state.

## SM8850

The island of SM8850 (`lpi_pinctrl@07760000` in the OnePlus 15
devicetree) is a table for the existing programming model, so there is
no new code. It has 23 pads in slots 0 through 22. Every slew field is
in the control word of its pad at bit 11, `Slew::Local(11)`, and no
auxiliary window exists. The vendor driver differs from the Holi one
only in runtime power management of the two hardware votes.
`tests/canoe.rs` holds the table and the groups the board uses.

| Pads | Signals | Selector |
| --- | --- | --- |
| 0, 1, 2, 14 | Capture SoundWire clock and three data lanes | 1 |
| 3, 4, 5 | Receive SoundWire clock and two data lanes | 1 |
| 15, 16 | Second speaker SoundWire, for the haptics | 2 |
| 19, 20 | Bluetooth SoundWire | 3 |
| 19, 20 | SLIMbus, not used by the board | 2 |

Selectors up to 3 exist on some pads and 5 only on pad 13, a debug
clock. The capture link wakes through a dedicated chip bit instead of a
TLMM pin (`qcom,chip-wakeup-reg`), which the caller supplies as the
checked gate provider. The board disables all digital microphone
groups and has no LPI speaker amplifier.

## Codec pin groups

The [codec pinctrl driver](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/msm-cdc-pinctrl.c)
manages active, sleep and optional alternative states. Its
[VA path](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/va-macro.c#L625)
arms local wake before sleeping and clears it after activation.
The [RX path](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/rx-macro.c#L4247)
and shared [DMIC pairs](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/holi.c#L4678)
keep those gates off.

1. Bind a `codec::Group` per independently assigned set of pads
   and wake pins. Supply complete `Profiles` over identical logical
   pads. Validate wake support and save the incoming gates with
   `|pin| tlmm.wake_enabled(pin)` using [qcom-tlmm](../qcom-tlmm).
   For updates pass `|pin, on| tlmm.wake_checked(pin, on)` or a
   checked provider for dedicated chip wake bits. Serialize access
   to both controllers. Keep the parent interrupt under host control.
2. Set `Wake::Sleep` for a wake-capable link or `Wake::Disabled` where
   the gates must stay off. `sync` immediately after binding applies
   the wake policy without selecting sleep or changing LPI pins.
   The caller assigns each client a distinct slot from 0 through 31.
3. Vote `Mode::Active` before starting the link clocks. Use
   `Mode::Alternate` for a separate active configuration. Identical
   votes share the group. An incompatible vote fails before any
   register writes. Quiesce the link and release its clocks before
   the final `Mode::Sleep` vote.
4. An interrupted transition keeps the last committed users and marks
   the group uncertain. Keep the clients muted and retry `sync` to
   restore the confirmed pins, including retained slew settings and
   latent output levels. On DSP loss mark every group `offline` and
   follow the controller restart sequence. Use `sync` after resume
   before using the pins again. Do not replay another owner's snapshots.
5. After the last client releases its vote, call `release` to restore
   the initial pins and wake bits. Retain the group until it succeeds.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Drive strength, selector, slew and control fields | T1/T3 | Two property tests and five Kani harnesses |
| Pin programming | T2 | Simulated levels, glitch checks, local and shared slew, blocked writes, invalid groups, restart and state restoration |
| Codec groups | T2 | Shared clients, alternate profiles, gate ordering, lost updates, partial transitions, LPASS restart and restoration |
| SM8850 table | T2 | Control words of all four board groups, refused selectors |
| MMIO | T2 | Fence and sync audits, removal over all 67 pad and 147 combined pad and TLMM accesses |

20 tests passed natively and the 18 of Holi under Miri with four property cases.
The x86-64 debug `Send` resume future is 144 bytes.
The WASI demo restores a pad after power loss. Criterion covers the
GPIO data path. No benchmark measurements.

## Known gaps

No silicon execution. The model covers digital register behavior and
does not simulate edge slopes, pin leakage or electrical loading.
LPASS rail control, clock voting, parent DSP notifications and SoC
mux tables belong to the integrator. No GPIO IRQ block is exposed by
the emulated register set.
