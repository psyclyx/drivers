# halos-qcom-swr

## Scope and Linux sources

Qualcomm SoundWire managers on an LPASS AHB link. Based on
[swr-mstr-ctrl.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/soc/swr-mstr-ctrl.c),
[swr-mstr-registers.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/soc/swr-mstr-registers.h)
[swr-common.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/include/soc/swr-common.h)
and [swr-slave-registers.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/soc/swr-slave-registers.h).
Primary command layout on revisions 1.3, 1.5, 1.5.1 and 1.6, plus
the independent CPU1 layout on 1.6.

Revisions 2.0, 2.1 and 2.2 extend the same crate. Based on
`audio-kernel/soc/swr-mstr-ctrl.c`, `soc/swr-mstr-registers.h` and
`soc/swrm_registers.h` of the OnePlus SM8850 vendor modules. The data
port, frame, enumerator and FIFO word layouts are those of 1.6. Three
things changed, so a second crate would have repeated the rest.

- Interrupt, command and clock registers moved to one block per
  execution environment. `Cpu::Environment` selects environment one,
  the one LPASS gives to the application processor.
- The link starts twice, with a bus reset and a clock stop between.
- Every data port is PCM and there are up to 14 of them.

On the OnePlus 15 the four links (`rx`, `wsa2`, `va` with the transmit
path, and `bt`) all report 2.0. `Config::self_sync` is for the Bluetooth
link, which has 64 rows and no external frame synchronization.

### Bluetooth link

`lpass_bt_swr@6CA0000` (`qcom,lpass-bt-swr`) has no registers. The vendor
driver only orders two hardware votes, two pads and two clocks around this
manager, so there is no crate for it. The parts are the `BT_SWR` and
`BT_SWR_2X` clocks of [lpass-clock](../../../subsys/lpass-clock), a pad
group of [lpass-lpi](../../platform/lpass-lpi) on pads 19 and 20, and this
crate with `Config::self_sync`, one device and seven ports.
`tests/bluetooth.rs` runs the sequence of `lpass_bt_swrm_clock`:

1. Vote for the LPASS macro and digital codec hardware.
2. Select the active pads, then enable the clock and its double.
3. `start` or `resume` the link.
4. For the last user `suspend` or `stop` the link, disable the clocks,
   select the sleep pads and release the votes.
5. After an LPASS restart mark all parts `offline`, vote again, restore the
   pads and clocks and `start`. The peripheral then enumerates again.

## Layout and integration

- Enable macro, interconnect and external clocks. Supply an AHB
  window and the optional HCTL window. Choose the CPU interface,
  enumeration limit, ports and clock stop capabilities in `Config`.
  Set the controller's const capacity to the number of simultaneous
  peripheral data ports. No board or stream mapping is implicit.
- `start` performs handoff, starts the clock and enables automatic
  discovery. Use `find` or `discover` with full 48-bit peripheral IDs.
  Use `soundwire::Client` for control transactions including paged
  registers. The manager checks occupancy, response tags, the PING
  state, command faults and special command completion.
- `irq_handle` gives the interrupt worker a cloneable snapshot handle.
  Service asynchronous sources with `take_irq`, then `on_irq` on the
  owner. The owner polls command and broadcast bits, which the
  interrupt handle leaves intact. Clear device-specific and port IRQ
  status, then `acknowledge` the SCP alert. Synchronize IRQ handlers
  with power transitions. Process snapshots in order before continuing
  peripheral work. Keep the handler quiesced across `reenumerate` and
  obtain a fresh handle afterwards.
- The enumeration and each unicast number have distinct lifetimes.
  `Bus::assignment` changes after an observed removal even when the
  same number returns. An attachment indication with no newly online
  number can mean a missed unplug. In that case `on_irq` reports
  surviving numbers as both detached and attached. Retire affected
  alerts, bindings and routes. After a live path loses a peripheral,
  mute externally and `recover` before rebuilding the schedule. The
  manager rejects teardown against a replacement. If status changes
  coalesce or are lost, re-enumerate and verify peripheral identities.
- Pass all active `soundwire::Request`s to `Clock::layout`. Each
  contributes its rate once, including groups sharing a manager
  port. A fixed-clock table can specify zero votes on all groups.
  This still selects a 16-column frame while any path is active.
  Use `Layout::clock_hz` to choose the corresponding caller-supplied
  `Table` and `Layout::schedule` to fill a path slice.
  The table joins link-local routing keys to manager ports and
  channel masks. `PortTiming` supplies the protocol and transport
  settings. A `DeviceTiming` can override the peripheral parameters.
  The manager takes the earliest peripheral offset on a capture port.
  Rebind per-device overrides after each enumeration change.
- Use one-based port numbers at both ends. Add one to zero-based
  peripheral indices and to the encoded sample interval and word
  length from Linux-style tables. Absent optional fields are `None`.
  Set `Timing::full` for full data ports with a high interval byte
  and optional horizontal limits. The caller still selects transport
  offsets, packing, lanes and bit allocation.
- Explicitly planned paths can use `Clock::schedule` with their
  aggregate rate or a checked `soundwire::Schedule`. Word length
  and PCM mode are unbanked, so first disable a port when changing
  either. `configure` stages the inactive bank, prepares channels,
  switches the frame and mirrors the new configuration. Send audio
  samples through the LPASS codec macro data path.
- `disable` removes all paths. Use clock stop mode zero only with
  retaining peripherals. `prepare_clock` sets the new frame before
  suspending the link. Switch the external clock then resume or
  start as appropriate. Use `stop` before removing external power.
  In clock stop, the owner handles the external wake line and clocks.
  Deliver a manager IRQ snapshot to `on_irq` before resuming. A stopped
  clock has no valid PING. On a wake event call `wake` with each saved
  `Peripheral` and its SCP interrupt mask. It reclaims HCTL, checks
  identities, restores masks without clearing interrupts and reports
  pending alerts. For a voluntary restart with retained masks use
  `resume`.
- LPASS loss invalidates the whole enumeration. Mask and synchronize
  the hard-IRQ handler, retire the detached handle and call `offline`.
  This clears pending commands, port assignments and cached identities
  without accessing the collapsed domain. Restore clocks and call
  `start` to reclaim HCTL, reset the link and begin a new generation.
  `soundwire::Bus::generation` reports the same identity to codec clients.
  `on_irq` rejects snapshots from earlier generations even when the same
  devices return with identical numbers. Discard old work explicitly
  when replacing the controller. Mode-zero retention keeps the generation.
- Any interrupted FIFO command leaves `pending` set. An interrupted
  bank change leaves the state in transition. Mute audio, reset with
  `recover`, re-enumerate and restore peripheral and stream settings.
  Do the same after losing a device during an active stream.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Command tags, port words, frame clocks and capabilities | T1/T3 | Register vectors, four proptests and eight Kani harnesses |
| LPASS and peripheral links | T2 | Seven revisions, three command layouts, the two-pass start, unanswered broadcasts, multiple devices, page access, hotplug, cascaded IRQ, stale tags, FIFO and link faults |
| Data ports and power | T2 | Clock requests, manager and device tables, bank mirrors, shared ports, preparation, cancellation, native clock switch, retention, wake masks, identity changes and reset |
| Bluetooth link | T2 | Votes, pads, clocks and link in order, idle cycle, LPASS restart |
| Audit | T2 | Fence and sync checks, surprise removal at all 226 access boundaries in SWRM and HCTL, including restart with a queued IRQ |

45 tests. The WASI demo discovers a synthetic peripheral, enables
one path and stops the manager. Debug x86-64 futures over `ZeroMmio`
and `NopHal` use 472 bytes for start, 720 for read, 712 for write,
1144 for configure, 744 for suspend, 440 for resume, 896 for wake
and 512 for recover. Criterion
targets command and frame packing. No measurements.

## Known gaps

The virtual link models control commands, interrupts, preparation
and bank visibility. It does not simulate audio samples or physical
line timing. External resources, runtime power votes, peripheral
scheduling policy and codec configuration are caller responsibilities.
Revision 2.x: the flow control for fractional sample rates
(`0x1020`, `0x1080`, `0x1084` and the peripheral port registers) is
missing, so 44.1 kHz streams need a 48 kHz link stream. A reset that
does not finish is an error, where the vendor code carries on. The
word length table of the vendor start is not written, since the
schedule sets each port. No indirect WCD register transport for older controllers, link
grouping or hardware execution.
