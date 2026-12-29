# halos-sdhci

SD Host Controller (SDHCI), SD memory card and eMMC protocols. This
`no_std` driver supports PCI controllers and integrated Qualcomm SDCC v5
hosts. It depends on `halos-hw`, `halos-interconnect`, `halos-rpmb` and
`halos-qcom-ice`, forbids unsafe code,
and requires no allocation or locks. One
`Controller<M: Mmio, D: DmaBuffer, P = Standard>` represents each slot.
The caller supplies the MMIO, DMA memory and operating environment.

## Scope

* **Host controller** (spec 1.00 to 4.20): attach from the capabilities
  (DMA engine choice, clocks, voltages, host capabilities, request
  geometry: the pure half of `sdhci_setup_host`), software reset, init with
  v4 mode, interrupt enables, card detection, clock divider arithmetic for
  v2 / v3 / programmable clocks with presets, power, `set_ios` in Linux's
  order, the signal-voltage switch, tuning (`sdhci_execute_tuning`), the
  HS400 tuning preparation.
* **Qualcomm SDCC v5** with a power IRQ separate from the SDHCI IRQ,
  external card detect, source clock and bandwidth requests, DLL tuning,
  DDR calibration, rate changes, retained bus gating and card or core reset.
* **Advanced modes on SDCC** include SD UHS-I (S18R, CMD11, switch groups
  for speed, driver and current, CMD19) and eMMC DDR52, HS200, HS400 and
  HS400 enhanced strobe (power classes, CMD21 and DDR bus transitions).
* **Command queue** for SDCC eMMC hosts with CQHCI. Up to 31 separate
  ADMA2 transfer arrays, a direct command slot for status and cache flush,
  optional ICE task contexts, watchdog, halt, abort, discard and recovery.
* **Card power** includes cache writeback, short and long eMMC power-off
  notifications, retained sleep, SD deselection, wake and re-identification.
* **Maintenance** includes tuning on demand, erase, discard, trim and
  secure eMMC operations. Partition access includes boot reads, general
  purpose block I/O and legacy RPMB frame transport.
* **Request path**: SDMA (with boundary restarts) and ADMA2 (32-bit,
  64-bit v3 and v4 layouts, 64 KiB chunking, the zero-length and
  end-attribute quirks), manual CMD23, Auto CMD12 / Auto CMD23 / v4 auto
  select, busy (R1b) completion, the software timeout, and Linux's recovery
  (`CLOCK_BEFORE_RESET`, CMD/DAT resets, the owed CMD12,
  `RESET_AFTER_REQUEST`). PIO payload is the caller's (codecs provided).
* **Card protocol** (`card`): SD bring-up (CMD0/CMD8/ACMD41 with CCS/XPC,
  CID, RCA, CSD v1/v2/v3, select, SCR, SD Status, CMD6 switch caps, high
  speed, 4-bit bus, write protect); eMMC bring-up (CMD1 with HCS, CID, RCA,
  CSD, select, EXT_CSD, user partition, power-off notification, HS, 8/4-bit
  with the EXT_CSD comparison, HPI, cache); block reads and writes
  (CMD17/18/24/25, CMD23 or CMD12), the post-write busy wait, cache flush,
  power off.
* **Quirks**: `sdhci-pci-core.c`'s id table, subdevice and class rows and
  probe-time adjustments as data (`board_for` on a `hw::pci::PciKey`,
  `board_for_id`), every
  `SDHCI_QUIRK*`/`SDHCI_QUIRK2*` bit Linux defines.

### Linux files covered

| Linux | Here |
|-------|------|
| `drivers/mmc/host/sdhci-msm.c` (SDCC v5, integrated registers) | `msm::regs`, `Controller::power_irq_handle`, `msm/clock.rs`, `msm/dll.rs`, `msm/power.rs` |
| `drivers/mmc/host/cqhci.c`, `cqhci.h`, `cqhci-crypto-qti.c` and `core/core.c` (`mmc_cqe_recovery`) | `cqhci`, `wire::cqhci`, `halos-qcom-ice` |
| `drivers/mmc/host/sdhci.c`, `sdhci.h` | `regs`, `ctrl`, `io`, `clock`, `wire::adma`, `wire::cmd` |
| `drivers/mmc/host/sdhci-pci-core.c`, `sdhci-pci.h` (+ `sdhci-pci-gli.c`, `-o2micro.c`, `-arasan.c`, `-dwc-mshc.c` rows) | `quirks`, `Config::for_pci`, `Config::slot_info` |
| `drivers/mmc/core/core.c` (`mmc_power_up/off`, `mmc_set_*`, `mmc_select_voltage`, `mmc_set_data_timeout`, `mmc_init_erase`) | `card::ops`, `card::Card::init_erase`, `clock::data_timeout` |
| `drivers/mmc/core/host.c` (`mmc_retune`), `sd.c` and `mmc.c` (`mmc_sd_change_bus_speed`, `mmc_scale_low/high`) | `card/retune.rs`, `msm/scale.rs` |
| `drivers/mmc/core/core.c`, `quirks.h`, `block.c` (`mmc_do_erase`, `mmc_blk_part_switch`, `mmc_route_rpmb_frames`) | `card::erase`, `card::partition`, `halos-rpmb` |
| `drivers/mmc/core/sd.c`, `sd_ops.c` | `card::sd`, `wire::{cid,csd,scr,ocr}` |
| `drivers/mmc/core/mmc.c`, `mmc_ops.c` | `card::mmc`, `wire::ext_csd` |
| `drivers/mmc/core/mmc.c`, `sd.c`, `mmc_ops.c` and [Qualcomm MMC extensions](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mmc/core/mmc.c) (`_mmc_suspend`, `mmc_sleepawake`, `mmc_partial_init`, `_mmc_sd_resume`) | `card::pm` |
| `drivers/mmc/core/block.c` (`mmc_blk_rw_rq_prep`, `card_busy_detect`) | `card::io` |
| `include/linux/mmc/{mmc,sd,core,card,host}.h` | `wire`, `ios`, `quirks::HostCaps` |

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | the `hw::regs!` map `SDHCI` (names for tracing, `unordered` interrupt registers), `bitfield!` types, PCI config bits |
| `platform`, `msm` | static dispatch of power, timing, tuning, card detection and reset |
| `cqhci` | queue state, task and link allocation, issue, IRQ split, recovery and optional inline engine |
| `wire` | commands/responses, ADMA2 descriptors, CID/CSD/SCR/SD Status/CMD6 status/EXT_CSD, OCR; usable alone |
| `ctrl` | `Config` (`Timeouts`, `Retries`), `Controller::new`, `State` (`hw::staged!`), reset/init, clock, power, `set_ios`, voltage switch, tuning, card detection |
| `io` | sync `issue`; the interrupt split `IrqHandle::take_irq` (read + ack, interrupt context) / `Controller::on_irq` (apply); `poll` = both; async `request` with recovery |
| `clock` | pure clock, timeout and deadline arithmetic |
| `card` | `ops` (command helpers, polls, power), `sd`, `mmc`, `io` (block request shape, busy wait), `erase`, `partition` and tuning schedule |
| `quirks` | board table, quirk flag sets, host capability flags |

The caller owns: the `Controller` (register handle, `HostInfo`, `Ios`, the
ADMA table it lent, the one request in flight), each `card::Card` (plain
`Copy` data), a 512-byte scratch `DmaBuffer` lent to the register reads,
and all payload memory as `Segment`s. The SD bus is serial, so the slot is
one `&mut` value; the caller picks the lock or the owning task. The
interrupt context holds only an `IrqHandle` (a clone of the register
handle): `take_irq` acknowledges `INT_STATUS` with or without a request in
flight (so a card-detect interrupt never stays asserted), takes no `hal`
and cannot log; the slot's owner applies the returned `Irq` with
`on_irq`. `into_buffer` hands the ADMA table back at teardown.

### Integrating SDCC v5

1. Make the host register bank and required clocks accessible. Pass the
   mapped registers, an ADMA table, an `msm::Resources` implementation
   and `msm::Config::v5` to `Controller::new_msm`. The configuration
   supplies the actual ceiling at the card, pad voltages, allowed modes
   and width. Supply any process-specific DLL trim and supply limits.
   The driver reads the integrated v5 layout for major revision 1 with
   minor revision `0x49` or later.
2. The provider handles `Action::Rate` by returning the achieved input
   clock in Hz, at most the requested rate. DDR and HS400 tuning request
   twice the card rate. Handle bandwidth, reset and power transactions
   before returning `Ok(0)`. Restore the previous setting on failure
   or use the clock and supply recovery hooks below. The caller supplies
   slot wiring, voltage settle times and clock and interconnect votes.
   When using [Holi GCC](../../clock/qcom-cc/README.md), request
   `Block::Gcc.table_floor(apps, max_hz)?` and check the actual output
   before ungating SDCLK. `Action::Bandwidth` carries bytes per second
   from the achieved source rate and bus width. Pass it to
   `msm::bandwidth(table, bytes)` with caller-supplied threshold rows
   in `interconnect::Table<u32, 2>`. Supply the result to
   `interconnect::Path::request` on the host-to-memory and CPU-to-host
   pair, in that order. Zero releases both paths. On a partial failure,
   reconcile the transport and restore both committed votes before
   retrying. See `tests/fabric.rs` for [NoC](../../interconnect/qcom-icc/README.md)
   integration on HS400 and SDR104.
3. On a removable socket call `set_card_status` with debounced presence
   and write protection. Call `add_host`, then use `card::sd::attach`
   or `card::mmc::attach` with 512 bytes of DMA scratch. The SD path
   power cycles and retries at the original voltage on a failed CMD11.
   For MMC, `card::mmc::set_mode` can lower or raise speed on an idle
   card. Use `set_rate` on a drained slot to request a physical card rate
   in Hz. SD keeps its negotiated function. eMMC can enter HS or DDR52
   at low rates and HS200 below the HS400 ceiling. The caller chooses
   the low-rate policy. The result reports the achieved card rate.
4. A `power_irq_handle` masks an asserted power interrupt. Deliver its
   snapshot to `on_power_irq` to complete any pending transaction and
   rearm it. The owner can also poll during the built-in power sequence.
   `gate_bus` and `resume_bus` assume a retained domain. Call
   `remove_host` before unmapping a live device.

### SM8850 SD slot

`msm::Config::sm8850_sd` is the OnePlus 15's `sdhci@8804000`. It is a row
of this host because the controller is still SDCC v5. What differs:

| | Here |
|---|---|
| Trim | `DllConfig::SM8850_SD` from `qcom,dll-hsr-list`. Only the low half of the first word is a setting, merged into the hardware's value (`msm_init_cm_dll`) |
| Revision `0x71` and later | the low byte of `DLL_CONFIG_3` follows the source clock with a step at 150 MHz, after `DLL_USR_CTL` is put back to its reset value (`msm::band`) |
| Feedback clock | `external_feedback` selects the clock returned by the board's level shifter (`qcom,external-fb-clk`, `sdhci_enable_ext_fb_clk`) |
| Ceiling | 202 MHz, four data lines, UHS-I on a switchable rail. No eMMC, command queue or inline engine in this slot |

The list's `DLL_CONFIG_2` word is zero and the vendor driver never writes
it, so neither does this one. The row is model-only: it has not run on the
phone, and the core's revision is only known once it is read there.

### SDCC runtime clocks

Drain ADMA and any queue before gating. `gate_bus` stops SDCLK and
requests zero bandwidth. After success the caller can disable input
clocks. Retain the host registers, VDD and card state. Restore register
access before `resume_bus`. Linux
[delays clock gating](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mmc/host/sdhci-msm.c#L4752-L4818)
and [restores the host clocks on wake](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mmc/host/sdhci-msm.c#L3663-L3700).
The caller owns scheduling, latency and CPU QoS policy.

The driver blocks command issue and DMA preparation while the clock is
stopped or unstable. On wake, the provider returns the achieved rate.
The host restores bandwidth, SDCLK and the selected DLL tap or DDR
calibration. HS400 also requires a
[FIFO clock pulse](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mmc/host/sdhci-msm.c#L1090-L1118).
An interrupted pulse retains its deadline and a repeated `resume_bus`
completes that same pulse. Check `platform().clock_ready()` before
using a programmed rate as evidence of successful restoration.

For asynchronous GCC and NoC votes implement `Resources::recover_clock`.
It must reconcile any interrupted provider request and restore the
last committed demand. Return true from `needs_clock_recovery` on
partial errors. A dropped vote always requires reconciliation.
While `platform().clock_pending()` is true, retain provider handles,
ADMA mappings and clock access. Retry the intended clock operation or
call `recover_clock(hal)` before a reset, power-off or removal. A failed
repair keeps the old request pending. After a provider repair the
clock path stays closed until setup succeeds.

`tests/fabric.rs` keeps an independent AHB vote while the provider
gates APPS during bandwidth withdrawal. It checks a lost RPM reply
after that gate change, cancellation during a GCC ramp, an interrupted
repair and an interrupted final release. `tests/msm.rs` verifies
blocked requests, resume retries and a cancelled FIFO pulse.

### Card removal

Deliver split IRQ snapshots in order and drain them before issuing a new
request. In polling mode give `poll` sole ownership of `INT_STATUS`.
SDCC uses debounced external presence. Native slots use the latched
removal edge even if the new card is already present at dispatch.
`take_card_event` consumes the notification only.

As in Linux [sdhci_card_event](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mmc/host/sdhci.c#L2792-L2818),
an ejection fails the pending request with `Fault::NoCard`. Deliver the
captured IRQ or poll to collect that failure even if no new IRQ arrives.
Keep DMA mapped through `reset_for(CardRemoved)`. The async `request`
path performs this reset itself. A powered socket stays blocked after
reinsertion (`Fault::CardChanged`). Discard the old card record, settle
any pending power acknowledgement, follow
[mmc_sd_detect](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/mmc/core/sd.c#L1289-L1322)
with `card::ops::power_off`, then attach afresh. When `needs_power_reset`
is set, use `reset_core` before re-identification.

### SDCC supplies and power IRQ recovery

For paired regulators, use `msm::supplies::Supplies` with two
[regulator demand](../../../subsys/regulator/README.md) consumers in
VDD, VDD_IO order. The driver records both contributions in a
`regulator::demand::Group`. `Profile` describes the card rail, the low and high
signalling levels and any idle votes retained at bus off. The caller
sets voltage windows, loads and permitted OCR bits. Use `new` for
withdrawn votes or `adopt` after matching firmware state to the provider.
Match fixed I/O pads with the same exact demand in both positions.

Pass `Action::Power` to `Supplies::apply`. Like `sdhci_msm_setup_vreg`,
both bus transitions visit the card supply first. CMD11 changes VDD_IO
alone. Propagate `Fault::Supply` and implement `Resources::recover_power`
to drain the transport, restore interrupted controllers, then call
`Supplies::rollback`. SDCC acknowledges failure only after the previous
pair is restored. A rejected low-voltage vote can then fall back to SD
identification at high voltage.

The power line can deassert after W1C, before regulator settling and
the final PWRCTL acknowledgement. If `platform().power_pending()` is
true after cancellation or a failed repair, call `retry_power` before
commands or reset. This retries the original handshake, including
provider recovery. If the card left, the driver rejects an old BUS_ON or
live voltage request even after reinsertion. Otherwise restart the
enclosing operation as appropriate. After an interrupted BUS_OFF,
finish `card::ops::power_off` before trying to power up again.
After a rejected bus transition or a timeout waiting for a bus or
I/O voltage request, `needs_power_reset()` requires `reset_core` and
fresh identification. The POWER_CONTROL or HOST_CONTROL2 setting may
already differ from the live rails. SDCC rejects a late request and
blocks SDCLK restart until reset. A vanished register
bank still permits `remove_host` to release external supplies.

[tests/supplies.rs](tests/supplies.rs) exercises two
[RPM regulators](../../power/qcom-rpm-regulator/README.md), TLMM SD
pads and a debounced card-detect line, including hot removal. Select
the pin states and event polarity outside the driver. Apply the same
debounce procedure to a write-protect line where available.

### Card power

After draining all commands and writes, call `Controller::suspend_card`
on the selected card and keep its record. With an active queue use
`Queue::suspend_card`. It rejects outstanding tasks or pending key
changes, stops the queue and releases ICE before card suspend.

| `card::pm::Mode` | Effect |
|---|---|
| `Sleep` | Retain the host domain and VDD. Fixed eMMC with a valid sleep timeout only. Save volatile EXT_CSD fields, deselect, send CMD5 and gate SDCLK. |
| `SleepOrCycle` | Same, with explicit permission to fully cycle VDD and re-identify on a failed retained wake or lost settings. |
| `Cycle` | Remove power. Send a short notification if enabled. |
| `Shutdown` | Remove power. Send a long notification if enabled. |

All four flush an enabled eMMC cache. As in mainline, a notification is
terminal. Without a notification, deselect SD or MMC and send CMD5 to
capable eMMC. The host waits for DAT0 without sending CMD13 after a
notification or while asleep. A lost reply to either transition is
ambiguous. The driver never retries these commands.

Restore the host clocks, pins and interrupts before `resume_card`. A
retained wake uses CMD5 and CMD7 at identification speed, restores the
bus clock, refreshes high-speed timing and checks six EXT_CSD settings.
A cold attach checks CID immediately after CMD2 and verifies capacity.
Reapply rate limits after a full attach. Restart CQHCI with `start`
and provision managed slots again. `card_power` reports an interrupted
transition and further commands are blocked. Resolve any uncertain
writeback and keep DMA mapped until `discard_suspended` resets the
controller and releases power. Discard that card record. Hot-unplug
still requires external DMA isolation.

### Maintenance

`Controller::retune_needed` combines RETUNE interrupts, CRC-class failures
and a software deadline for tuning mode 1. The owner can also latch a
request directly. Service `retune_if_needed` between requests using the
identification scratch buffer. HS400 re-enters HS200 for CMD21. Enhanced
strobe restores the DDR calibration without a sweep. Failed tuning stays
pending. Reset and re-identify after an interrupted timing transition.

`card::erase::Plan` validates both ends of a range of 512-byte sectors.
Ordinary erase shrinks it to complete internal groups. Secure erase
requires alignment. Negotiated discard, trim and two-phase secure trim
cover the exact range. The plan splits by busy time using SSR, CSD or
EXT_CSD limits. A long operation can switch from R1b to CMD13 polling.
At identification the driver requests volatile high-capacity erase
groups where supported and falls back after SWITCH_ERROR. Check
`Progress` for any uncertain CMD38 after an error. Discard semantics
depend on the device and there is no physical-erasure attestation.

`card::partition::transfer` switches only the access bits of PART_CONFIG
and returns to user mode. Boot areas are read-only. Provisioned GP areas
can also be written. `card::partition::route` carries legacy RPMB requests
with CMD23 and CMD18/CMD25, including the reliable flag and result read
on writes. Provide separate caller-owned frame arrays and one DMA scratch
allocation large enough for the larger array. The caller supplies fresh
nonces and signed writes. Authenticate all responses using
[`rpmb::Plan::verify`](../../../spec/rpmb/README.md) before use. No
ambiguous write is retried. After cancellation or failed restoration
`partition_pending` blocks ordinary user I/O until re-identification.
Users of raw commands must provide the same exclusion. Keep all affected
buffers mapped until DMA is quiescent.

### Optional eMMC queue and inline engine

SDCC cores with minor revision at least `0x6b` use the shifted CQ vendor
registers. Enable `HostCaps::CQE` only with this mapping and an ADMA host.
After MMC attach give `cqhci::Queue::new` the idle controller and card,
the mapped queue starting at CQVER, an allocation aligned to 1024 bytes of
size `Layout::new(dma64, use_ice, per_tag).bytes()`, and optional
`qcom_ice::Engine`. Provide separate mappings for the queue and the
engine. The integrated SDCC format has 16-byte links and transfer entries
for 64-bit DMA. `per_tag` counts descriptors **after** splitting.

`start` discovers host capabilities and switches the card into queue mode.
The caller owns ICE clocks and the secure key manager, including any
wrapped-key service. `Action::Ice(Some(profile))` restores slots and
`Action::Ice(None)` revokes them. A task supplies a slot, data unit size
and starting data unit number. Match the programmed slot size, keep the
slot leased through completion and fit the entire range into the queue's
32-bit DUN. The host retains only binding metadata.

Use `Queue::update_ice` for explicit provisioning after startup. The
[hardware key manager](../../security/qcom-hwkm) takes the profile
from this queue. A first update or `invalidate_ice` switches the queue
to managed checks with an empty slot table. Only acknowledged slot and
data-unit pairs may be submitted. Updates require a drained queue.
After a failed or cancelled change, recover the provider and explicitly
install or evict `ice_pending` before further encrypted transfers.
A retained halt preserves managed bindings. A reset, queue recovery or
full restart requires reprovisioning. Hardware eviction remains the
owner's responsibility.

Use `issue`, `flush` or `status` and the queue's own `irq_handle` with
`on_irq`, or `poll` / `wait` with an exclusive interrupt consumer.
Keep payload memory mapped and synchronised. Retire each completed bit
once. Any error with active tags requires `recover` before reuse. It
halts the engine, issues CMD12 and CMD48, clears tasks, restores slots
and returns the failed mask. If recovery fails, the tags stay owned.
`reset_core` is the power-cycle fallback and requires a fresh MMC attach.
On surprise removal isolate DMA externally before reclaiming memory.
Once drained, `set_rate`, `retune_if_needed`, `erase`, `transfer_partition`
and `route_rpmb` temporarily release command queue mode and restore it
afterwards, retaining ICE leases throughout. Incomplete transitions
leave the queue in recovery. Stop or reset it before resuming I/O.
With no active tags `stop` switches back to ordinary commands and
`into_parts` returns the resources. The model example
`model/examples/sdhci_msm_wasm_demo.rs` exercises both slot types.

## Verification

Tiers per `ARCHITECTURE.md`. T0 (forbid unsafe, pedantic clippy clean,
wasm32 and `x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::cid` (`unstuff_bits`, CID) | T3 | proptest stuff/unstuff; Kani `unstuff_stuff_roundtrip` (every field position) |
| `wire::csd` | T3 | proptest v1/v2/MMC against an independent packer; Kani `csd_decoders_total` |
| `wire::cmd` (command register, 136-bit unshift, R1) | T3 | proptest; Kani `response_136_roundtrip`, `command_and_block_size_encoding`, `card_busy_decision` |
| `wire::adma` | T3 | proptest table vs a model; Kani `adma_desc_roundtrip` (3 layouts), `adma_descs_for` |
| `wire::scr` (SCR, SD Status, CMD6) | T3 | proptest validity, AU table, switch indexing; Kani `switch_arguments`, `switch_status_in_bounds` |
| `wire::ext_csd` | T1 | decode total over random 512-byte images (proptest), unit test against a 5.1 sample; `switch_arg` in Kani `switch_arguments` |
| `wire::ocr` | T3 | proptest; Kani `select_voltage`, `vdd_mapping` |
| `clock` | T3 | unit tests, proptest; Kani `calc_clk_v2_never_overclocks`, `calc_clk_v3_never_overclocks` (card clocks >= 10 MHz), `calc_timeout_covers_target`, `data_timeout_bounds` |
| `card::io::rw_shape`, `card::ops` pure parts | T3 | proptest vs a model; Kani `rw_shape_properties` |
| `quirks` | T1 | table lookups, class and subdevice rows, revision fixups, the vendor-interface abort (unit tests) |
| `regs` (`hw::regs!` map) | T1 | unit test: names, the `RESPONSE` array, `unordered` interrupt registers |
| `msm` arithmetic and `wire::cqhci` | T3 | all 65,536 phase masks against an independent reference, eight property and exhaustive tests in `prop_msm`, Kani `sdcc_byte_rate`, `msm_phase`, `msm_dll`, `sdhci_supply`, `cqhci_layout` and `cqhci_task` |
| `msm`, `cqhci` and advanced card modes | T2 | 22 SDCC scenarios, two clock and bandwidth integrations, one mapped queue run, 6 rate and retuning scenarios, 4 SDCC audits and 18 CQHCI tests, including DMA round trips and removal sweeps. `sdhci_msm_wasm_demo` runs under wasmtime |
| `msm::supplies` and PWRCTL | T2/T3 | 16 supply tests cover rail order, CMD11, settling, rollback, cancellation and retry. Kani checks I/O versus OCR selection and both acknowledgement domains. |
| `card::pm` | T2/T3 | Ten tests in `power.rs`, including cancellation, media change, lost retention, R1 DAT0 polling and both HS400 modes. Kani checks CMD5 arguments and sleep timeout rounding. |
| `card::erase`, `card::partition` and retuning | T2/T3 | 11 erase and 7 partition tests including failed restoration and cancellation. Seven Kani proofs cover range, timing, command fields and clock transitions |
| `ctrl`, `io`, `card` | T2 | 57 scenario tests against `halos-sdhci-model` (below), including the `probe` fence and sync audits and a surprise removal at every register access of SD and eMMC bring-up; Miri clean on the 37 unit and 15 bring-up tests (the fault and I/O suites exceed a 15-minute Miri budget; no UB seen in the part that ran) |
| whole stack | T2+ | `sdhci_wasm_demo` under wasmtime; QEMU `sdhci-pci` + `sd-card` on bare-metal x86_64 (`boot-qemu-x86`, `sdhci_sd_roundtrip`) |

Scenario tests (`tests/`): `bringup` 18 (the JMicron revision-0 ADMA check resolved at attach, control futures `Send` with their sizes, attach writes nothing, RESET_ALL
before interrupt enables, SDHC HS 4-bit with the identification clock at
<= 400 kHz, v1.x SDSC byte addressed at default speed, QEMU's v2 caps, v4
mode with 64-bit v4 ADMA, eMMC HS 8-bit with cache/HPI/power-off
notification, 8-bit fallback to 4 when the slot wires 4 lines, boot
partition switched back to user, byte-addressed eMMC, SD attach failing on
eMMC then MMC attach, write protect, power cycle and re-attach); `io` 14
(Auto CMD23 round trips, ADMA scatter order, SDMA boundary restarts, CMD12
for a v1 card, eMMC round trip, the sync `issue`/`poll` path by hand, the
interrupt line, rejection before the bus, `card_busy_detect` polling,
stuck programming, the interrupt handle acknowledging a card-detect interrupt with no request in flight, a removal racing a manual or automatic CMD23, driving a request beside the controller, and reporting a vanished controller); `faults` 15 (CMD CRC retried, persistent CMD timeout,
data CRC with CMD+DAT reset and recovery, the owed CMD12 after a data
timeout, ADMA error status, lost interrupt → software timeout → recovery,
hung reset, unstable clock, no card, removal mid-request with the card
event, vanished controller before and after attach, CMD6 switch error,
eMMC without HS, op-cond never ready); `audit` 10 (below); `prop` 13. Unit
tests: 38. Model: 2.

### Audits and surprise removal (cohesion pass 4, phase 4)

`tests/audit.rs` runs `probe::audit::fences` and `probe::audit::sync`
against the `SDHCI` map over host bring-up, SD attach and ADMA2 and SDMA
round trips (and a manual-CMD23 ADMA round trip), and wraps the register
block in `probe::Faulty` with `probe::fault::Removal::after(k)` for
every `k` over `add_host` + card attach + one block read, SD (about 430
accesses) and eMMC; each run must end in `Error::Gone`, or `Ok` only when
no read was answered by the vanished device, within 600 s of virtual time
(`sim::Sim::run_within`) under Linux's own bounds. What they found, each
fixed with a regression test in the same file:

* **Unfenced ADMA table** (fences). The descriptor table (and the
  caller's payload) was published by a `Fence::DmaWrite` just before
  `COMMAND`, but `TIMEOUT_CONTROL`, `HOST_CONTROL`, `ADMA_ADDRESS` and the
  block registers were written after the table with no fence between.
  Linux's `writel()` carries the barrier on each of those stores. Now
  `issue` writes the table before any register access and fences once,
  then programs the registers.
* **Stale ADMA table with a manual CMD23** (found while fixing the
  above). With Auto CMD23 unavailable (`ACMD23_BROKEN`, or a v2 host) the
  main command was sent after CMD23 through a path that set
  `ADMA_ADDRESS` but never wrote the table, so the controller walked
  whatever the previous request had left (Linux's `sdhci_send_command()`
  for the main command runs `sdhci_prepare_data()`, which builds it).
  Fixed by the same change; `manual_cmd23_with_adma_builds_the_table`.
* **Voltage switch on a vanished controller** (removal) returned
  `Device(VoltageSwitchFailed)`: its `HOST_CONTROL2` read-back was all
  ones. Now `Gone`.
* **All-ones response decoded as card data** (removal). A controller
  vanishing between a command's interrupt and the response read completed
  the command `Ok` with all-ones response words, which SD attach decoded
  as a CSD (`BadRegister(Csd)`). A response word of all ones now makes the
  completion check `INT_STATUS`; all ones there is `Gone` (Linux
  `sdhci_irq()`'s `intmask == 0xffffffff`). No cost on the normal path.
* **Extra MMIO read per data completion** (removal). `on_irq` read
  `COMMAND` on every data interrupt; Linux reads it only on a CRC error
  (`sdhci_data_irq()`'s `&&`). Now lazy.
* `resend_main` (the command after a manual CMD23) now checks
  `PRESENT_STATE` for all ones like `send_command` does.

The ACMD41/CMD1, CMD13 and DAT0 polls already returned `Gone` (each
command's `take_irq` sees `INT_STATUS` all ones). They now run under
`hw::wait::Paced` (CMD13/DAT0 with `Bound::backoff`, 32 µs doubling to
32 ms as `__mmc_poll_for_busy`), so each reports one `Event::Waited`
(`bringup.rs` `op_cond_poll_reports_a_wait_event`); they were hand-written
loops that reported none.

`tests/mapped.rs` runs the 32-bit integrated controller with all backing
memory above 4 GiB. An SMMU v500 translates the ADMA and CQHCI tables,
the EXT_CSD scratch area and multi-page payloads. The scenario reads
a boot partition, verifies restoration of the user area and boot bits,
then submits a queued write, flush and read before teardown.

`tests/msm_audit.rs` and `tests/cqhci.rs` check DMA sync and fence
ordering and remove the device at each access. The SDR104 run spans
2,728 accesses, the HS400 run 2,646 and the CQHCI run with ICE and error
recovery 1,723. An all-ones queue completion mask is legal and checked
against a live status register.

* `scripts/kani.sh -p halos-sdhci` covers 33 harnesses.
* T4 (register-trace equivalence with Linux) is not claimed; the scenario
  tests assert Linux's ordering where it matters (reset before enables,
  identification clock first, `ARGUMENT2` carrying the Auto CMD23 count).

### The model (`halos-sdhci-model`)

A byte-lane register file (narrow writes touch only their lanes, so
`COMMAND`'s write fires the command and the W1C status is per lane), the
inhibit bits until the next tick, SDMA with boundary pauses, an ADMA2
walker (decoding descriptors with this crate's `wire::adma`), Auto
CMD12/23, status-enable gating and the interrupt line, bus-width agreement
between host, card and slot wiring. Cards: SDSC v1, SDHC, eMMC with their
command state machines and register images packed by the model's own bit
writer and CRC7. Faults: `inject` (CMD timeout/CRC, data timeout/CRC, ADMA
error, lost interrupt), hung reset, unstable clock, card removal/insertion,
`vanish`.

The [integrated model](model/README.md) adds external clock, power, PHY,
CQHCI and inline-engine checks around this same slot and card model.

## Performance

Numbers predate cohesion pass 4 (not re-run; the data path since gained
nothing but the lazy `COMMAND` read, which removes an MMIO access).
`cargo bench -p halos-sdhci --bench datapath` (criterion, `NopHal` over an
`ArrayMmio` with `INT_STATUS` write-1-to-clear, `HostDma`; x86_64, release):

| Benchmark | Time |
|-----------|------|
| `rw_request` (build a block request: opcode, address unit, CMD23 decision, data timeout) | 2.7 ns |
| `issue_poll/read_8` (8-sector ADMA2 read: issue with table, registers, fence, `COMMAND`; then `poll` acks, reads the response, completes) | 68 ns |
| `issue_poll/read_128_sg16` (64 KiB over 16 segments) | 154 ns |
| `adma_build/64` (64 descriptors, 64-bit v3 layout) | 405 ns (6.3 ns/descriptor) |

## Integrating

See the crate docs' "Wiring it into a kernel" for the sequence. In short:
`Config::for_pci(PciKey::read_from(&pci))`, enable bus mastering,
`Controller::new(regs, Some(adma_table), cfg)`, `add_host`, then `card::sd::attach` (falling back
to `card::mmc::attach`) with a 512-byte scratch buffer. The data path is
`card::io::rw_request` + `Controller::issue` from the submitter and
`IrqHandle::take_irq` in the interrupt handler and `Controller::on_irq`
in the slot's owner (or `Controller::poll` from a poll loop), with
`card::io::busy_detect` after writes; `card::io::read`/`write` do all of it
on the control path. `harness/scenarios/src/sdhci.rs` is a
complete polled integration.

## Known gaps

* UHS-I and advanced eMMC mode negotiation are currently enabled on
  SDCC. Standard PCI attach retains its high-speed limit. The integrated
  driver targets 1.8 V signalling for high-speed modes. Runtime register
  loss requires reinitialization. Older split-bank
  SDCC layouts, 1.2 V pads, autonomous retuning, the 12-byte CQ transfer
  quirk and secure key management are outside its scope.
* SM8850: a level shifter without an external feedback clock caps the card
  at 37.5 MHz in the vendor driver. That limit is not implemented, since
  the phone has the feedback clock. Registers lost when the CX rail
  collapses need `add_host` again.
* No SDIO, SDUC operation, UHS-II, partition provisioning, boot writes,
  RPMB authentication keys, advanced RPMB or autonomous task scheduling. CQHCI currently supports SDCC eMMC only.
* PIO data transfers are the caller's; the request state machine is DMA
  only (`Unsupported::NoDma` without an engine).
* Linux's per-vendor host ops (`sdhci-pci-gli.c` PLL programming,
  O2Micro, Intel DSM calls, AMD's reset wait beyond what `quirks` encodes)
  are mostly table data here, not the vendor register sequences.
* T4 not claimed; QEMU coverage is an SDSC card on a v2.00 controller
  (QEMU's `sdhci-pci` default); the v3/v4, SDHC and eMMC paths are covered
  by the model only. `boot-qemu` (aarch64) has no SDHCI scenario.

## Shape (cohesion pass 4)

* `Controller<M: Mmio, D: DmaBuffer, P = Standard>`; every method asks only for what it
  uses: `issue`/`on_irq`/`poll` take `Clock + Barrier`, the waits
  `Sleep + Diag`, anything that runs a request `Hal` (`Sleep + Barrier +
  Diag`).
* `IrqHandle<M>` (`Controller::irq_handle`, `M: Clone`) with `take_irq`
  for interrupt context; `Controller::on_irq` applies the `Irq`. Card
  detect is `Irq::card_changed`; over-current, re-tune and unexpected bits
  are `Irq` methods, not log lines.
* Errors are `hw::Error` over an `hw::errors!` vocabulary: what the
  controller or card reported is `Error::Device(Fault::..)`
  (`NoCard`, `Command`, `Data`, `CardStatus`, ...); a departed controller
  is `Error::Gone`.
* `Timeouts` fields are `hw::Bound`s (limit + poll) or fixed `Duration`s;
  retry counts and loop bounds are `Config.retries: Retries`
  (`MMC_CMD_RETRIES`, `MAX_TUNING_LOOP`, `sdhci_irq`'s 16 rounds).
* `State` (`New`/`Up`/`Removed`/`Gone`) is `hw::staged!`; transitions are
  `hw::lifecycle` events. Waits are `hw::wait::{until, bit}` with `Wait`
  labels; results Linux ignores go through `hw::ignore`.
* Quirks are never changed after attach: the JMicron revision-0 ADMA check
  (`jmicron_probe_slot`, which needs the vendor version register) is
  resolved in `Controller::new` into `HostInfo::use_adma` from
  `Config.pci.revision`.
* `Config::for_pci(PciKey) -> Option<Config>`: `None` both when no row
  binds and for a vendor-specific programming interface (Linux returns
  `-ENODEV` for both).
* Control-future sizes (`size_of_val`, x86_64 debug, from
  `tests/bringup.rs`) are 416 B for `add_host`, 1,872 B for
  `card::sd::attach`, 2,432 B for `card::mmc::attach` and 1,352 B for
  `card::io::write`. With the SDCC callback, host add and the two card
  attaches use 664, 2,272 and 2,792 B. SDCC rate change, retune and erase
  use 1,848, 1,808 and 1,664 B. CQHCI `start`, `recover` and
  `wait` use 1,504, 1,216 and 264 B. Queued rate, retune, erase,
  partition and RPMB futures use 1,920, 1,864, 1,720, 1,896 and 2,048 B.
  SDCC suspend and resume use 1,448 and 2,880 B, with the CQHCI
  versions at 1,504 and 2,920 B. SDCC `retry_power` uses 464 B.
  With two RPM regulator controllers, the supply apply and rollback
  futures in `tests/supplies.rs` use 1,736 and 1,632 B.
  The fixtures check `Send` with
  `PresetMmio`, `HostDma`, `NopHal` and a synchronous callback.
