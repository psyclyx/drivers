# boot-qemu

A bare-metal aarch64 harness that runs this workspace's pure drivers against
QEMU's hardware models. It is the proof that a driver written to the `halos-hw`
traits integrates into a kernel-like environment with nothing but the
caller-side implementations in `hal-baremetal`: no OS, no allocator, no
interrupts, no firmware, no external crates.

It boots on `qemu-system-aarch64 -M virt`, enumerates PCI, assigns BARs,
reads device registers through `VolatileMmio`, hands DMA memory to drivers as
`CoherentDma`, runs a list of named scenarios, prints `PASS`/`FAIL`/`SKIP` for
each over the PL011 UART and exits QEMU through semihosting with a status
code a script can check.

## Running

```
scripts/qemu-run.sh                          # build (release, features nvme,xhci,ahci) + run; exit 0 = all passed
scripts/qemu-run.sh --debug                  # debug profile
scripts/qemu-run.sh --features ""            # milestone 1 only: no driver crates involved
scripts/qemu-run.sh --features nvme,xhci,mmu # everything, with the identity-mapped MMU on
scripts/qemu-run.sh --features nvme,xhci,selftest-exception   # must exit with status 2
scripts/qemu-run.sh --no-build               # reuse the last binary
scripts/qemu-run.sh -- -d guest_errors       # pass extra arguments to QEMU
BOOT_QEMU_GDB=1 scripts/qemu-run.sh          # -s -S: wait for gdb on :1234
```

The script wraps QEMU in `timeout 60` (override with `BOOT_QEMU_TIMEOUT`) and
creates the backing images it needs in a fresh directory per run, removed
on exit, so concurrent runs never share a disk (set `BOOT_QEMU_IMG_DIR` to
keep them in a directory of your choice). Exit status: `0` every scenario passed or was skipped,
`1` a scenario failed or the guest panicked, `2` the guest took a CPU
exception, `124` timeout.

The crate is **not** a member of the root workspace (it only builds for
`aarch64-unknown-none`; the root's `cargo test --workspace` must stay a host
build), so cargo commands run from inside `harness/boot-qemu`, where
`.cargo/config.toml` selects the target and a crate-local `target/`:

```
cd harness/boot-qemu
nix-shell ../../default.nix -A shell --run 'cargo build --release --features nvme,xhci'
nix-shell ../../default.nix -A shell --run 'cargo clippy --release --features nvme,xhci -- -D warnings'
nix-shell ../../default.nix -A shell --run 'cargo fmt --check'     # root `cargo fmt --all` does not reach this crate
nix-shell ../../default.nix -A shell --run 'cargo run --release --features nvme,xhci'   # runner = scripts/qemu-run.sh
```

Features: each scenario feature (`nvme`, `xhci`, `virtio`, `concurrent`, ...)
forwards to the same feature of `harness/scenarios`, which pulls in the
driver crate and adds its scenarios; `mmu` boots with the MMU on;
`selftest-exception` deliberately faults. The default feature set is empty
so the crate builds even if a driver crate is mid-change; the run script
enables every scenario feature (its `FEATURES` line is the list).

The binary lands at `harness/boot-qemu/target/aarch64-unknown-none/release/boot-qemu`.

### The QEMU command line

```
qemu-system-aarch64 -M virt,highmem=off -cpu cortex-a57 -smp 1 -m 512M \
  -display none -nodefaults -serial stdio -monitor none -no-reboot \
  -semihosting-config enable=on,target=native \
  -kernel harness/boot-qemu/target/aarch64-unknown-none/release/boot-qemu \
  -device nvme,drive=d0,serial=deadbeef \
  -drive if=none,id=d0,file=/tmp/boot-qemu/nvme.img,format=raw \
  -device qemu-xhci,id=xhci \
  -device usb-storage,bus=xhci.0,drive=u0 \
  -drive if=none,id=u0,file=/tmp/boot-qemu/usb.img,format=raw
```

Why each piece:

* `highmem=off`: with highmem on (the default), QEMU puts the PCIe ECAM at
  `0x40_1000_0000` and a second MMIO window at `0x80_0000_0000`. Turning it off
  gives the classic 32-bit map (ECAM `0x3f00_0000`, MMIO `0x1000_0000`), which
  is simpler to hardcode and keeps every BAR below 4 GiB. The map was
  confirmed against `info mtree` of QEMU 11.1 (there is no `dtc` in the shell
  to decode the DTB).
* `-nodefaults`: otherwise QEMU adds a virtio-net NIC with an I/O BAR and an
  expansion ROM. The enumerator handles those (see below) but the output is
  easier to read without them. `-serial stdio` restores the console.
* `gic-version=3` and a second `-serial null` (both in `scripts/qemu-run.sh`):
  the `gic_timer_irq` scenario drives a GICv3 (distributor `0x0800_0000`,
  redistributors `0x080a_0000`; with `-- -M gic-version=2` it drives the
  GICv2 at `0x0801_0000` instead), and the second serial makes QEMU create
  the second PL011 at `0x0904_0000` that `pl011_loopback` uses so the
  console is never touched.
* `-semihosting-config enable=on,target=native`: makes `hlt #0xf000` with
  `SYS_EXIT` terminate QEMU with our exit code.
* `-kernel` with an ELF: QEMU's arm loader honours the ELF's load addresses
  (it only forces `0x4008_0000` for raw images), starts the primary CPU at the
  entry point in EL1 with the MMU off, and parks any other CPU in PSCI.

## Memory map

Fixed by QEMU `hw/arm/virt.c` (`base_memmap`, `highmem=off`) and by
`link.ld`:

| Address                         | What                                            |
|---------------------------------|-------------------------------------------------|
| `0x0900_0000`                   | PL011 UART (console)                             |
| `0x1000_0000`–`0x3eff_0000`     | PCIe MMIO window; BARs are allocated from here  |
| `0x3eff_0000`–`0x3f00_0000`     | PCIe I/O window (unused; I/O BARs not assigned)  |
| `0x3f00_0000`–`0x4000_0000`     | PCIe ECAM, 16 MiB = buses 0..15                  |
| `0x4000_0000`                   | RAM (512 MiB). Image start: `.text` (boot code and vector table first), `.rodata`, `.data`, `.bss` |
| after `.bss`, 4 KiB aligned     | 256 KiB stack, growing down                      |
| 2 MiB aligned after the stack   | 16 MiB DMA region (`__dma_start..__dma_end`)     |

Bus addresses equal CPU physical addresses: the `virt` machine's PCIe host
(`gpex`) has no IOMMU in this configuration, and the harness never enables
the MMU. A boot prints the concrete numbers.

## How it works

* **Boot** (`src/boot.rs`): `_start` in `global_asm!` parks secondary cores,
  enables FP/SIMD at EL1 (the compiler emits NEON for `memcpy`), installs the
  exception vector table, sets `sp`, zeroes `.bss`, calls `rust_entry`. The
  16 vectors all land in one handler that prints ESR/ELR/FAR and exits with
  status 2, so a stray access is a diagnosed failure, not a hang.
  `--features selftest-exception` adds a scenario that executes `brk #0` to
  prove this path.
* **Everything else is shared with boot-qemu-x86** in `harness/scenarios`
  (package `qemu-scenarios`, lib `scenarios`; see its README): the
  console (`console.rs`: the PL011 through `halos-pl011`'s register map and
  `io::put`), the clock (`clock/aarch64.rs`: `CNTPCT_EL0 / CNTFRQ_EL0` in
  nanoseconds feeding `hal_baremetal::BusyWaitHal` and `PollingHal`, wrapped
  by `hal.rs` to route `log!` output to the console), PCI (`bus.rs`:
  `halos-pci`'s `Controller::bring_up` over its `Ecam`, from scratch: scan,
  bus numbers, BAR and bridge-window sizing and assignment from the
  32-bit window, programming, bridge enables; then memory decoding and bus
  mastering on every endpoint), DMA (`dma.rs`: a bump allocator over the
  16 MiB region producing zeroed `CoherentDma` buffers; with the MMU off
  every access is Device-nGnRnE, so the no-op `sync_for_*` are correct, and
  `+strict-align` keeps unaligned accesses out of the image), the runner
  (`runner.rs`) and every scenario (`<driver>.rs`). `main.rs` paints the
  1 MiB stack (`stack.rs`); the runner fails a scenario that reaches its
  lowest 4 KiB and prints the high-water mark (about 280 KiB with every
  feature on).

## Scenarios

Every scenario lives in `harness/scenarios/src/<driver>.rs` (shared with
boot-qemu-x86); the rows below are the ones this machine runs.

| Scenario                 | Feature | Status | What it checks |
|--------------------------|---------|--------|----------------|
| `clock_monotonic`        |         | PASS   | `CNTFRQ_EL0` read, `Hal::sleep(2 ms)` measured on `Hal::now` lands in [2 ms, 1 s) |
| `dma_alloc`              |         | PASS   | Page and 64-byte aligned allocations, zeroed, u16/u32/u64/bytes round trips through `DmaBuffer` |
| `pci_enumerate`          |         | PASS   | Prints every function with class, capabilities and BAR assignments; requires NVMe `1b36:0010` and xHCI `1b36:000d` present and every memory BAR assigned |
| `nvme_registers`         |         | PASS   | Reads CAP/VS/CC/CSTS through `VolatileMmio`; decodes MQES, TO, DSTRD, CSS, MPSMIN/MAX; VS must be 1.x+, NVM command set advertised, CC.EN clear |
| `xhci_registers`         |         | PASS   | Reads CAPLENGTH/HCIVERSION (as one DWORD, see note), HCSPARAMS1, HCCPARAMS1, DBOFF, RTSOFF, USBSTS; version in range, HCHalted set |
| `selftest_exception`     | `selftest-exception` | PASS | `brk #0` reaches the vector table; run exits 2 |
| (all of the above)       | `mmu`   | PASS   | Same scenarios with the identity-mapped MMU on; the banner reports `MMU on` |
| `nvme_io_roundtrip`      | `nvme`  | PASS   | Full `halos-nvme` bring-up against QEMU's model, polled: enable, Identify Controller (checks `serial=deadbeef`), Set Features (queue count), AEN config + one AER, Identify Namespace 1, one polled I/O queue pair, 8 KiB write at LBA 0 / read back / byte compare, Flush, read of the next LBAs must be zero, Delete queues, Shutdown, re-enable |
| `xhci_enumerate_device`  | `xhci`  | PASS   | Full `halos-xhci` bring-up against `qemu-xhci`, polled: BIOS handoff, halt, reset, DCBAA/scratchpad/command ring/event ring/interrupter 0, run, scan root ports, (reset the port if not already enabled), Enable Slot, Address Device BSR=1, GET_DESCRIPTOR(8), EP0 max-packet fix-up if full-speed, Address Device BSR=0, GET_DESCRIPTOR(18) + configuration descriptor (checks QEMU's vendor id `0x46f4`), Disable Slot, stop + reset |
| `ahci_ncq_roundtrip`     | `ahci`  | PASS   | Full `halos-ahci` bring-up against `ich9-ahci` + `ide-hd`, polled: board lookup (`board_ahci_pcs_quirk`), BIOS/OS handoff, HBA reset, port 0 init, COMRESET + signature, IDENTIFY (checks `QEMU HARDDISK`), configure (NCQ, xfer mode), 4 NCQ writes of 8 KiB on tags 0-3 / 4 NCQ reads back / byte compare, FLUSH (data path and control path), READ DMA EXT of a far LBA range must be zero |
| `virtio_blk_roundtrip`   | `virtio` | PASS  | `halos-virtio` against `virtio-blk-pci,disable-legacy=on`, polled: vendor capabilities walked over ECAM, four structures mapped, reset, feature negotiation (`RING_PACKED` refused), `FEATURES_OK`, one 64-entry split queue with indirect tables, `virtblk_read_limits`, 8 KiB write in two segments at sector 0 / flush / read back / byte compare, a later range must be zero, `GET_ID`, device reset |
| `virtio_blk_packed_roundtrip` | `virtio` | PASS | The same against a second disk attached with `packed=on`, through a `PackedQueue` (`VIRTIO_F_RING_PACKED` negotiated) |
| `virtio_net_arp_roundtrip` | `virtio` | PASS | `halos-virtio` against `virtio-net-pci,disable-legacy=on` on user-net, polled: negotiation with `virtnet_validate`, `NetDevice::probe` (mergeable buffers, control queue), rx/tx/ctrl queues, 16 receive buffers posted, `RX_PROMISC(off)` through the control queue, ARP for 10.0.2.2 and the reply reassembled from the used buffers must name `52:55:0a:00:02:02`, config re-read, device reset |
| `arm_timer_oneshot`      | `arm-timer` | PASS | `halos-arm-timer` on this PE's `CNTV_*`/`CNTKCTL` (an `mrs`/`msr` `SysReg`): attach, `arch_timer_shutdown` + user access, a 1 ms one-shot that must not fire early and is masked by the handler, `DeltaTooLarge` past `max_delta`, the event stream on and off |
| `pl031_rtc`              | `pl031` | PASS   | `halos-pl031` on `pl031@9010000`: PrimeCell id, probe, the host's date (year sanity), an hour forward and back through `LR`, an alarm 2 s out seen in `RIS` and acknowledged |
| `pl011_loopback`         | `pl011` | PASS   | `halos-pl011` on the second UART `pl011@9040000`: id, `pl011_startup`, 115200 8N1 from 24 MHz, `CR.LBE` loopback, 64 bytes out and back error-free, drain, shutdown (SKIP without a second `-serial`) |
| `gic_timer_irq`          | `gic` (+`arm-timer`) | PASS | `halos-gic` with real interrupts, `PSTATE.I` still masked: Linux's GICv3 bring-up (or GICv2 by `PIDR2`), the virtual timer's PPI 27 raised by `halos-arm-timer` and acknowledged from `ICC_IAR1_EL1` ~1.1 ms after arming, then an SGI to self and a software-pended SPI, each EOId |
| `pci_port_services`      | `pci`   | PASS   | `halos-pci` over the ECAM with a `pcie-root-port` (slot 1) and a `pci-testdev` behind it: enumerate keeping the harness's buses and BARs and match every function and BAR it found; the root port's link, slot capabilities, slot commands through the command-completed handshake, AER root enable, ACS, MSI-X programmed through its own table; a secondary bus reset that clears the test device's BAR0, the wait for it, and reprogramming |
| `concurrent_bring_up`    | `concurrent` | PASS | nvme + ahci + virtio-blk brought up at once on `PollingQemuHal` (sleep = `hw::time::Deadline`), three pinned futures in `hw::exec::Task`s polled round-robin by a loop that also checksums; asserts all three finish, some device's milestones are split by another device's (independent of which device is fast: QEMU's NVMe and virtio-blk can finish inside their first poll), and the loop had passes to itself while a bring-up waited (see `harness/scenarios/src/concurrent.rs`) |

Milestone 1 output (QEMU 11.1.2, `cortex-a57`):

```
boot-qemu: pure drivers on QEMU virt (aarch64, EL1, MMU off)
  image 0x40000000..0x40049000  bss 0x40008000..0x40008010  stack 0x40009000..0x40049000  dma 0x40200000..0x41200000
  ecam 0x3f000000 (+0x1000000)  pcie mmio 0x10000000..0x3eff0000  uart 0x9000000
  pci: 3 function(s), mmio window used up to 0x10008000
--- pci_enumerate
  3 function(s) on the PCIe root
  00:00.0 1b36:0008 class 060000 rev 00 hdr 0
  00:01.0 1b36:0010 class 010802 rev 02 hdr 0 pcie msi-x
      msi-x: 65 entries, table in BAR0
      BAR0: mem64 0x10000000 size 0x4000
  00:02.0 1b36:000d class 0c0330 rev 01 hdr 0 pcie msi-x
      msi-x: 16 entries, table in BAR0
      BAR0: mem64 0x10004000 size 0x4000
PASS pci_enumerate (1 ms)
--- nvme_registers
  CAP  = 0x004008200f0107ff
         MQES=2047 (max queue entries 2048) CQR=1 AMS=0b0 TO=15 (7500 ms)
         DSTRD=0 (doorbell stride 4 B) NSSRS=0 CSS=0x41 MPSMIN=0 (4096 B) MPSMAX=4 (65536 B)
  VS   = 0x00010400 (NVMe 1.4.0)
PASS nvme_registers (0 ms)
--- xhci_registers
  CAPBASE    = 0x01000040
  CAPLENGTH  = 0x40
  HCIVERSION = 0x0100 (xHCI 1.00)
  HCSPARAMS1 = 0x08001040 MaxSlots=64 MaxIntrs=16 MaxPorts=8
PASS xhci_registers (0 ms)

boot-qemu: 5 passed, 0 failed, 0 skipped; dma used 4 KiB, 16379 KiB free
```

### Things learned from the models

* **xHCI capability registers are DWORD-only.** A 16-bit read of HCIVERSION
  at offset 2 returns 0 from QEMU: `xhci_cap_read` switches on the exact
  offset and has no case for 2. The spec (xHCI 1.2 §5.1) only guarantees
  DWORD access to the register file, and Linux reads `hc_capbase` as a `u32`
  and extracts both fields. A driver's register layer should do the same.
* The virt machine's generic timer runs at 62.5 MHz; `Instant` arithmetic in
  nanoseconds via a 128-bit intermediate costs nothing noticeable.
* QEMU's NVMe reports CAP.TO = 15 (7.5 s ready timeout) and MPSMAX = 4
  (64 KiB pages); a driver that only handles 4 KiB pages must set CC.MPS = 0
  explicitly rather than assume.

Milestone 2 output (`--features nvme,xhci`, same QEMU):

```
--- nvme_io_roundtrip
  config: page shift 12, admin depth 32, io depth 1024, quirks {BOGUS_NID}
  [I] nvme: controller enabled (VS 1.4.0, MQES 2047, DSTRD 0, quirks {BOGUS_NID})
  enabled in 936.544µs; state Ready, health Ok
  identify: sn 'deadbeef' mn 'QEMU NVMe Ctrl' fr '11.1.2' vid 0x1b36 mdts 7 ver 0x10400 oacs 0x12b
  io queue pairs granted: 1
  async events configured (0x100), AER outstanding: true
  namespace 1: nsze 131072 ncap 131072 blocks of 512 B (64 MiB), flbas 0x0, nlbaf 7
  io geometry: depth 64 dstrd 0 sqe shift 6 (sq 4096 B, cq 1024 B)
  io queue pair 1 created (live: true)
  wrote 16 blocks (8192 B) at LBA 0 in 630.512µs
  read back in 75.296µs
  8192 bytes compared equal
  flush ok; LBA 16..32 reads as zeros; 0 in flight
  queue pair deleted, controller shut down: state ShutDown
PASS nvme_io_roundtrip (9 ms)
--- xhci_enumerate_device
  probe: hci 0x0100 slots 64 intrs 16 ports 8 scratchpad 0 erst max 1 csz Bytes32 ac64 true page 4096 quirks Quirks(16)
  ports: 4 usb2, 4 usb3
  handoff NoLegacyCap; halted; reset in 405.904µs
  running: USBCMD 0x5 USBSTS 0x0
  port 1 (usb3) PORTSC 0x00021203 CCS=1 PED=1 PLS=U0 speed Super
  port 2 (usb3) PORTSC 0x000202a0 CCS=0 PED=0 PLS=RxDetect speed Undefined
  ...
  slot 1 enabled (slot type 0)
  device speed Super, ep0 max packet 512, route 0x0
  address device (BSR=1): slot state Default, ep0 state Running
  GET_DESCRIPTOR(device, 8): 8 bytes: [12, 01, 00, 03, 00, 00, 00, 09]
  address device (BSR=0): slot state Addressed, USB address 1
  device descriptor (18 bytes):
    USB 3.00  vendor 0x46f4 product 0x0001 device 0.00
    class 0x00/0x00/0x00  bMaxPacketSize0 9  strings mfr=1 prod=2 serial=3  configurations 1
  config descriptor (9 bytes): ConfigDescriptor { total_length: 44, num_interfaces: 1, configuration_value: 1, configuration: 6, attributes: 192, max_power: 0 }
  slot 1 disabled, controller stopped and reset (0 port change events seen); USBSTS 0x1
PASS xhci_enumerate_device (29 ms)

boot-qemu: 7 passed, 0 failed, 0 skipped; dma used 72 KiB, 16311 KiB free
```

### API feedback for the driver crates

Collected while integrating; the drivers were not modified.

`halos-nvme`

* `error::Invalid` and `prp::PrpError` implement only `Debug`, while
  `Error` implements `Display`. A caller turning `ReadWrite::write()` or
  `build_contiguous_prps()` failures into messages needs a second adapter
  (`err_dbg` in `harness/scenarios/src/nvme.rs`). Both should implement `Display` and
  `core::error::Error`.
* `build_contiguous_prps(page, addr, len, None::<&mut D>)` forces the caller
  to name a buffer type even when no list is passed. A no-list variant (as
  `prps_for_small_transfer` already is for one page) or a default `D` would
  remove the turbofish.
* `Controller::new` and `IoQueuePair::new` each take an `M: Mmio` by value.
  With `VolatileMmio: Copy` that is free; a kernel whose mapping handle is
  not `Copy` has to produce a second handle to the same BAR. Documenting
  that the pair's handle only ever touches the doorbell range would let such
  a kernel hand over a `Window`.
* Everything else was used exactly as the crate docs describe:
  `Config::for_pci`, `enable`, `identify_controller`, `set_io_queue_count`,
  `configure_async_events`, `identify_namespace`, `geometry().with_depth`,
  `create_io_queue_pair(.., None)`, `submit`/`completions`,
  `delete_io_queue_pair`, `shutdown`. `shutdown` with an AER outstanding
  works; worth one sentence in its docs.

`halos-xhci`

* **The second Address Device needs the EP0 ring's current position.** The
  wiring sequence in the crate docs reads as if the `(slot, ep0)` contexts
  from `new_device_contexts` can be reused for the BSR=0 command. They
  cannot: Address Device reloads EP0's dequeue pointer from the input
  context, and after the first control transfer that pointer must be the
  ring's current enqueue (Linux `xhci_copy_ep0_dequeue_into_input_ctx`).
  Reusing the original contexts makes the controller re-run the first TD
  and `control_transfer` fails with `Error::Protocol` from
  `Completion::Unmatched`. Either document it at `new_device_contexts` /
  `prepare_address`, or add `InputContext::prepare_address_update(&ep0_ctx,
  ring.dequeue_pointer())`.
* `Error::Protocol` for an unmatched Transfer Event carries no detail; the
  event's `trb_pointer` and the ring's dequeue (or a `Debug` log line) would
  have made the above a one-minute diagnosis.
* `TransferRing::dequeue_pointer()` returns the enqueue address (what the
  hardware's dequeue must become). Correct, but a doc sentence saying so
  would help.
* There is no `Controller::slot_type(port_id)`; callers reach through
  `port_map().protocol(port_id).map_or(0, |p| p.slot_type)`.
* `bMaxPacketSize0` is an exponent for SuperSpeed and a byte count below;
  `DeviceDescriptor::ep0_max_packet(superspeed)` handles the 18-byte case,
  but the first 8-byte read (the only one available before the fix-up) is
  raw bytes. A helper taking `&[u8; 8]` and `Speed` would centralise it.
* The `FnMut() -> Option<CommandCompletionEvent>` / `TransferEvent` event
  sources worked well with a single-threaded poll of interrupter 0
  (`Events` in `harness/scenarios/src/xhci.rs`); the harness drops port-change events
  while waiting, which a real stack would queue.

`hal-baremetal`

* `BusyWaitHal` has no log sink, so `QemuHal` wraps it to forward `log!` to
  the UART. A generic `WithLog<H, F>` adapter would be a natural additive
  module.

## Known gaps and stretch goals

* **MMU is off by default.** Everything is Device memory, which is correct
  but exercises only the coherent-DMA path. `--features mmu` (`src/mmu.rs`)
  boots with an identity map instead: a 1 GiB Device-nGnRE block for the
  device window, 2 MiB Normal write-back blocks for RAM, and the DMA region
  Normal non-cacheable (the `dma_alloc_coherent` shape), so `CoherentDma`
  stays correct. All scenarios pass either way. QEMU's TCG does not model
  caches, so what remains a stretch goal is the *streaming* shape: a
  cacheable DMA mapping with `dc civac` / `dc ivac` in a `DmaBuffer`
  wrapper's `sync_for_device` / `sync_for_cpu`, which only real hardware can
  validate.
* **No interrupts.** GIC is untouched; all drivers are polled. MSI-X presence
  is reported but never configured.
* **No I/O BARs**, no expansion ROMs, no prefetchable window (prefetchable
  BARs go into the non-prefetchable window, which is legal).
* **Single core, EL1 only.** Running with `virtualization=on` (EL2) or
  `secure=on` (EL3) would need the matching system registers; the boot code
  assumes EL1.
* The root `scripts/check.sh` does not include this crate; run
  `scripts/qemu-run.sh` and the clippy line above separately.
