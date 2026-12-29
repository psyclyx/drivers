# boot-qemu-x86

A bare-metal x86_64 harness that runs this workspace's pure drivers against
QEMU's hardware models on the `q35` machine. It is the x86 twin of
`harness/boot-qemu` (aarch64 `virt`): no OS, no allocator, no interrupts, no
external crates, only the caller-side implementations in `hal-baremetal`,
including the new `X86PortIo` for the port space the PC platform devices
live in.

It boots as a Multiboot image, switches to long mode on an identity map,
programs the Q35 `PCIEXBAR`, enumerates PCI through the ECAM with
`halos-pci` (and cross-checks against `0xCF8`/`0xCFC`), assigns BARs, reads device registers
through `VolatileMmio` and ports through `PortWindow<X86PortIo>`, hands DMA
memory to drivers as `CoherentDma`, runs a list of named scenarios, prints
`PASS`/`FAIL`/`SKIP` for each over COM1 and exits QEMU through
`isa-debug-exit` with a status a script can check.

## Running

```
scripts/qemu-run-x86.sh                        # build (release, every feature below) + run; exit 0 = all passed
scripts/qemu-run-x86.sh --debug                # debug profile
scripts/qemu-run-x86.sh --features ""          # basics only: no driver crates involved
scripts/qemu-run-x86.sh --features nvme,ahci   # a subset
scripts/qemu-run-x86.sh --features selftest-exception   # must exit with status 2
scripts/qemu-run-x86.sh --no-build             # reuse the last binary
scripts/qemu-run-x86.sh -- -d int,guest_errors # pass extra arguments to QEMU
BOOT_QEMU_X86_GDB=1 scripts/qemu-run-x86.sh    # -s -S: wait for gdb on :1234
scripts/qemu-run-x86-amd-iommu.sh              # the AMD IOMMU machine (-device amd-iommu); qemu-run-x86.sh runs it after passing
```

The script wraps QEMU in `timeout 90` (override with `BOOT_QEMU_X86_TIMEOUT`)
and creates the backing images it needs in a fresh directory per run,
removed on exit, so concurrent runs never share a disk (set
`BOOT_QEMU_X86_IMG_DIR` or `BOOT_QEMU_IMG_DIR` to keep them in a directory
of your choice). Exit status: `0` every scenario passed or was
skipped, `1` a scenario failed or the guest panicked, `2` the guest took a
CPU exception, `3` QEMU exited without the guest reaching the debug-exit
device (a reset or triple fault under `-no-reboot`), `124` timeout.

The crate is **not** a member of the root workspace (it only builds for
`x86_64-unknown-none`; the root's `cargo test --workspace` must stay a host
build), so cargo commands run from inside `harness/boot-qemu-x86`, where
`.cargo/config.toml` selects the target, `-C relocation-model=static`, and
a crate-local `target/`:

```
cd harness/boot-qemu-x86
nix-shell ../../default.nix -A shell --run 'cargo build --release --features nvme,ahci,e1000e,hda,virtio,pit,hpet,rtc-cmos,i8042,uart8250'
nix-shell ../../default.nix -A shell --run 'cargo clippy --release --features nvme,ahci,e1000e,hda,virtio,pit,hpet,rtc-cmos,i8042,uart8250 -- -D warnings'
nix-shell ../../default.nix -A shell --run 'cargo fmt --check'     # root `cargo fmt --all` does not reach this crate
nix-shell ../../default.nix -A shell --run 'cargo run --release --features nvme'   # runner = scripts/qemu-run-x86.sh
```

The ELF lands at `harness/boot-qemu-x86/target/x86_64-unknown-none/release/boot-qemu-x86`;
the script flattens it to `boot-qemu-x86.bin` next to it, and that is what
QEMU loads.

### The QEMU command line

```
qemu-system-x86_64 -M q35 -smp 1 -m 512M \
  -display none -nodefaults -serial stdio -serial null -monitor none -no-reboot \
  -device isa-debug-exit,iobase=0xf4,iosize=0x4 \
  -kernel harness/boot-qemu-x86/target/x86_64-unknown-none/release/boot-qemu-x86.bin \
  -device nvme,drive=d0,serial=deadbeef -drive if=none,id=d0,file=/tmp/boot-qemu-x86/nvme.img,format=raw \
  -device ide-hd,drive=hd0,bus=ide.0 -drive if=none,id=hd0,file=/tmp/boot-qemu-x86/sata.img,format=raw \
  -device e1000e,netdev=n0 -netdev user,id=n0 \
  -device virtio-blk-pci,drive=vblk,disable-legacy=on -drive if=none,id=vblk,file=/tmp/boot-qemu-x86/vblk.img,format=raw \
  -device virtio-blk-pci,drive=vblkp,disable-legacy=on,packed=on -drive if=none,id=vblkp,file=/tmp/boot-qemu-x86/vblkp.img,format=raw \
  -device virtio-net-pci,netdev=vn,disable-legacy=on -netdev user,id=vn \
  -device intel-hda,id=hda0 -device hda-duplex,bus=hda0.0,audiodev=snd0 -audiodev none,id=snd0 \
  -device ipmi-bmc-sim,id=bmc0 -device isa-ipmi-kcs,bmc=bmc0,ioport=0xca2 \
  -device ipmi-bmc-sim,id=bmc1 -device isa-ipmi-bt,bmc=bmc1,ioport=0xe4
```

Why each piece:

* `-M q35`: the ICH9/MCH machine with a PCIe root, an ECAM (`PCIEXBAR`), an
  HPET, an IOAPIC, and the ICH9 AHCI built in at `00:1f.2` (`bus=ide.0` is
  its first port). `-nodefaults` drops the default VGA, floppy and NIC;
  `-serial stdio` restores the console on COM1 and `-serial null` gives COM2
  (`0x2f8`) a target for the `uart8250` scenario (which runs in loopback).
* `-device isa-debug-exit,iobase=0xf4,iosize=0x4`: a dword written to port
  `0xf4` makes QEMU exit with `(value << 1) | 1`. The guest writes `0x10`,
  `0x11`, `0x12` for PASS/FAIL/EXCEPTION, so QEMU exits 33/35/37; small
  values are avoided because QEMU itself exits 1 when it cannot start (an
  `fread() failed` on the kernel image, say, would otherwise read as PASS).
* `-kernel` with a **flat binary**: QEMU's Multiboot loader (`hw/i386/multiboot.c`)
  refuses ELF64 ("Cannot load x86-64 image, give a 32bit one"). The header's
  a.out kludge fields say where the file goes (`load_addr = 0x100000`), that
  the whole file is to be loaded (`load_end_addr = 0`) and how far to zero
  (`bss_end_addr = __dma_end`, so the loader's own information structures
  land beyond our memory). SeaBIOS runs first; QEMU's `multiboot.bin` option
  ROM then loads the image and jumps to `_start` in 32-bit protected mode.
* The IPMI devices are not used by any scenario here yet; they are attached
  so the platform-driver wave finds them at `0xca2` (KCS) and `0xe4` (BT).

## Memory map

Fixed by QEMU `hw/pci-host/q35.c`, `hw/i386/pc_q35.c` and by `link.ld`:

| Address                         | What                                            |
|---------------------------------|-------------------------------------------------|
| `0x0000_0000`–`0x2000_0000`     | RAM (512 MiB). Below 1 MiB: IVT, BDA, SeaBIOS data |
| `0x0010_0000`                   | The image: Multiboot header, `.text` (boot code first), `.rodata`, `.data`, `.bss` (incl. the boot page tables) |
| after `.bss`, 4 KiB aligned     | 256 KiB stack, then a 16 KiB exception stack      |
| 2 MiB aligned after the stacks  | 16 MiB DMA region (`__dma_start..__dma_end`, `0x20_0000..0x120_0000` today) |
| `0x8000_0000`–`0xB000_0000`     | PCI MMIO window; BARs are allocated from here     |
| `0xB000_0000`–`0xC000_0000`     | PCIe ECAM (`PCIEXBAR`), 256 MiB = buses 0..255    |
| `0xFEC0_0000`                   | IOAPIC                                           |
| `0xFED0_0000`                   | HPET                                             |
| `0xFEE0_0000`                   | Local APIC (xAPIC MMIO)                          |
| ports `0x20/0xA0`, `0x40`, `0x60/0x64`, `0x70/0x71`, `0xCF8/0xCFC`, `0x2f8`, `0x3f8`, `0xca2`, `0xe4`, `0xf4` | 8259 PICs, PIT, i8042, RTC/CMOS, PCI config, COM2, COM1, IPMI KCS, IPMI BT, debug-exit |

Bus addresses equal CPU physical addresses: q35 has no IOMMU here and the
page tables are an identity map. A boot prints the concrete numbers.

## How it works

* **Boot** (`src/boot.rs`, `global_asm!`, AT&T syntax): the Multiboot
  header in `.multiboot` is the first thing in the file. `_start`
  (`.code32`) checks `EAX == 0x2BADB002`, zeroes `.bss`, builds the page
  tables there (PML4 → PDPT → four PDs of 2 MiB pages covering 0..4 GiB;
  every page from 2 GiB up gets `PWT|PCD` so the PCI window, ECAM, IOAPIC,
  HPET and LAPIC are never cached, RAM stays write-back), sets `CR4.PAE`,
  `CR3`, `EFER.LME`, loads our GDT (32-bit code/data, 64-bit code, data),
  sets `CR0.PG|WP|PE` and far-jumps to the 64-bit segment, which sets the
  stack and calls `rust_entry`. `rust_entry` builds the IDT (32 gates to
  assembly stubs that push the vector, and a dummy error code where the CPU
  pushes none, then funnel into one handler on a fresh stack), initialises
  the console, masks both 8259 PICs, calibrates the TSC and runs. A fault
  prints vector, error code, `RIP`, `CS`, `RFLAGS`, `CR2` and exits with
  status 2; `--features selftest-exception` executes `ud2` to prove that
  path.
* **Everything else is shared with boot-qemu** in `harness/scenarios`
  (package `qemu-scenarios`, lib `scenarios`; see its README): the
  console (`console.rs`: the 8250 at COM1 through `halos-uart8250`'s
  `Regs` over a `hw::PortWindow<X86PortIo>`), the clock
  (`clock/x86_64.rs`: `rdtsc` with `lfence`, scaled by a frequency
  measured once at boot against the HPET main counter, falling back to
  `pit_calibrate_tsc()`'s channel-2 one-shot; `hal.rs` wraps
  `BusyWaitHal`/`PollingHal` to route `log!` output to the console), PCI
  (`bus.rs`: `PortCfg`, the legacy mechanism #1 over `0xCF8`/`0xCFC`;
  `program_pciexbar`, which moves the MCH's `PCIEXBAR` to `0xB000_0000`
  with 256 buses if it is not already there; and `bring_up`, `halos-pci`'s
  `Controller::bring_up` over the ECAM with `reassign`: SeaBIOS has
  assigned BARs when we start and we lay everything out again, memory from
  `0x8000_0000..0xb000_0000`, I/O from `0xc000..0xffff`; then memory
  decoding and bus mastering on every endpoint, I/O decoding off until a
  scenario turns it on), DMA (`dma.rs`: a bump allocator over the 16 MiB
  region producing zeroed `CoherentDma`; x86 PCI DMA snoops the caches, so
  the no-op `sync_for_*` are correct), the runner (`runner.rs`) and every
  scenario (`<driver>.rs`). `main.rs` paints the 1 MiB stack
  (`stack.rs`); the runner fails a scenario that reaches its lowest 4 KiB.

### What a scenario author gets

`scenarios::Ctx`: `hal: QemuHal`, `pci: Devices` (`halos-pci`'s
`Topology`: `find(PciId)`, `iter()`, `find_bdf`), `dma: BumpDma`
(`alloc(len, align)`, `alloc_pages(len)` → `Option<CoherentDma>`),
`cfg: Ecam` (`FunctionConfig::new(&ctx.cfg, func.bdf)` is a driver's
`impl PciConfig`), `port_cfg: PortCfg`, `ports: X86PortIo` (wrap a
device's ports as `PortWindow::new(ctx.ports, base)`, an `Mmio`).
`scenarios::bus::{bar0, bar}` map a memory BAR as `VolatileMmio`; the
device-id constants live in `ctx.rs`.

## Scenarios

Every scenario lives in `harness/scenarios/src/<driver>.rs` (shared with
boot-qemu); the rows below are the ones this machine runs.

| Scenario                 | Feature | Status | What it checks |
|--------------------------|---------|--------|----------------|
| `clock_monotonic`        |         | PASS   | TSC calibrated to 100 MHz..10 GHz; `Hal::sleep(2 ms)` measured on `Hal::now` lands in [2 ms, 1 s) |
| `dma_alloc`              |         | PASS   | Page and 64-byte aligned allocations, zeroed, u16/u32/u64/bytes round trips through `DmaBuffer` |
| `pci_enumerate`          |         | PASS   | Prints every function with class, capabilities and BAR assignments; requires the ICH9 AHCI `8086:2922`, NVMe `1b36:0010`, e1000e `8086:10d3`, intel-hda `8086:2668`, virtio-blk `1af4:1042`, virtio-net `1af4:1041`, and every memory BAR assigned |
| `pci_config_mechanisms_agree` |    | PASS   | For every function, eight header registers (32-, 16- and 8-bit) read the same through the ECAM and through `0xCF8`/`0xCFC`; an empty slot reads all ones both ways |
| `nvme_registers`         |         | PASS   | Reads CAP/VS/CC/CSTS through `VolatileMmio`; decodes MQES, TO, DSTRD, CSS, MPSMIN/MAX; VS must be 1.x+, NVM command set advertised. `CC.EN` is printed, not asserted: SeaBIOS's NVMe driver leaves the controller enabled |
| `platform_registers`     |         | PASS   | HPET capabilities (period 1e5..1e8 fs, main counter advancing), LAPIC ID/version (`0x1x`), IOAPIC ID/VER (`0x11`/`0x20`, 24 RTEs), RTC register D `VRT`, i8042 status, PIT channel 0 latch |
| `selftest_exception`     | `selftest-exception` | PASS | `ud2` reaches the IDT; run exits 2 |
| `pit_clockevent_and_calibration` | `pit` | PASS | `halos-pit` at `0x40`: channel 0 counts (`verify_counting`), read-back status; `pit_calibrate_tsc()`'s channel-2 one-shot (10 ms, gate via port `0x61`) measures the TSC within 25 % of the HPET calibration; `pit_set_periodic(1000)` → mode 2 LSB/MSB, latch `0x4a9`; `pit_set_oneshot` + `pit_next_event(0x7fff)` → mode 4, `0x8000` rejected; `clockevent_i8253_disable` → mode 0 |
| `hpet_clockevent`        | `hpet`  | PASS   | `halos-hpet` at `0xfed00000`: capabilities (3 timers, 64-bit, 100 MHz), `hpet_enable()` with legacy routing, 1 ms of TSC is 1 ms of HPET within 10 %; timer 0 level-triggered one-shot 1 ms fires (status bit, ack clears it), `set_next_event(0)` → `Elapsed`, periodic 1 kHz: 10 periods in 8..40 ms, shutdown |
| `apic_ioapic_timer_ipi_delivery` | `apic` | PASS | `halos-apic` at `0xfee00000`/`0xfec00000` with `IF` = 0: `setup_local_APIC`; I/O APIC entries saved, `clear_IO_APIC`; HPET timer 2 level → pin 16 → vector 0x40 lands in IRR (TMR and remote IRR set) ~1 ms after arming, taken in one `sti; nop; cli` window under a scenario IDT (IRR → ISR), EOI broadcast clears remote IRR; self IPI; LAPIC timer calibrated (~1 GHz) and a 1 ms one-shot; TSC-deadline and x2APIC (SELF_IPI, EOI over MSRs, back to xAPIC) when the CPU model offers them (`-- -cpu qemu64,+x2apic`); entries restored, `disconnect_bsp_APIC` |
| `rtc_cmos_clock_alarm_nvram` | `rtc-cmos` | PASS | `halos-rtc-cmos` at `0x70`: `RTC_VALID`, `does_rtc_work`, `read_time` (≥ 2024), `set_time(2038-01-19 03:14:07)` reads back within 1 s then restored, a wake alarm 2 s out fires through `handle_irq` and clears `AIE`, 4 periodic flags at 1024 Hz, one NVRAM byte written/read/restored. Takes ~1.5 s (the alarm) |
| `i8042_keyboard_and_mouse` | `i8042` | PASS | `halos-i8042` at `0x60`/`0x64`: `probe` (CTR, AUX loopback, no MUX), AT keyboard `0xab41` (translated), scancode set 2, LEDs/repeat, enable; PS/2 mouse reset, id 0, Explorer protocol after the knock sequences, rate/resolution/scale, enable; no stray bytes; both deactivated and the firmware CTR restored |
| `uart8250_loopback_roundtrip` | `uart8250` | PASS | `halos-uart8250` on COM2 (`0x2f8`, `-serial null`): `autoconfig` → 16550A, FIFO 16; `startup`, 115200 8N1 (divisor 1 read back); `UART_MCR_LOOP` with DTR/OUT1 → DSR/RI; 40 bytes written and read back clean; shutdown |
| `nvme_io_roundtrip`      | `nvme`  | PASS   | The boot-qemu scenario unchanged: full `halos-nvme` bring-up against QEMU's model, Identify (`serial=deadbeef`), one polled I/O queue pair, 8 KiB write/read/compare, Flush, zero check, delete queues, shutdown, re-enable |
| `ahci_ncq_roundtrip`     | `ahci`  | PASS   | The boot-qemu scenario against q35's built-in ICH9 AHCI (`board_ahci_pcs_quirk`): HBA reset, port init, COMRESET, IDENTIFY (`QEMU HARDDISK`), configure, 4 NCQ writes / reads / compare, FLUSH, READ DMA EXT zero check |
| `e1000e_arp_roundtrip`   | `e1000e` | PASS  | The boot-qemu scenario unchanged: reset, NVM checksum, MAC, rings, watchdog link-up, ARP for 10.0.2.2 answered by `52:55:0a:00:02:02`, statistics, down |
| `hda_playback`           | `hda`   | PASS   | The boot-qemu scenario unchanged: `init_pci`, chip init, codec enumeration dump, parse, two-period 48 kHz playback with BCIS and position advance, clean stop, shutdown |
| `virtio_blk_roundtrip`, `virtio_blk_packed_roundtrip`, `virtio_net_arp_roundtrip` | `virtio` | PASS | The boot-qemu scenarios unchanged |
| `concurrent_bring_up`    | `concurrent` | PASS | nvme + ahci + hda brought up at once on `PollingQemuHal`, round-robin through `hw::exec::Task` with unrelated work in the loop; see boot-qemu's row and `harness/scenarios/src/concurrent.rs` |

Output of the platform scenarios (QEMU 11.1.2, TCG, default features;
`[D]` driver debug lines elided):

```
--- pit_clockevent_and_calibration
  ch0 counting (latched 0x4cfc); firmware left StatusInfo { out: false, null_count: false, access: LsbMsb, mode: RateGenerator, bcd: false }
  ch2 one-shot latch 0x2e9b: 41856 reads, delta 612..199852 ticks -> 3397324 kHz (pit_calibrate_tsc: None; HPET says 3402418 kHz)
  periodic 1000 Hz: latch 0x04a9, StatusInfo { out: false, null_count: false, access: LsbMsb, mode: RateGenerator, bcd: false }, count 0x046a
  one-shot 0x7fff: StatusInfo { out: false, null_count: false, access: LsbMsb, mode: SoftwareStrobe, bcd: false }, count 0x7fd3
  disabled: StatusInfo { out: false, null_count: false, access: LsbMsb, mode: InterruptOnTerminalCount, bcd: false }
PASS pit_clockevent_and_calibration (11 ms)
--- hpet_clockevent
  Capabilities { revision: 1, timers: 3, counter_64bit: true, legacy_routing: true, vendor: 32902, period_fs: 10000000 }: 100000000 Hz; boot cfg Cfg(0x1)
  [I] hpet: 3 timers, 100000000 Hz, 64-bit true, legacy true, vendor 0x8086
  enabled; legacy routing true
  1 ms of TSC = 106101 ticks = 1061010 ns of HPET
  timer 0: TimerCaps { periodic: true, bits64: true, fsb: false, route_cap: 16711940, boot_route: 0 }, route IoApic(0)
  one-shot 100000 ticks fired after 957.719µs; acked, pending false
  periodic 100000 ticks: 10 periods in 10.020062ms, comparator 0x172166
  timer 0 shut down; counter 0x164222
PASS hpet_clockevent (16 ms)
--- rtc_cmos_clock_alarm_nvram
  valid true encoding Encoding { bcd: true, h24: true }, alarm range Day, nvram 114 B
  time 2026-12-11 07:38:34
  set 2038-01-19 03:14:07 -> read 2038-01-19 03:14:07 (+0 s)
  alarm at 2026-12-11 07:38:36 armed: Alarm { time: AlarmTime { sec: Some(36), min: Some(38), hour: Some(7), mday: None, mon: None }, enabled: true }
  alarm fired after 1.497471641s at 2026-12-11 07:38:36 (IrqStatus { periodic: false, alarm: true, update: false, irqf: true }); AIE now false
  periodic: register A RegA(0x26), 4 flags in 3.8521ms
  nvram[113] 0x00 -> 0xff -> restored
PASS rtc_cmos_clock_alarm_nvram (1506 ms)
--- i8042_keyboard_and_mouse
  probe: selftest None, CTR Ctr(0x70) (firmware Ctr(0x61)), kbd true, aux Some(None), direct false
  keyboard id 0xab41, scancode set 2, active
  mouse id 0x00, protocol Explorer (4 B packets), rate 100 res 200, Activated
  devices deactivated; controller reset (firmware CTR Ctr(0x61) restored, i8042_ctr Ctr(0x70))
PASS i8042_keyboard_and_mouse (9 ms)
--- uart8250_loopback_roundtrip
  [I] uart8250: detected 16550A (fifo 16, tx_loadsz 16, caps {FIFO})
  COM2 0x2f8: Port16550A, caps {FIFO}, bugs {}, fifo 16 B, tx_loadsz 16
  started; divisor 1 (115200 baud), LCR Lcr(0x3), FCR Fcr(0x81), read back divisor 1
  loopback modem status ModemStatus { cts: false, dsr: true, ri: true, dcd: false, cts_changed: false, dsr_changed: false, ri_trailing_edge: false, dcd_changed: false }
  40 bytes looped back in 384 µs
  shut down; IER Ier(0x0), MCR Mcr(0x0)
PASS uart8250_loopback_roundtrip (2 ms)
...
boot-qemu-x86: 18 passed, 0 failed, 0 skipped; dma used 304 KiB, 16080 KiB free
```

Output (QEMU 11.1.2, TCG, `--features nvme,ahci,e1000e,hda`; the HDA
fixture dump elided):

```
boot-qemu-x86: pure drivers on QEMU q35 (x86_64, long mode, identity-mapped)
  image 0x100000..0x154000  bss 0x109000..0x10f210  stack 0x110000..0x150000  dma 0x200000..0x1200000
  tsc 3400858 kHz (Hpet { period_fs: 10000000 })  uart 0x3f8
  pciexbar 0xb0000001 (enabled true, base 0xb0000000, 256 MiB) -> 0xb0000001
  ecam 0xb0000000 (+0x10000000)  pci mmio 0x80000000..0xb0000000 used up to 0x80081000  10 function(s)
--- clock_monotonic
  tsc = 3400858149 Hz
  slept for 2.02111ms
PASS clock_monotonic (2 ms)
--- dma_alloc
  a: bus 0x200000 len 4096; b: bus 0x201000 len 64; region 0x200000..0x1200000
PASS dma_alloc (0 ms)
--- pci_enumerate
  10 function(s) on the PCI root
  00:00.0 8086:29c0 class 060000 rev 00 hdr 0
  00:01.0 1b36:0010 class 010802 rev 02 hdr 0 pcie msi-x
      msi-x: 65 entries, table in BAR0
      BAR0: mem64 0x80000000 size 0x4000
  00:02.0 8086:10d3 class 020000 rev 00 hdr 0 pcie msi msi-x
      msi-x: 5 entries, table in BAR3
      BAR0: mem32 0x80020000 size 0x20000
      BAR1: mem32 0x80040000 size 0x20000
      BAR2: io size 0x20 (not assigned)
      BAR3: mem32 0x80060000 size 0x4000
  00:03.0 1af4:1042 class 010000 rev 01 hdr 0 msi-x
      msi-x: 2 entries, table in BAR1
      BAR1: mem32 0x80064000 size 0x1000
      BAR4: mem64 0x80068000 size 0x4000 prefetchable
  00:04.0 1af4:1042 class 010000 rev 01 hdr 0 msi-x
      msi-x: 2 entries, table in BAR1
      BAR1: mem32 0x8006c000 size 0x1000
      BAR4: mem64 0x80070000 size 0x4000 prefetchable
  00:05.0 1af4:1041 class 020000 rev 01 hdr 0 msi-x
      msi-x: 4 entries, table in BAR1
      BAR1: mem32 0x80074000 size 0x1000
      BAR4: mem64 0x80078000 size 0x4000 prefetchable
  00:06.0 8086:2668 class 040300 rev 01 hdr 0 msi
      BAR0: mem32 0x8007c000 size 0x4000
  00:1f.0 8086:2918 class 060100 rev 02 hdr 0
  00:1f.2 8086:2922 class 010601 rev 02 hdr 0 msi
      BAR4: io size 0x20 (not assigned)
      BAR5: mem32 0x80080000 size 0x1000
  00:1f.3 8086:2930 class 0c0500 rev 02 hdr 0
      BAR4: io size 0x40 (not assigned)
PASS pci_enumerate (1 ms)
--- pci_config_mechanisms_agree
  10 functions agree on 8 registers; 00:1f.7 reads 0xffffffff / 0xffffffff
PASS pci_config_mechanisms_agree (0 ms)
--- nvme_registers
  CAP  = 0x004008200f0107ff
         MQES=2047 (max queue entries 2048) CQR=1 AMS=0b0 TO=15 (7500 ms)
         DSTRD=0 (doorbell stride 4 B) NSSRS=0 CSS=0x41 MPSMIN=0 (4096 B) MPSMAX=4 (65536 B)
  VS   = 0x00010400 (NVMe 1.4.0)
  CC   = 0x00460001 (EN=1; SeaBIOS may leave it enabled)
  CSTS = 0x00000001
PASS nvme_registers (0 ms)
--- platform_registers
  HPET  cap 0x009896808086a201: rev 1 timers 3 count64 1 legacy-rt 1 vendor 0x8086 period 10000000 fs (100 MHz)
        cfg 0x1 counter 0x5e0849 -> 0x5f9236
  LAPIC id 0x0 version 0x00050014: version 0x14 max LVT 5 eoi-suppress 0
  IOAPIC id 0x0 version 0x00170020: version 0x20, 24 redirection entries
  RTC   A 0x26 B 0x02 D 0x80 (VRT 1)
  i8042 status 0x1c (OBF 0 IBF 0 SYS 1)  PIT ch0 latch 0x117c
PASS platform_registers (1 ms)
--- nvme_io_roundtrip
  config: page shift 12, admin depth 32, io depth 1024, quirks {BOGUS_NID}
  [I] nvme: controller enabled (VS 1.4.0, MQES 2047, DSTRD 0, quirks {BOGUS_NID})
  enabled in 637.614µs; state Ready, health Ok
  identify: sn 'deadbeef' mn 'QEMU NVMe Ctrl' fr '11.1.2' vid 0x1b36 mdts 7 ver 0x10400 oacs 0x12b
  io queue pairs granted: 1
  async events configured (0x100), AER outstanding: true
  namespace 1: nsze 131072 ncap 131072 blocks of 512 B (64 MiB), flbas 0x0, nlbaf 7
  io geometry: depth 64 dstrd 0 sqe shift 6 (sq 4096 B, cq 1024 B)
  io queue pair 1 created (live: true)
  wrote 16 blocks (8192 B) at LBA 0 in 453.503µs
  read back in 69.76µs
  8192 bytes compared equal
  flush ok; LBA 16..32 reads as zeros; 0 in flight
  queue pair deleted, controller shut down: state ShutDown
  [I] nvme: controller enabled (VS 1.4.0, MQES 2047, DSTRD 0, quirks {BOGUS_NID})
PASS nvme_io_roundtrip (7 ms)
--- ahci_ncq_roundtrip
  board board_ahci_pcs_quirk quirks {INTEL_PCS_QUIRK}, class 0x010601 rev 2
  cap 0xc0141f05 cap2 0x0 version 1.0 ports 0x3f (6 implemented) slots 32 64-bit true
  [I] ahci: HBA reset; AHCI 1.0, 6 ports (map 0x3f), 32 slots, cap 0xc0141f05 cap2 0x0, quirks {INTEL_PCS_QUIRK}
  HBA reset in 587.704µs (handoff NotSupported)
  INTEL_PCS_QUIRK: PCS (config 0x92) fixup is the caller's; QEMU enables every port
  port 0 initialised: PxCMD 0xc011 PxSSTS 0x113 PxSIG 0x00000101
  [I] ahci: port 0: hard resetting link (try 1 of 4)
  [I] ahci: port 0: link up (SStatus 0x113), signature 0x00000101 -> Ata
  link reset in 302.339156ms: SStatus 0x113, signature 0x00000101 -> Ata
  [I] ahci: port 0: ATA-7: QEMU HARDDISK, 2.5+, 131072 sectors of 512 B, LBA48, NCQ
  identify: model 'QEMU HARDDISK' serial 'QM00001' fw '2.5+' ATA-7
  131072 sectors of 512 B (64 MiB), LBA48 true, NCQ true depth 32, TRIM true, FUA false, SATA gen 0
  [W] ahci: port 0: model 'QEMU HARDDISK', rev '2.5+', applying quirks: {BRIDGE_OK}
  [I] ahci: port 0: configured for UDMA/5
  [I] ahci: port 0: 131072 sectors, max 65535 per command: LBA48, NCQ
  configured: NCQ true depth 32, AA false, FUA false, FLUSH EXT false, max 65535 sectors, xfer 0x45, dev quirks {BRIDGE_OK}
  issued 4 NCQ writes, PxSACT 0xf PxCI 0xf
  4 x 8192 B written in 536.474µs
  read back in 275.482µs
  32768 bytes compared equal across 4 tags
  flush ok; PxIS 0x0 PxSERR 0x0
  LBA 3072.. reads as zeros (READ DMA EXT)
PASS ahci_ncq_roundtrip (310 ms)
--- e1000e_arp_roundtrip
  config: I82574 PciId { vendor: 32902, device: 4307 } mtu 1500 rx Extended buffers B2048 quirks {...}
  [I] e1000e: 8086:10d3 I82574 media Copper PHY Bm id 0x01410cb1 rev 1 NVM EepromSpi 64 words quirks {...}
  reset in 41.22778ms: state Reset, PHY Bm id 0x01410cb1 rev 1, NVM EepromSpi 64 words, fc Full
  nvm checksum valid; MAC 52:54:00:12:34:56 (RAR[0]), 52:54:00:12:34:56 (NVM words 0..3)
  RCTL 0x04008002 RFCTL 0x00008000 RXDCTL 0x01040420 RDLEN 1024 RDH 0 RDT 16 TCTL 0x0103f0f8 TXDCTL 0x0141011f TDLEN 1024
  rings: 64 descriptors each, 16 rx buffers of 2048 B posted, tx limits TxLimits { max_per_txd: 24576, interrupt_delay: true, verify_tail: false }, state Up
  [I] e1000e: NIC Link is Up 1000 Mbps Full Duplex, Flow Control: Full
  link up after 493.206294ms: 1000 Mbps Full duplex, flow control Full
  ARP request sent: 1 descriptor(s), status TxStatus(0x1), done in 364.412µs, 0 in flight
  ARP reply after 388.272µs: 64 bytes in slot 0, status RxStatus(0x3), errors RxErrors(0x0), checksum None
  gateway 10.0.2.2 is at 52:55:0a:00:02:02 (0 unrelated frames)
  stats: GPTC 1 GPRC 1
  port down: state Down
PASS e1000e_arp_roundtrip (561 ms)
--- hda_playback
  config: Ich {OLD_SSYNC, NO_ALIGN_BUFSIZE} subsystem 1af4:1100 position fix Auto bdl_pos_adj 1 frames ssync 0x34
  init_pci: TCSEL 0x00, SCH snoop None
  attached: HDA 1.0 GCAP 0x4401: 4 capture + 4 playback streams, 64-bit true
  [I] hda: chip initialised (v1.0, 4 in / 4 out streams, 64-bit true, codecs 0x1, {OLD_SSYNC, NO_ALIGN_BUFSIZE})
  chip initialised in 2.735448ms: codec mask 0x1, Corb
  codecs probed: mask 0x1
  ...
  codec #0: vendor 0x1af40022 (QEMU) subsystem 0x1af40022 rev 0x00100101 AFG Some(1) widgets 0x2..+4
  parsed: LineOut outs [3] hp [] spk [] inputs 1; DAC 0x2 path [2, 3]; ADCs [4]
  codec initialised: D0, output path active, pin control set
  stream 4 (tag 5) prepared: 3 BDL entries, CBL 8192 bytes, FIFO 256 bytes, format 0x0011, LPIB 0
  started: SD_CTL 0x2050001e WALLCLK 267247
  BCIS #1 at 1.55173ms: position 192 (LPIB 192) delay 0 TooEarly
  BCIS #2 at 18.326525ms: position 4244 (LPIB 4244) delay 0 Ok
  after 18.390185ms: 2 completions, max LPIB 4244, position method Posbuf
  stopped cleanly: no FIFOE/DESE, converter detached
  controller shut down (link in reset)
PASS hda_playback (33 ms)

boot-qemu-x86: 10 passed, 0 failed, 0 skipped; dma used 188 KiB, 16196 KiB free
```

### Things learned

* **QEMU's Multiboot loader wants a 32-bit image.** ELF64 is rejected
  outright. A flat binary with the a.out kludge works; `load_end_addr` must
  be 0 (or exactly the file length): `objcopy -O binary` does not emit the
  alignment padding after the last section, and a `load_end_addr` a few
  bytes past the file end makes QEMU fail with `fread() failed` and exit 1.
* **`isa-debug-exit` status 1 is ambiguous.** `(0 << 1) | 1 == 1` is also
  QEMU's own failure status, so the guest writes `0x10..0x12` instead.
* **SeaBIOS runs first and leaves fingerprints.** `PCIEXBAR` is already
  `0xB000_0001`, every BAR is assigned (we reassign anyway), the NVMe
  controller is enabled (`CC.EN = 1`, `CSTS.RDY = 1`), the AHCI port is
  started, virtio-blk is `DRIVER_OK`. Every driver here resets its device
  first, so all five bring-ups pass unchanged from the firmware-less
  aarch64 run.
* The QEMU 11.1 q35 platform as seen from the guest: HPET at
  `0xFED0_0000`, 100 MHz (period 10,000,000 fs), 3 timers, 64-bit counter,
  legacy routing capable; LAPIC version `0x14` with 6 LVTs; IOAPIC version
  `0x20` with 24 RTEs; RTC register A `0x26` (32.768 kHz, 976 µs periodic
  rate), B `0x02` (24-hour, BCD, no interrupts), D `0x80`; i8042 status
  `0x1c` (system flag set, keyboard enabled); COM1/COM2 at `0x3f8`/`0x2f8`;
  AHCI `8086:2922` at `00:1f.2` with `board_ahci_pcs_quirk` (the PCS
  register fix-up is the caller's; QEMU has every port enabled already).
* Under TCG the TSC calibrates to ~3.4 GHz against the HPET on this host;
  the 2 ms sleep lands within 21 µs.

## Known gaps and stretch goals

* **No interrupts.** The IDT covers the 32 exceptions only; the LAPIC,
  IOAPIC and PICs are untouched apart from masking the PICs. All drivers are
  polled. MSI/MSI-X presence is reported, never configured.
* **No I/O BARs** are assigned (e1000e BAR2, AHCI BAR4, SMBus BAR4 stay
  disabled), no expansion ROMs, no prefetchable window.
* **SeaBIOS runs before us**; nothing here depends on its state, but a
  device it left mid-transaction is reset by the driver, not quiesced by
  the harness. Booting with `-bios` replaced by a minimal firmware would
  remove that variable.
* **Single CPU.** Other CPUs are left wherever SeaBIOS parked them.
* **No SSE/AVX**: `x86_64-unknown-none` is soft-float; nothing here needs
  it.
* The root `scripts/check.sh` and `scripts/qemu-run.sh` (aarch64) do not
  include this crate; run `scripts/qemu-run-x86.sh` and the clippy/fmt lines
  above separately.
* Platform scenarios are poll-only: the PICs and IOAPIC entries stay
  masked, so IRQ 0/1/8/12 delivery, HPET FSB (MSI) routing and the 8250's
  interrupt paths are not exercised on hardware.
* Under TCG, Linux's `pit_calibrate_tsc()` SMI heuristics reject the run
  (`tscmax > 10 * tscmin`: port reads jitter); the scenario checks the
  elapsed window instead and prints Linux's verdict.
* QEMU's `i8254` does not model the read-back NULL COUNT bit, so the PIT
  scenario cannot check it; the model crate's tests do.
* The `[D]` lines (i8042 logs every byte at debug level, like
  `i8042.debug=1`) make the run verbose; lower `hal::LOG_LEVEL` to hide them.
