# halos-intel-spi

A pure, verified, `no_std` driver for the Intel PCH/PCU SPI flash
controller, the function that holds the BIOS flash: the hardware knowledge
of Linux `drivers/spi/spi-intel.c` and `spi-intel-pci.c`, plus the part of
the spi-nor core that drives a flash through it, without the kernel.
`#![no_std]`, `#![forbid(unsafe_code)]`, no allocation, no locks;
dependencies `halos-hw` and the `spec` crate `halos-spi-nor` (JESD216 SFDP,
erase selection).

> **Model-only.** QEMU emulates no PCH SPI controller (`q35`'s ICH9 LPC
> bridge has no SPIBAR behind it), so there is no `boot-qemu` scenario.
> Everything here is verified against `halos-intel-spi-model` and a
> `halos-spi-nor-model` flash; nothing has run on silicon.

## Scope

* **Attach** (`Controller::new`, reads only): the generation's layout
  (`enum intel_spi_type`: Baytrail, Lynx Point, Broxton, Cannon Lake+),
  `FLOCKDN`, `LVSCC`/`UVSCC` → hardware or software sequencer for erases
  and the 64 KiB erase cycle, "software sequencer not supported, but
  required", the firmware's locked `OPMENU`.
* **Probe-time writes**: `BCR.WPD` in configuration space when writes are
  wanted (`intel_spi_pci_set_writeable`, refused under `BLE`), `#SMI` off
  for both sequencers.
* **Firmware layout**: the flash descriptor (`FLVALSIG`, `FLMAP0`,
  `FLCOMP`: first component size, one or two components), the regions
  (`FREG`), the host's region access permissions (`FRACC`), the protected
  ranges (`PR`), and Linux's single "BIOS" partition with its write
  protection (`writeable`, `ignore_protection_status`).
* **Sequencers**: hardware cycles (read, write, 4 KiB / 64 KiB erase,
  RDID, RDSR, WRSR, RDSFDP) with the 64-byte FIFO and the 4 KiB boundary
  rule; software cycles through `OPMENU` (locked or programmed), with the
  atomic WREN prefix (`PREOP`, `ACS`/`SPOP`); `FCERR` → `Fault::Cycle`,
  `AEL` → `Fault::Access`.
* **Operations**: Linux's operation table (`INTEL_SPI_GENERIC_OPS`,
  `erase_64k_mem_ops[]`), `supports`/`exec` as `intel_spi_supports_mem_op`
  / `intel_spi_exec_mem_op`.
* **The flash** (the spi-nor core's part): RDID, SFDP (header, latest BFPT,
  4BAIT) through `halos-spi-nor`, the read the controller can carry, the
  uniform erase (`MTD_SPI_NOR_USE_4K_SECTORS`), read / page program (with
  WREN and the `WIP` wait) / planned erase, each refused outside the
  writable partition.

### Linux files covered

| Linux | Here |
|-------|------|
| `drivers/spi/spi-intel.c` | `regs`, `wire::cycle`, `wire::desc`, `wire::ops`, `ctrl`, `seq` |
| `drivers/spi/spi-intel-pci.c` | `quirks::PCI_IDS`, `Config::for_pci`, `Controller::init_pci` (BCR) |
| `include/linux/platform_data/x86/spi-intel.h` | `quirks::Kind` |
| `drivers/spi/spi-intel-platform.c` | `Config::platform` (the caller finds SPIBAR) |
| `drivers/mtd/spi-nor/core.c` (`spi_nor_scan`, `spi_nor_read`/`_write`/`_erase`, `spi_nor_wait_till_ready`) | `flash` (with `halos-spi-nor`) |

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | `SPI` (common block) and `lpt`/`bxt`/`cnl` maps; `HsfstsCtl`, `SsfstsCtl`, `Freg`, `Pr`, `Fracc`, `Vscc`; `OPTYPE_*`, `BCR` |
| `wire::cycle` | pure: `FCycle`, `hw_go`, `sw_go`, `Preop`/`preop_slot`, `opmenu`/`opcode_index`, `block_len`, FIFO packing |
| `wire::desc` | pure: `Descriptor`, `Region`, `ProtectedRange`, `Access`, `Layout`, `is_protected`, `partition` |
| `wire::ops` | pure: `MemOp`, the operation table, `match_op` |
| `quirks` | `Kind`, `Layout` (per generation), `PCI_IDS`, `board_for` |
| `ctrl` | `Config` (`for_pci`, `platform`, `writeable`), `Timeouts`, `State`, `Detected`, `Flash`, `Controller`: `new`, `init_pci`, `init`, `probe_layout`, `may_write` |
| `seq` | `Data`, the sequencer cycles, `supports`, `exec` |
| `flash` | `probe_flash`, `read_sfdp`, `read_status`, `wait_ready`, `read`, `write`, `erase` |
| `error` | `Wait` (`HwCycle`, `SwCycle`, `FlashReady`), `Invalid`, `Unsupported`, `Fault` (`Cycle`, `Access`) |

The caller owns the `Controller`: the register handle, the `Config`, the
`Detected` findings (lock state, sequencer choice, descriptor, layout,
partition, flash parameters) and the pending atomic prefix opcode. There
is no DMA (data moves through `FDATA`) and no interrupt. One cycle at a
time, `&mut self` throughout.

## Verification

T0 (forbid unsafe, pedantic clippy clean, `wasm32-unknown-unknown` and
`x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::cycle::block_len` | T3 | Kani `block_len_bounds` (any address and length ≤ 16 MiB: within the FIFO and the remainder, never across 4 KiB, maximal, progressing) |
| FIFO packing | T3 | Kani `fifo_roundtrip`; unit tests |
| `hw_go`, `sw_go` | T3 | Kani `hw_go_fields` (any `HSFSTS_CTL`, cycle, count), `sw_go_fields` |
| `opmenu`, `opcode_index`, `preop_slot` | T3 | Kani `opcode_lookups` (any menu, opcode, `PREOP`) |
| `Descriptor::decode`, `Region` | T3 | Kani `descriptor_decode`, `region_bounds` |
| `ctrl::erase_mode` | T3 | Kani `erase_mode_rules` (every VSCC pair and generation) |
| `wire::ops::match_op` | T3 | Kani `match_is_the_first_matching_row` (any request against the 33 rows); proptest `the_table_is_linuxs` against an independent listing of Linux's table |
| `wire::desc::partition` | T1 | proptest `partition_rule` against a direct model; unit tests |
| `ctrl`, `seq`, `flash` | T2 | scenario, fault, property and audit tests against the model (below) |
| whole stack | T2 | `intel_spi_wasm_demo` builds for `wasm32-wasip1` and runs under wasmtime |

Tests: 7 unit tests (`src/`), and in `tests/`: `bringup` 17 (attach
writes nothing; `#SMI` off and `BCR.WPD` set; `BLE` refusal logged; a
read-only configuration never touches `BCR`; descriptor and partition;
a protected range making the partition read-only, and ignored; no
descriptor refused; the flash probe choosing Fast Read and the 4 KiB
erase, or 64 KiB without the 4 KiB preference; read/write/erase round
trips across pages, FIFO blocks and 4 KiB boundaries on Cannon Lake; 64
KiB erases and the misaligned refusal; Lynx Point's software sequencer for
register commands; the software-sequencer erase as an atomic WREN
sequence; an unlocked menu programmed by the driver; Broxton's 64 KiB
cycle and its fallback; Cannon Lake without erase opcodes refused; the
status bits written back on every cycle; a locked menu without WREN
refusing writes as Linux does), `faults` 9 (read-only by default; a
protected range refused by the driver, and by the hardware when told to
ignore it; `BLE` making the hardware fail the cycle; region permissions as
`AEL`; a stuck cycle timing out with the last status; a one-shot cycle
error; a removed controller `Gone` from read, write and erase; requests
the driver refuses; nothing before the probes), `prop` 4 (reads against
the flash at any offset and length; writes programming like NOR against a
shadow; the operation table; the partition rule), `audit` 5 (fence and
sync audits clean on all three register layouts; every access in a
bring-up trace named by the map; surprise removal at every access of
`init_pci` + `init` + descriptor + flash probe + a 100-byte read on
Cannon Lake (119 accesses), Lynx Point (119) and Broxton (127), registers
and configuration space leaving together: always `Gone` or `Ok` with no
lost read), `send` 1. Model unit tests: 2. **54 tests** in all.

* Kani: `scripts/kani.sh -p halos-intel-spi` → **9 harnesses, 9 verified,
  0 failures**.
* The removal sweep shaped one decision: an erased flash reads all ones,
  so a read cannot tell a removed controller from erased data. Linux's
  second status read after each cycle is moved after the `FDATA` drain
  (same access count), so a controller that left mid-read is `Gone`.

### The model (`halos-intel-spi-model`)

Written from the PCH datasheets' register descriptions, decoding with
this crate's `regs` and `Kind::layout` only: `HSFSTS_CTL` with
write-1-to-clear status, `FSMIE`, write-once `FLOCKDN`; the hardware
sequencer running each cycle on a `halos-spi-nor-model` chip (WREN
implied), `SCIP` held until the chip finishes; the software sequencer
running `OPMENU[COP]` with its `OPTYPE` and the `PREOP` prefix under
`ACS`, frozen by `FLOCKDN`; `FRACC` violations as `AEL`, protected ranges
and the BIOS region without `BCR.WPD` as `FCERR`; `BCR` in a shared
configuration space that honours `BLE`; a flash descriptor written at
reset. Faults: a cycle that never ends, a one-shot `FCERR`, `vanish`.

## Performance

Benchmarks (`benches/datapath.rs`: a 64-byte and a 4 KiB read, a 64-byte
write against `ArrayMmio` + `NopHal`, the control word, block split, FIFO
packing and operation match) compile in the gate and have not been run.
A 64-byte hardware read is 22 register accesses (`FADDR`, status, go, one
status poll, 16 `FDATA` reads, status), all PIO; the flash's own cycle
time dominates.

Control futures (`tests/send.rs`, debug build; `Send` when `M` is
`Send + Sync`): `probe_layout` 720 bytes, `probe_flash` 1288, `read` 536,
`write` 840, `erase` 1016, `exec` 576, `wait_ready` 720.

## Integrating

```text
cfg = Config::for_pci(PciKey::read_from(&pci))?        // None: not ours
let cfg = if writes_wanted { cfg.writeable() } else { cfg };
let mut spi = Controller::new(bar0, cfg)?;
spi.init_pci(hal, &pci);                                // BCR.WPD
spi.init(hal)?;                                         // #SMI off
let part = spi.probe_layout(hal).await?;                // descriptor, regions, partition
let flash = spi.probe_flash(hal).await?;                // RDID, SFDP
spi.read(hal, addr, &mut buf).await?;
spi.erase(hal, addr, len).await?;                        // Invalid::WriteProtected if read-only
spi.write(hal, addr, &data).await?;
```

On Baytrail and Lynx Point the controller is behind the LPC bridge's
SPIBAR (`lpc_ich`): the caller maps it and uses `Config::platform(kind)`;
`BCR` there lives in the LPC bridge's configuration space (Lynx Point) or
RCBA (Baytrail), so `init_pci` takes whichever `PciConfig` holds it on
Lynx Point and Baytrail's RCBA write is the caller's. A caller that needs
another flash command uses `exec` with a `MemOp` from the table.

## Known gaps and deviations

* **Model-only**: no QEMU device, no hardware run.
* Only uniform erase: a flash whose SFDP has a Sector Map Parameter Table
  is erased with the types every region allows (the SMPT's detection
  reads use opcodes the controller's table refuses, so Linux would roll
  the table back too). Manufacturer `flash_info` tables and fixups are not
  applied; a flash without SFDP is refused (Linux falls back to its
  table).
* The second component is assumed to be the same part as the first
  (`flash_size`), and is writable whenever writes are on (Linux's "BIOS1"
  partition is unmasked even with `writeable=0`).
* Deviations from Linux: (1) an unlocked software sequencer programs
  `OPTYPE_READ_WITH_ADDR` for a register read with an address (RDSFDP);
  Linux programs `READ_NO_ADDR` for every register read, which sends
  RDSFDP without its address. (2) Erase types the controller cannot issue
  are masked out at probe (Linux finds out at the first erase with
  `-EOPNOTSUPP`). (3) A partial last `FDATA` dword is written as a whole
  dword padded with `0xff` (Linux's `memcpy_toio` writes bytes; `FDBC`
  bounds what is sent either way). (4) The status read that follows each
  cycle happens after the FIFO drain (see Verification).
* No interrupt (`FSMIE` is turned off, as Linux does), no `DLOCK`
  handling, no runtime PM, no sysfs attributes (the same facts are in
  `Detected`).
