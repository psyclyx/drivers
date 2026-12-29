# halos-intel-lpss

A pure, verified, `no_std` driver for the Intel Low Power Subsystem
(LPSS) glue: the private register block wrapped around every LPSS I2C,
UART and SPI host controller on Skylake-and-later PCHs and Broxton-class
SoCs. The hardware knowledge of Linux `drivers/mfd/intel-lpss.c`,
`intel-lpss-pci.c` and `intel-lpss-acpi.c`, without the kernel: no MFD
core, no common clock framework, no PM QoS, no debugfs.
`#![no_std]`, `#![forbid(unsafe_code)]`, no allocation, no locks, no
dependency beyond `halos-hw`.

> **Model-only.** QEMU emulates no LPSS function, so there is no
> `boot-qemu` scenario. Everything here is verified against
> `halos-intel-lpss-model`, composed in tests with the DesignWare I2C
> model; nothing has run on silicon.

## Scope

* **Identify** (`Controller::new`, one read): `LPSS_PRIV_CAPS`'s type
  (`intel_lpss_assign_devs`: I2C, UART, SPI, anything else `-ENODEV`) and
  whether the function has an iDMA 64 engine.
* **Bring up** (`init`): `intel_lpss_init_dev` (reset asserted, function
  and iDMA released, `LPSS_PRIV_REMAP_ADDR` with the BAR's bus address,
  low half first; SPI multiblock DMA re-enabled when there is iDMA), the
  LTR cache, and the 1:1 divider of `QUIRK_CLOCK_DIVIDER_UNITY`;
  `init_pci` for bus mastering and MWI (`intel_lpss_pci_probe`).
* **Cells** (`cells`): the host controller's window (BAR 0
  `0x000..0x200`) and the iDMA engine's (`0x800..0x1000`), the windows
  `mfd_add_devices` would hand Linux's `i2c_designware`, `dw-apb-uart`
  and `pxa2xx-spi` cells.
* **Clock**: the fractional divider `intel_lpss_register_clock_divider`
  registers for UART and SPI functions: `set_clock_rate`
  (`clk_fd_determine_rate` with `CLK_FRAC_DIVIDER_POWER_OF_TWO_PS`,
  `rational_best_approximation`, `clk_fd_set_rate`), `enable_clock` /
  `disable_clock` (the `-enable` and `-update` gates), `clock_rate`
  (`clk_fd_recalc_rate`).
* **Latency tolerance**: `set_latency_tolerance` (`intel_lpss_ltr_set`).
* **Suspend/resume**: the 64-dword context, reset held except for a UART
  (`intel_lpss_suspend`, `intel_lpss_resume`).
* **Tables**: the twelve `*_info` rows (input clock, `baudclk`, the
  software-node properties each host controller driver reads: I2C SDA
  hold and fall times, UART register width/shift/16550 compatibility, the
  PXA2xx SSP type), all 393 `intel_lpss_pci_ids[]`, the `quirk_ids[]`
  (Surface Go I2C4 resource conflicts, Dell XPS 9530 divider), and the
  29 `intel_lpss_acpi_ids[]`.

### Linux files covered

| Linux | Here |
|-------|------|
| `drivers/mfd/intel-lpss.c` | `regs`, `wire::Function`, `ctrl::Controller` (`new`, `init`, `cells`, clock, LTR, suspend/resume) |
| `drivers/mfd/intel-lpss.h` | `quirks::Quirks` |
| `drivers/mfd/intel-lpss-pci.c` | `quirks` (`Board`, `PCI_IDS`, `PCI_QUIRKS`), `Config::for_pci`, `Controller::init_pci` |
| `drivers/mfd/intel-lpss-acpi.c` | `quirks::ACPI_IDS`, `Config::for_acpi` |
| `drivers/clk/clk-fractional-divider.c`, `lib/math/rational.c` | `wire::clock` |
| `include/linux/pxa2xx_ssp.h` (`LPSS_*_SSP`) | `quirks::SspType` |

## Layout and ownership

| Module | Contents |
|--------|----------|
| `regs` | `LPSS_PRIV` map: `ClockParams`, `Resets`, `Ltr`, `SspReg`, `Caps`; BAR layout constants |
| `wire::clock` | pure: `rational_best_approximation`, `general_approximation`, `set_rate`, `Divider` |
| `wire::ltr` | pure: `ltr_value`, `ltr_us` |
| `wire` | `Function` |
| `quirks` | `Quirks`, `SspType`, `Props`, `Info`, `Board`, the PCI, quirk and ACPI tables, `board_for`, `quirks_for`, `acpi_info` |
| `ctrl` | `Config` (`for_pci(key, bar_addr)`, `for_acpi`), `State`, `Cells`, `Saved`, `Controller` |
| `error` | `Invalid` (`ClockRate`), `Unsupported` (`Type`, `NoDivider`, `NoClock`); no `Wait`, no `Fault` |

The caller maps BAR 0 and gives the `Controller` the private block
(`Window::new(bar0, LPSS_PRIV_OFFSET)`, Linux's separate `lpss->priv`
mapping) and the BAR's bus address; it keeps the host controller's
window for that controller's driver. The suspend context (`Saved`, 256
bytes) is the caller's between `suspend` and `resume`.

## Composition with the host controller drivers

Driver → driver edges are not allowed, so `halos-intel-lpss` does not
depend on `halos-i2c-designware` (or `halos-uart8250`), nor they on it. The
caller composes them:

```text
key  = PciKey::read_from(&pci)
cfg  = intel_lpss::Config::for_pci(key, bar0_bus_addr)?
lpss = intel_lpss::Controller::new(Window::new(&bar0, LPSS_PRIV_OFFSET), cfg)?
lpss.init_pci(&pci); lpss.init(hal)?;
match lpss.cells().function {
    Function::I2c  => {                                    // i2c-designware-platdrv's inputs
        let Props::I2c { sda_hold_ns, sda_fall_ns, scl_fall_ns } = cfg.info.props;
        let dwc = i2c_designware::Config::for_platform(Some(lpss.clock_rate()? / 1000),
                      &FwTimings { bus_freq_hz: acpi_speed, sda_hold_ns, sda_fall_ns, scl_fall_ns });
        i2c_designware::Controller::new(Window::new(&bar0, 0), dwc)?
    }
    Function::Uart => { lpss.set_clock_rate(16 * baud)?; lpss.enable_clock()?; /* 8250 at Window::new(&bar0, 0) */ }
    Function::Spi  => { lpss.set_clock_rate(hz)?; lpss.enable_clock()?;        /* PXA2xx SSP */ }
}
```

`tests/compose.rs` does exactly this with `halos-i2c-designware` and its
model behind `halos-intel-lpss-model` (both dev-dependencies only): the
DesignWare attach fails while the block holds the function in reset
(`COMP_TYPE` reads 0), succeeds after `init`, reads an EEPROM, and works
again after a suspend/resume and `i2c_dw_init`. A second test composes
every one of the 190 LPSS I2C rows: the clock and `Props::I2c` this
crate gives become the DesignWare platform configuration Linux computes
(clock in kHz, fall times, SDA hold converted with
`DIV_S64_ROUND_CLOSEST`), and no LPSS id is also an
`i2c-designware-pcidrv` id.

The split follows Linux's: this crate is `intel-lpss-pci` + `intel-lpss`
(the id table, reset, remap, clock, LTR); `halos-i2c-designware` is
`i2c-designware-platdrv` for the function and knows nothing about LPSS.
It takes the clock and properties as plain `Config` (`for_platform`),
so the id table and the reset/remap live only here.

## Verification

T0 (forbid unsafe, pedantic clippy clean, `wasm32-unknown-unknown` and
`x86_64-unknown-none` builds) holds for the whole crate.

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::clock::rational_best_approximation` | T3 | Kani, one step from any place in the expansion, so for expansions of any length: `rational_within_limits` (8-bit numbers and limits: within the limits, non-zero denominator, `d` shrinks), `rational_exact_numerator`, `rational_exact_denominator` (6-bit numbers: exact when it fits), `rational_ends_at_zero`; proptest `rational_is_a_best_approximation` (no fraction within the limits is strictly closer, by brute force), `exact_fractions_are_found` |
| `wire::clock::set_rate`, `Divider` | T3 | Kani `divider_fields` (M and N round-trip, gate bits kept); proptest `divider_limits` (fields, never faster than the input, pass-through at or above it, within 0.1 % of the rate times the prescale); unit tests (115200 baud from 120 MHz exactly, the 1 kHz prescale) |
| `wire::ltr` | T3 | Kani `ltr_encoding` (every register value and tolerance: only REQ/SCALE/VALUE touched, the reported tolerance never above the asked one and within a unit of it); proptest `ltr_round_trip` |
| `wire::Function` | T3 | Kani `function_types` |
| `quirks` | T1 | table lookups, 393 PCI rows with no duplicate, quirk rows by subsystem, ACPI rows; the 190 I2C rows composed into `halos-i2c-designware`'s platform `Config` (`tests/compose.rs`) |
| `ctrl` | T2 | scenario and audit tests against the model (below) |
| whole stack | T2 | `intel_lpss_wasm_demo` (LPSS + DesignWare + EEPROM) builds for `wasm32-wasip1` and runs under wasmtime |

Tests: 4 unit tests (`src/`), and in `tests/`: `bringup` 11 (attach
identifies each function and writes nothing; an unknown type refused;
`init`'s reset, release and remap order; SPI DMA glue with and without
iDMA; bus master and MWI; the UART divider for 115200 and 230400 baud,
gated and latched; no divider on I2C; the XPS 9530 unity quirk; LTR
written once and cleared; suspend/resume restoring the block, a UART kept
out of reset; ACPI rows), `compose` 2 (above), `prop` 4, `audit` 2 (fence
and sync audits clean for all three functions, every access inside the
private block; surprise removal at every access of attach + `init` +
clock set/enable/read for I2C (7 accesses), UART and SPI: always `Gone` or
the clean result with no lost read), `send` 1. Model unit tests: 1.
**25 tests** in all.

* Kani: `scripts/kani.sh -p halos-intel-lpss` → **7 harnesses, 7 verified,
  0 failures**.
* The sweep shaped `init`: the LTR cache read reports `Gone` when either
  register reads all ones (the reserved bits read zero on a present
  function), so an I2C bring-up, which reads nothing after it, cannot end
  `Ok` with a lost read.

### The model (`halos-intel-lpss-model`)

BAR 0 of an LPSS function, generic over the host controller model behind
it (`LpssModel<F: sim::Device>`, `sim::FlatRegs` by default): the host
controller reads zero and ignores writes while held in reset; the
private block's divider latches M and N on `CLK_UPDATE` (which reads back
clear) and reports the resulting clock; reset lines, LTR, SSP glue,
remap, read-only capabilities, plain storage for the rest; the iDMA
window reads zero. Faults: reset lines stuck, `vanish`.

## Performance

Benchmarks (`benches/datapath.rs`: the divider computation for a baud
clock and a prescaled one, a rate change, the LTR encoding and update,
`init`) compile in the gate and have not been run. Nothing here is on a
data path: the block is touched at probe, on a clock change and across
suspend.

There are no control futures: nothing waits. `Controller<ZeroMmio>` is 72
bytes, `Saved` 256; both `Send + Sync` (`tests/send.rs`).

## Known gaps and deviations

* **Model-only**: no QEMU device, no hardware run.
* The iDMA 64 engine (`drivers/dma/idma64.c`) and the host controllers
  themselves are separate drivers; this crate only says where they are.
* Linux's ACPI quirk (`INT3446` on Dell Latitude 5285/7275, matched by
  DMI) is the caller's to apply: the crate has no DMI.
* Deviations from Linux: (1) an LTR tolerance of 32 768 µs or more is
  clamped to the largest the field holds (Linux ORs `val >> 5` in
  unmasked, spilling into the scale bits). (2) `init_pci` sets
  `PCI_COMMAND_INVALIDATE` unconditionally (`pci_try_set_mwi` checks the
  cache line size first). (3) `set_clock_rate` latches the new M/N with
  `CLK_UPDATE` when the clock is running; Linux's divider write leaves the
  update gate's bit as it read it.
* No runtime PM policy, no debugfs (the LTR and capabilities are
  accessors).
