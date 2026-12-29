# halos-spi-nor (`spi_nor`)

What every SPI NOR flash says about itself and how a host talks to it, as
pure functions: the JEDEC JESD216 Serial Flash Discoverable Parameters
(SFDP) of Linux `drivers/mtd/spi-nor/sfdp.c`, the command set of
`include/linux/mtd/spi-nor.h`, and the read, page program and erase
command selection of `drivers/mtd/spi-nor/core.c`. `no_std`,
`#![forbid(unsafe_code)]`, no allocation, depends on `hw` only (for
`flags!`/`bitfield!`). A `spec` crate (cohesion pass 4 D1): one external
specification, usable by any SPI controller driver; `halos-intel-spi` is the
first user.

Why a `spec` crate and not a module of `halos-intel-spi`: SFDP and the
SPI NOR command set are one external specification (JESD216 plus the de
facto opcode set it documents), independent of any controller. Every
future SPI controller driver (PXA2xx/LPSS SPI, DesignWare SSI, Cadence
QSPI, a virtio-spi) needs the same parser and erase planner, and drivers
may not depend on each other.

## Scope

| Item | Linux |
|------|-------|
| `opcode::SPINOR_OP_*`, `SR_*`, `Sr` | `include/linux/mtd/spi-nor.h` |
| `opcode::{read,program,erase}_3to4` | `spi_nor_convert_3to4_read/_program/_erase` |
| `proto::{Proto, Hwcaps, ReadCmd, PpCmd}`, `select_read`, `select_pp` | `enum spi_nor_protocol`, `SNOR_HWCAPS_*`, `spi_nor_select_read`, `spi_nor_select_pp` |
| `sfdp::{Header, ParamHeader}`, `param_headers`, `select_bfpt`, `sfdp_size` | `struct sfdp_header`, `struct sfdp_parameter_header`, the header checks and BFPT revision choice of `spi_nor_parse_sfdp` |
| `sfdp::parse_bfpt` → `Params` (density, address bytes, fast reads 1-1-2..4-4-4 and 1-1-8/1-8-8, erase types, page size, QER → status register opcodes and QE mask, 4-byte address mode method, soft reset, 8D-8D-8D command extension and byte order) | `spi_nor_parse_bfpt` |
| `sfdp::apply_4bait` | `spi_nor_parse_4bait` |
| `sfdp::parse` (an image: header → latest BFPT → 4BAIT, failed optional tables rolled back) | `spi_nor_parse_sfdp` |
| `smpt::{detection, map_id, SectorMap::select, regions, apply}` | `spi_nor_get_map_in_use`, `spi_nor_init_non_uniform_erase_map`, `spi_nor_region_check_overlay` |
| `erase::{EraseType, EraseMap, Region}`, `from_types`, `sort_mask`, `select_uniform`, `find_best`, `Plan` | `spi_nor_set_erase_type`, the BFPT erase-type sort, `spi_nor_sort_erase_mask`, `spi_nor_select_uniform_erase` (`MTD_SPI_NOR_USE_4K_SECTORS`), `spi_nor_find_best_erase_type`, `spi_nor_init_erase_cmd_list` |

Reading the flash is the caller's: a controller driver issues RDSFDP and
the configuration-detection reads and hands the bytes over. The erase
planner yields one command at a time instead of building a list;
`Plan::check` walks a copy first, as Linux builds its list before
erasing anything.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `sfdp::ParamHeader` | T3 | Kani `param_header_roundtrip` (every 8 bytes); unit tests |
| `sfdp::density_bytes` | T3 | Kani `density_is_total` (every DWORD 2) |
| `sfdp::parse_bfpt`, `parse` | T1 | proptest `bfpt_decodes_what_was_encoded` against an encoder written field by field from JESD216's table (densities, address modes, six fast reads, four erase types, page size, QER, 9/16/20-dword revisions); W25Q128 unit test |
| `sfdp::SrOpcodes::for_qer` | T3 | Kani `qer_opcodes_are_consistent` (Linux's `WARN_ON` sanity check never fires, for every DWORD 15) |
| `sfdp::FourByteMode`, `ReadCmd::from_bfpt`, `smpt` field decodes | T3 | Kani `four_byte_mode_needs_both_bits`, `field_decodes_fit` |
| `sfdp::apply_4bait` | T1 | proptest `four_bait_in_an_image` (switches exactly when a read, a program and an erase qualify; read opcodes become their 4-byte forms; unchanged otherwise); unit test |
| `smpt` | T1 | proptest `sector_map_selects_and_tiles` (detection commands, several maps, id selection, regions tile the flash, `apply` keeps exactly the allowed types) |
| `erase::EraseMap::from_types` | T3 | Kani `erase_map_sorted_and_masked` (every DWORD 8/9: sorted ascending, BFPT indices kept, uniform mask = present types) |
| `erase::EraseMap::find_best` | T3 | Kani `find_best_is_the_largest_aligned_fit` (any sorted map of 2^8..2^24-byte types, any mask, address and length: the largest allowed, fitting, aligned type, or none only when none qualifies) |
| `erase::Plan` | T3 | Kani `plan_step_progresses`; proptest `plan_is_greedy_largest_aligned` against a greedy model; unit tests |
| `opcode` conversions | T3 | Kani `conversions_are_idempotent`; exhaustive unit test |
| `proto::select_read` | T3 | Kani `select_read_is_the_fastest` |

Counts: 10 unit tests, 4 proptests, 1 doctest; 10 Kani harnesses
(`scripts/kani.sh -p halos-spi-nor`, all successful). Model: 3 unit tests.

### The model (`halos-spi-nor-model`)

A software flash for controller models: a memory array with NOR program
semantics (bits only clear, page wrap) and aligned block erase, JEDEC ID,
status register 1 (`WIP` while busy, `WEL` consumed by a program or
erase), an opcode interpreter for software-sequencer and plain SPI
controller models, busy times under virtual time, and an SFDP image
(header, JESD216B BFPT, a 4BAIT for parts over 16 MiB) encoded from the
part's description independently of this crate's decoder.

## Performance

Everything is integer arithmetic over at most 20 dwords and four erase
types; the erase planner is O(1) per command. Not benchmarked: the flash
operations it plans take microseconds to milliseconds each.

## Known gaps

* Manufacturer tables and fixups (`flash_info`, `post_bfpt`,
  `post_sfdp`, `smpt_read_dummy`, `smpt_map_id`) are not here: SFDP only.
* xSPI Profile 1.0 and the SCCR maps are reported as present but not
  parsed (8D-8D-8D octal DTR setup).
* The status register block protection (`swp.c`: BP bits, TB, CMP) and
  OTP are not decoded.
* An erase-type exponent of 32 or more (which C's `1U <<` cannot hold) is
  treated as absent; two erase types of the same size keep BFPT order
  (Linux's `sort()` is not stable).
* An overlaid region larger than what is left to erase is erased with its
  aligned type rather than whole (Linux's `len -= cmd->size` would wrap).
