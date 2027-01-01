# halos-acpi (`acpi`)

The ACPI tables that are plain data, read from byte slices: `no_std`, no
dependencies, `#![forbid(unsafe_code)]`, no allocation. Finding the RSDP
(from UEFI's configuration table or the handover of a loader) and mapping
the physical memory of a table stay with the caller.

## Scope

| Item | Linux |
|------|-------|
| `Rsdp`: both checksums, the address of the XSDT or RSDT | `acpi_tb_validate_rsdp`, `acpi_tb_parse_root_table` |
| `Table`: the common header, its length and checksum; `Table::entries` of an XSDT or RSDT | `acpi_tb_verify_checksum`, `acpi_tb_parse_root_table` |
| `madt`: local APICs and x2APICs, I/O APICs, interrupt overrides, NMI lines | `arch/x86/kernel/acpi/boot.c` |
| `mcfg`: ECAM windows | `drivers/acpi/pci_mcfg.c` |
| `hpet`, `fadt` (SCI, PM timer, reset register, boot flags) | `acpi_parse_hpet`, `acpi_parse_fadt` |
| `tpm2`: start method, control area, event log area | `drivers/char/tpm/{tpm_tis,tpm_crb}.c`, `eventlog/acpi.c` |

DMAR and IVRS are read by `halos-intel-iommu` and `halos-amd-iommu`.

## Verification

T1: unit tests on tables laid out by hand from the specification, and
proptests that any bytes end in a value or an error.

## Known gaps

No AML, so nothing that only the DSDT says: devices without PCI or a
table of their own, `_PRT` interrupt routing, `_CRS`, batteries, sleep.
No SRAT, SLIT, BGRT, DBG2 or SPCR.
