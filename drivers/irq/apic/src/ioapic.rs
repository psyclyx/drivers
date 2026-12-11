//! The I/O APIC: an index/data register pair in front of the
//! identification registers and the redirection table, plus (version
//! 0x20 and later) an EOI register.
//!
//! | Here | Linux (`arch/x86/kernel/apic/io_apic.c`) |
//! |------|-------|
//! | [`IoApic::new`] | `mp_register_ioapic`: `bad_ioapic_register`, `io_apic_get_version`, `io_apic_get_redir_entries` |
//! | [`IoApic::read`], [`write`](IoApic::write) | `native_io_apic_read`, `io_apic_write` |
//! | [`IoApic::read_entry`], [`write_entry`](IoApic::write_entry), [`mask_entry`](IoApic::mask_entry) | `__ioapic_read_entry`, `__ioapic_write_entry` (high word first), `ioapic_mask_entry` (low word first) |
//! | [`IoApic::mask`], [`unmask`](IoApic::unmask) | `mask_ioapic_irq` (+ `io_apic_sync`), `unmask_ioapic_irq` |
//! | [`IoApic::eoi`] | `__eoi_ioapic_pin` |
//! | [`IoApic::clear_pin`], [`clear_all`](IoApic::clear_all) | `clear_IO_APIC_pin`, `clear_IO_APIC` |
//! | [`IoApic::find_extint`] | `enable_IO_APIC`'s ExtINT search |
//! | [`IoApic::is_active`] | `ioapic_irq_get_chip_state` / `io_apic_level_ack_pending` |
//! | [`IoApic::save`], [`mask_saved`](IoApic::mask_saved), [`restore`](IoApic::restore) | `save_ioapic_entries`, `mask_ioapic_entries`, `restore_ioapic_entries` |
//! | [`IoApic::set_id`] | `io_apic_unique_id`'s write-and-verify of register 0 |

use hw::{Diag, Mmio, log};

use crate::error::{Error, Fault, Invalid, Result, Unsupported};
use crate::regs::{
    IO_APIC_DATA, IO_APIC_EOI, IO_APIC_INDEX, IO_APIC_REG_ARB, IO_APIC_REG_ID, IO_APIC_REG_VERSION,
    IO_APIC_VERSION_EOI, IoApicReg00, IoApicReg01, Rte, io_apic_redtbl,
};
use crate::wire::rte::Route;
use crate::wire::{DeliveryMode, Trigger};

/// One I/O APIC.
///
/// Every method but [`set_id`](Self::set_id) takes `&self`: the only
/// software state is what attach read, and the register protocol is the
/// hardware's. That protocol is not atomic, and the caller provides the
/// exclusion Linux gets from `ioapic_lock`, **per I/O APIC**:
///
/// * every indirect access is an index write (`IOREGSEL`) followed by a
///   data access (`IOWIN`); two contexts interleaving those pairs read or
///   write each other's registers. Hold the exclusion across each call
///   ([`read`](Self::read), [`write`](Self::write) and everything built
///   on them);
/// * a redirection entry is two 32-bit halves: [`write_entry`](Self::write_entry),
///   [`mask`](Self::mask)/[`unmask`](Self::unmask) (read-modify-write of
///   the low half) and [`clear_pin`](Self::clear_pin) are sequences of
///   pairs, also under the exclusion;
/// * [`eoi`](Self::eoi) before version `0x20` has no EOI register and
///   simulates the EOI message (Linux `__eoi_ioapic_pin`): read the entry,
///   write it back masked and edge-triggered, then restore it. That
///   read-modify-write races with any other access to the same entry
///   (another CPU's `mask`, a second EOI), so on such a part it must run
///   under the same exclusion. From `0x20` on it is one store to
///   `IO_APIC_EOI` and needs none.
///
/// `&self` makes the requirement a documented invariant rather than a
/// `&mut` borrow the caller would have to defeat anyway to share one chip
/// between CPUs (an `IoApic` over a `Sync` register handle is `Sync`).
#[derive(Debug)]
pub struct IoApic<M: Mmio> {
    regs: M,
    id: u8,
    version: u8,
    entries: u8,
    gsi_base: u32,
    ext_dest_id: bool,
}

impl<M: Mmio> IoApic<M> {
    /// Attach the I/O APIC whose register window is `regs` and whose first
    /// pin is GSI `gsi_base` (from the MADT). `ext_dest_id` allows APIC
    /// IDs up to `0x7fff` in entries (a hypervisor's
    /// `msi_ext_dest_id()`). Reads registers 0-2 and writes only the
    /// index.
    ///
    /// `Error::Gone` when the version register reads all ones
    /// (`bad_ioapic_register`: "registers return all ones, skipping!",
    /// there for all three).
    pub fn new(regs: M, gsi_base: u32, ext_dest_id: bool) -> Result<Self> {
        let mut io = Self {
            regs,
            id: 0,
            version: 0,
            entries: 0,
            gsi_base,
            ext_dest_id,
        };
        let r0 = io.read(IO_APIC_REG_ID);
        let r1 = io.read(IO_APIC_REG_VERSION);
        // Read as `bad_ioapic_register` reads it; only the version decides.
        let _ = io.read(IO_APIC_REG_ARB);
        // Linux skips the I/O APIC only when all three read all ones; the
        // version register alone suffices (bits 8..15 and 24..31 are
        // reserved and read zero), and catches a window that left between
        // the reads, which would otherwise attach with 256 entries.
        if r1 == u32::MAX {
            return Err(Error::Gone);
        }
        let r1 = IoApicReg01(r1);
        io.id = IoApicReg00(r0).get(IoApicReg00::ID) as u8;
        io.version = r1.get(IoApicReg01::VERSION) as u8;
        // "The register returns the maximum index redir index supported,
        // which is one less than the total number of redir entries."
        io.entries = (r1.get(IoApicReg01::ENTRIES) as u8).saturating_add(1);
        Ok(io)
    }

    /// The ID read at attach (or set by [`set_id`](Self::set_id)).
    pub const fn id(&self) -> u8 {
        self.id
    }
    /// `io_apic_get_version`.
    pub const fn version(&self) -> u8 {
        self.version
    }
    /// Redirection entries (`io_apic_get_redir_entries`). An 8-bit field
    /// plus one can be 256, which saturates here at 255 pins addressable
    /// by `u8`; real parts have 24 to 120.
    pub const fn entries(&self) -> u8 {
        self.entries
    }
    /// Has the EOI register (`mpc_ioapic_ver >= 0x20`).
    pub const fn has_eoi_register(&self) -> bool {
        self.version >= IO_APIC_VERSION_EOI
    }
    /// First GSI.
    pub const fn gsi_base(&self) -> u32 {
        self.gsi_base
    }
    /// Last GSI (`gsi_end`).
    pub const fn gsi_end(&self) -> u32 {
        self.gsi_base + self.entries as u32 - 1
    }
    /// `mp_find_ioapic_pin`: the pin of `gsi`, if it is ours.
    #[must_use]
    pub const fn pin_of(&self, gsi: u32) -> Option<u8> {
        if gsi >= self.gsi_base && gsi <= self.gsi_end() {
            Some((gsi - self.gsi_base) as u8)
        } else {
            None
        }
    }
    /// The register window.
    pub const fn mmio(&self) -> &M {
        &self.regs
    }

    /// `native_io_apic_read`: write the index, read the data window.
    #[inline]
    pub fn read(&self, reg: u32) -> u32 {
        self.regs.write(IO_APIC_INDEX, reg);
        self.regs.read(IO_APIC_DATA)
    }
    /// [`read`](Self::read) of a register with reserved bits that read zero
    /// on a live I/O APIC (the low word of an entry: bits 17..31; the ID
    /// and version registers): all ones is `Error::Gone`.
    #[inline]
    fn read_live(&self, reg: u32) -> Result<u32> {
        let v = self.read(reg);
        if v == u32::MAX {
            Err(Error::Gone)
        } else {
            Ok(v)
        }
    }
    /// `io_apic_write`.
    #[inline]
    pub fn write(&self, reg: u32, value: u32) {
        self.regs.write(IO_APIC_INDEX, reg);
        self.regs.write(IO_APIC_DATA, value);
    }

    #[inline]
    fn check(&self, pin: u8) -> Result<()> {
        if pin >= self.entries {
            Err(Invalid::Pin {
                pin,
                entries: self.entries,
            }
            .into())
        } else {
            Ok(())
        }
    }

    /// `__ioapic_read_entry`: low word, then high word. A low word of all
    /// ones (its bits 17..31 are reserved) is `Error::Gone`: decoded, it
    /// would be a masked level ExtINT entry with remote IRR set, which
    /// `clear_pin` reports as a stuck IRR.
    pub fn read_entry(&self, pin: u8) -> Result<Rte> {
        self.check(pin)?;
        let w1 = self.read_live(io_apic_redtbl(pin))?;
        let w2 = self.read(io_apic_redtbl(pin) + 1);
        Ok(Rte::from_words(w1, w2))
    }

    /// `__ioapic_write_entry`: "we need to write the high word first! If
    /// the mask bit in the low word is clear, we will enable the
    /// interrupt, and we need to make sure the entry is fully populated
    /// before that happens."
    pub fn write_entry(&self, pin: u8, e: Rte) -> Result<()> {
        self.check(pin)?;
        self.write(io_apic_redtbl(pin) + 1, e.w2());
        self.write(io_apic_redtbl(pin), e.w1());
        Ok(())
    }

    /// `ioapic_mask_entry`: an all-zero masked entry, low word first "in
    /// order to set the mask bit before we change the high bits".
    pub fn mask_entry(&self, pin: u8) -> Result<()> {
        self.check(pin)?;
        let e = Rte(0).with(Rte::MASKED, 1);
        self.write(io_apic_redtbl(pin), e.w1());
        self.write(io_apic_redtbl(pin) + 1, e.w2());
        Ok(())
    }

    /// Program `pin` from a typed route (`ioapic_configure_entry`).
    pub fn set_route(&self, pin: u8, route: Route) -> Result<()> {
        let e = route.encode(self.ext_dest_id).ok_or(
            if matches!(route.mode, DeliveryMode::StartUp | DeliveryMode::RemoteRead) {
                Error::Invalid(Invalid::DeliveryMode)
            } else {
                Error::Invalid(Invalid::Dest { id: route.dest })
            },
        )?;
        self.write_entry(pin, e)
    }

    /// The route `pin` holds.
    pub fn route(&self, pin: u8) -> Result<Route> {
        Ok(Route::decode(self.read_entry(pin)?))
    }

    /// `mask_ioapic_irq`: set the mask in the low word, then
    /// `io_apic_sync` ("Synchronize the IO-APIC and the CPU by doing a
    /// dummy read"). Linux writes its cached low word; here the low word
    /// is read first (one more index/data pair).
    pub fn mask(&self, pin: u8) -> Result<()> {
        self.check(pin)?;
        let reg = io_apic_redtbl(pin);
        let w1 = self.read_live(reg)?;
        self.write(reg, w1 | Rte::MASKED.mask() as u32);
        let _ = self.regs.read(IO_APIC_DATA);
        Ok(())
    }

    /// `unmask_ioapic_irq`: clear the mask in the low word.
    pub fn unmask(&self, pin: u8) -> Result<()> {
        self.check(pin)?;
        let reg = io_apic_redtbl(pin);
        let w1 = self.read_live(reg)?;
        self.write(reg, w1 & !(Rte::MASKED.mask() as u32));
        Ok(())
    }

    /// `__eoi_ioapic_pin`: end a level-triggered interrupt at the I/O
    /// APIC, clearing remote IRR. Version 0x20+: write the vector to the
    /// EOI register. Older ("simulate the EOI message manually"): rewrite
    /// the entry masked and edge-triggered, then restore it: a
    /// read-modify-write that needs the caller's per-I/O-APIC exclusion
    /// (see the [type docs](Self)).
    pub fn eoi(&self, pin: u8, vector: u8) -> Result<()> {
        if self.has_eoi_register() {
            self.regs.write(IO_APIC_EOI, u32::from(vector));
            return Ok(());
        }
        let entry = self.read_entry(pin)?;
        let edge = entry.with(Rte::MASKED, 1).with(Rte::IS_LEVEL, 0);
        self.write_entry(pin, edge)?;
        self.write_entry(pin, entry)
    }

    /// `ioapic_irq_get_chip_state(IRQCHIP_STATE_ACTIVE)`: remote IRR set
    /// on a level-triggered entry ("The remote IRR is only valid in level
    /// trigger mode").
    pub fn is_active(&self, pin: u8) -> Result<bool> {
        self.check(pin)?;
        let e = Rte(u64::from(self.read_live(io_apic_redtbl(pin))?));
        Ok(e.is_set(Rte::IRR) && e.is_set(Rte::IS_LEVEL))
    }

    /// `clear_IO_APIC_pin`: leave `pin` masked and empty. SMI entries are
    /// left alone. A level entry with remote IRR set gets an EOI first
    /// (switched to level if needed: "Explicit EOI doesn't clear the
    /// remote-IRR if the trigger mode is not set to level"). A remote IRR
    /// that survives is [`Fault::RemoteIrrStuck`] ("Unable to reset IRR").
    pub fn clear_pin(&self, pin: u8) -> Result<()> {
        let mut e = self.read_entry(pin)?;
        if DeliveryMode::from_bits(e.get(Rte::DELIVERY_MODE) as u32) == DeliveryMode::Smi {
            return Ok(());
        }
        if !e.is_set(Rte::MASKED) {
            e = e.with(Rte::MASKED, 1);
            self.write_entry(pin, e)?;
            e = self.read_entry(pin)?;
        }
        if e.is_set(Rte::IRR) {
            if !e.is_set(Rte::IS_LEVEL) {
                e = e.with(Rte::IS_LEVEL, 1);
                self.write_entry(pin, e)?;
            }
            self.eoi(pin, e.get(Rte::VECTOR) as u8)?;
        }
        self.mask_entry(pin)?;
        if self.read_entry(pin)?.is_set(Rte::IRR) {
            return Err(Fault::RemoteIrrStuck { pin }.into());
        }
        Ok(())
    }

    /// `clear_IO_APIC`: [`clear_pin`](Self::clear_pin) on every pin; every
    /// pin is attempted, each failure is logged as Linux logs it ("Unable
    /// to reset IRR for apic .., pin .."), the first is returned.
    pub fn clear_all<H: Diag>(&self, hal: &H) -> Result<()> {
        let mut first = Ok(());
        for pin in 0..self.entries {
            let r = self.clear_pin(pin);
            if let Err(e) = r {
                log!(hal, Error, "I/O APIC {}: {e}", self.id);
            }
            if first.is_ok() {
                first = r;
            }
        }
        first
    }

    /// `enable_IO_APIC`'s search: the first unmasked ExtINT entry, where
    /// firmware wired the 8259 (`ioapic_i8259.pin`).
    pub fn find_extint(&self) -> Option<u8> {
        (0..self.entries).find(|&pin| {
            self.read_entry(pin).is_ok_and(|e| {
                !e.is_set(Rte::MASKED)
                    && DeliveryMode::from_bits(e.get(Rte::DELIVERY_MODE) as u32)
                        == DeliveryMode::ExtInt
            })
        })
    }

    /// `native_restore_boot_irq_mode`: put the 8259's pin back into
    /// virtual-wire mode, ExtINT to the boot CPU, before handing the
    /// machine back (pair with
    /// [`LocalApic::disconnect`](crate::LocalApic::disconnect)`(true)`).
    pub fn restore_virtual_wire(&self, pin: u8, boot_apic_id: u32) -> Result<()> {
        self.set_route(pin, Route::virtual_wire(boot_apic_id))
    }

    /// `save_ioapic_entries`: every entry into `out`.
    pub fn save(&self, out: &mut [Rte]) -> Result<()> {
        let n = usize::from(self.entries);
        if out.len() < n {
            return Err(Invalid::BufferTooSmall {
                need: n,
                have: out.len(),
            }
            .into());
        }
        for (pin, slot) in out.iter_mut().take(n).enumerate() {
            *slot = self.read_entry(pin as u8)?;
        }
        Ok(())
    }

    /// `mask_ioapic_entries`: write back, masked, every saved entry that
    /// was unmasked.
    pub fn mask_saved(&self, saved: &[Rte]) -> Result<()> {
        for (pin, e) in saved.iter().take(usize::from(self.entries)).enumerate() {
            if !e.is_set(Rte::MASKED) {
                self.write_entry(pin as u8, e.with(Rte::MASKED, 1))?;
            }
        }
        Ok(())
    }

    /// `restore_ioapic_entries`.
    pub fn restore(&self, saved: &[Rte]) -> Result<()> {
        let n = usize::from(self.entries);
        if saved.len() < n {
            return Err(Invalid::BufferTooSmall {
                need: n,
                have: saved.len(),
            }
            .into());
        }
        for (pin, e) in saved.iter().take(n).enumerate() {
            self.write_entry(pin as u8, *e)?;
        }
        Ok(())
    }

    /// Write `ID` into register 0 and read it back (`io_apic_unique_id`;
    /// "Sanity check"). The choice of ID among the system's is the
    /// caller's.
    pub fn set_id(&mut self, id: u8) -> Result<()> {
        let r0 = IoApicReg00(self.read_live(IO_APIC_REG_ID)?);
        if r0.get(IoApicReg00::ID) == u32::from(id) {
            self.id = id;
            return Ok(());
        }
        self.write(IO_APIC_REG_ID, r0.with(IoApicReg00::ID, u32::from(id)).0);
        let back = IoApicReg00(self.read_live(IO_APIC_REG_ID)?);
        if back.get(IoApicReg00::ID) != u32::from(id) {
            return Err(Unsupported::IoApicIdFixed.into());
        }
        self.id = id;
        Ok(())
    }

    /// Route GSI `gsi` (one of ours) to `vector` on APIC `dest`, fixed,
    /// physical, with `trigger`/`polarity` from the MADT (or
    /// [`inti::PCI_DEFAULT`](crate::wire::inti::PCI_DEFAULT)), masked
    /// when level-triggered as Linux preconfigures it. Returns the pin.
    pub fn route_gsi(
        &self,
        gsi: u32,
        vector: u8,
        dest: u32,
        trigger: Trigger,
        polarity: crate::wire::Polarity,
    ) -> Result<u8> {
        let pin = self.pin_of(gsi).ok_or(Invalid::Pin {
            pin: gsi.min(255) as u8,
            entries: self.entries,
        })?;
        self.set_route(pin, Route::fixed(vector, dest, trigger, polarity))?;
        Ok(pin)
    }

    /// Give the register window back.
    pub fn into_mmio(self) -> M {
        self.regs
    }
}
