//! Combined link/legacy interrupts and integrated DesignWare MSI banks.
//! linux: `pcie-exynos-rc.c` exynos_pcie_rc_enable_interrupts,
//! exynos_pcie_rc_msi_init, exynos_pcie_rc_irq_handler,
//! exynos_pcie_rc_register_separated_msi_vector and
//! exynos_pcie_rc_msi_post_process.
use crate::{
    Controller, Error, Invalid, Msi, MsiRange, Result, State,
    regs::{dbi as d, elbi as e},
    setup::read,
    wire::{BANKS, MSI_STRIDE, Root, group},
};
use hw::{Diag, Mmio, Reg, lifecycle::enter};

// All 32 bits in a vector register are implemented. An all-ones
// read is ambiguous until we also sample a register with reserved bits.
fn verify_msi(dbi: &impl Mmio, elbi: &impl Mmio, reg: Reg<u32>, wanted: u32) -> Result<()> {
    let got = dbi.read(reg);
    if got == u32::MAX {
        read(elbi, e::STATE)?;
    }
    if got != wanted {
        return Err(crate::Fault::Readback {
            offset: reg.offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

/// Bitmap of controller vectors. Bit numbers within a bank are relative
/// to its base, e.g. bank 1 bit 1 represents vector 33.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Pending {
    /// One word per bank.
    pub banks: [u32; BANKS],
}
impl Pending {
    /// Did the controller receive this message?
    #[must_use]
    pub const fn contains(self, vector: u8) -> bool {
        self.banks[(vector / 32) as usize] & (1 << (vector % 32)) != 0
    }
    /// Pending vectors in ascending order.
    pub fn vectors(&self) -> impl Iterator<Item = u8> + '_ {
        self.banks.iter().enumerate().flat_map(|(bank, &word)| {
            let mut left = word;
            core::iter::from_fn(move || {
                if left == 0 {
                    return None;
                }
                let next = left.trailing_zeros() as u8;
                left &= left - 1;
                Some(bank as u8 * 32 + next)
            })
        })
    }
}
/// Interrupt snapshot. Apply link faults in the owner before submitting
/// more configuration or endpoint work.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// INTx assertions, A through D, bits 0 through 3.
    pub intx: u8,
    /// Unexpected link loss.
    pub link_down: bool,
    /// A downstream request timed out.
    pub timeout: bool,
    /// Wake event on the combined line when bank lines are separate.
    pub wake: bool,
    /// Acknowledged MSI messages.
    pub msi: Pending,
}
impl Irq {
    /// Recovery is required before the next transfer.
    #[must_use]
    pub const fn fault(self) -> bool {
        self.link_down || self.timeout
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Stamp {
    owner: Root,
    link: u64,
    issued: u64,
}

/// Acknowledged main-line or bank interrupt for deferred dispatch.
/// Deliver once to [`Controller::on_capture`] on the same controller.
#[derive(Debug, PartialEq, Eq)]
#[must_use]
pub struct Capture {
    stamp: Stamp,
    events: Irq,
}

impl Capture {
    fn current(self, owner: Root, link: u64) -> Result<Option<(u64, Irq)>> {
        if self.stamp.owner != owner {
            return Err(Invalid::Msi.into());
        }
        Ok((self.stamp.link == link).then_some((self.stamp.issued, self.events)))
    }
}

/// Clonable ISR access. Keep handlers on a given line serialized. Do
/// not access an isolated or powered-off port.
#[derive(Clone)]
pub struct IrqHandle<M> {
    dbi: M,
    elbi: M,
    msi: Option<Msi>,
    stamp: Stamp,
}
impl<M: Mmio> IrqHandle<M> {
    /// Acknowledge and queue the combined line. Acquire this handle
    /// after starting the link and assigning all active vector ranges.
    pub fn capture(&self) -> Result<Capture> {
        Ok(Capture {
            stamp: self.stamp,
            events: self.take_irq()?,
        })
    }
    /// Acknowledge one split line under the same routing snapshot.
    pub fn capture_bank(&self, index: u8) -> Result<Capture> {
        Ok(Capture {
            stamp: self.stamp,
            events: Irq {
                msi: self.take_bank(index)?,
                ..Irq::default()
            },
        })
    }
    /// Acknowledge the main line. The PME turn-off ACK is polled by
    /// the owner and remains latched. With separate MSI lines a main
    /// MSI edge signals wake and leaves the vector pending.
    pub fn take_irq(&self) -> Result<Irq> {
        let primary = read(&self.elbi, e::IRQ0)?.without(e::Primary::PME_ACK);
        let faults = read(&self.elbi, e::IRQ1)?;
        let secondary = read(&self.elbi, e::IRQ2)?;
        self.elbi.write(e::IRQ0, primary);
        self.elbi.write(e::IRQ1, faults);
        self.elbi.write(e::IRQ2, secondary);
        let mut events = Irq {
            intx: (primary.get(e::Primary::INTA)
                | (primary.get(e::Primary::INTB) << 1)
                | (primary.get(e::Primary::INTC) << 2)
                | (primary.get(e::Primary::INTD) << 3)) as u8,
            link_down: faults.is_set(e::Faults::LINK_DOWN),
            timeout: secondary.is_set(e::Secondary::COMPLETION),
            ..Irq::default()
        };
        if let Some(msi) = self.msi
            && secondary.is_set(e::Secondary::MSI_RISE)
        {
            if msi.separate {
                events.wake = true;
            } else {
                for (i, word) in events
                    .msi
                    .banks
                    .iter_mut()
                    .take(usize::from(msi.banks))
                    .enumerate()
                {
                    *word = self.bank(i, true)?;
                }
            }
        }
        // Complete the ELBI acknowledgements before parent EOI.
        read(&self.elbi, e::STATE)?;
        Ok(events)
    }
    /// Acknowledge one independent MSI wire, leaving other banks untouched.
    pub fn take_bank(&self, index: u8) -> Result<Pending> {
        if !self
            .msi
            .is_some_and(|msi| msi.separate && index < msi.banks)
        {
            return Err(Invalid::Msi.into());
        }
        let mut result = Pending::default();
        result.banks[usize::from(index)] = self.bank(usize::from(index), false)?;
        Ok(result)
    }
    fn bank(&self, index: usize, rearm: bool) -> Result<u32> {
        let m = self.dbi.window(index * MSI_STRIDE);
        let status = m.read(d::MSI_STATUS);
        let enabled = m.read(d::MSI_ENABLE);
        let mask = m.read(d::MSI_MASK);
        // Every bit pattern is a legitimate 32-vector status, enable or mask.
        // Confirm presence using a register with reserved bits.
        if (status == u32::MAX || enabled == u32::MAX || mask == u32::MAX)
            && self.elbi.read(e::STATE).is_all_ones()
        {
            return Err(Error::Gone);
        }
        let active = status & enabled & !mask;
        if active != 0 {
            m.write(d::MSI_STATUS, active);
        }
        if rearm {
            // Edge-triggered route. Restore the exact caller mask.
            m.write(d::MSI_MASK, u32::MAX);
            m.write(d::MSI_MASK, mask);
            verify_msi(
                &self.dbi,
                &self.elbi,
                d::MSI_MASK.at(index, MSI_STRIDE),
                mask,
            )?;
        } else if active != 0 {
            // Flush the W1C. Another arrival may set the same bit.
            let pending = m.read(d::MSI_STATUS);
            if pending == u32::MAX {
                read(&self.elbi, e::STATE)?;
            }
        }
        Ok(active)
    }
}

pub(crate) struct Allocator {
    leases: [u32; BANKS],
    mask: [u32; BANKS],
    generation: u64,
    link: u64,
    issued: u64,
}
impl Allocator {
    pub(crate) const EMPTY: Self = Self {
        leases: [0; BANKS],
        mask: [u32::MAX; BANKS],
        generation: 0,
        link: 0,
        issued: 0,
    };
    pub(crate) fn restart(&mut self) {
        self.link = self.link.wrapping_add(1);
    }
    pub(crate) fn clear(&mut self) {
        *self = Self {
            generation: self.generation.wrapping_add(1),
            link: self.link.wrapping_add(1),
            ..Self::EMPTY
        };
    }
}
impl<M: Mmio> Controller<'_, M> {
    pub(crate) fn clear_interrupts(&self) -> Result<()> {
        let m = &self.w.elbi;
        m.write(e::IRQ0, read(m, e::IRQ0)?);
        m.write(e::IRQ1, read(m, e::IRQ1)?);
        m.write(e::IRQ2, read(m, e::IRQ2)?);
        Ok(())
    }
    pub(crate) fn init_interrupts(&self) -> Result<()> {
        let m = &self.w.elbi;
        let dbi = &self.w.dbi;
        let mut secondary = e::Secondary::COMPLETION.mask();
        let mut primary = 0;
        if let Some(msi) = self.cfg.msi {
            dbi.write(d::MSI_LOW, msi.address.0 as u32);
            dbi.write(d::MSI_HIGH, (msi.address.0 >> 32) as u32);
            verify_msi(dbi, m, d::MSI_LOW, msi.address.0 as u32)?;
            verify_msi(dbi, m, d::MSI_HIGH, (msi.address.0 >> 32) as u32)?;
            if !msi.separate {
                secondary |= e::Secondary::MSI_RISE.mask();
            }
            for i in 0..usize::from(msi.banks) {
                let bank = dbi.window(i * MSI_STRIDE);
                bank.write(d::MSI_MASK, u32::MAX);
                bank.write(d::MSI_STATUS, u32::MAX);
                bank.write(d::MSI_ENABLE, self.msi.leases[i]);
                bank.write(d::MSI_MASK, self.msi.mask[i]);
                verify_msi(dbi, m, d::MSI_ENABLE.at(i, MSI_STRIDE), self.msi.leases[i])?;
                verify_msi(dbi, m, d::MSI_MASK.at(i, MSI_STRIDE), self.msi.mask[i])?;
            }
        } else {
            primary = e::Primary::INTA.mask()
                | e::Primary::INTB.mask()
                | e::Primary::INTC.mask()
                | e::Primary::INTD.mask();
        }
        self.interrupts([primary, e::Faults::LINK_DOWN.mask(), secondary])
    }
    fn interrupts(&self, values: [u32; 3]) -> Result<()> {
        let m = &self.w.elbi;
        let registers = [e::IRQ0_EN, e::IRQ1_EN, e::IRQ2_EN];
        for (reg, value) in registers.into_iter().zip(values) {
            m.write(reg, value);
        }
        for (reg, value) in registers.into_iter().zip(values) {
            crate::setup::verify(m, reg, value, u32::MAX)?;
        }
        Ok(())
    }
    pub(crate) fn prepare_wake(&self) -> Result<()> {
        let m = &self.w.elbi;
        let primary = read(m, e::IRQ0)?;
        let faults = read(m, e::IRQ1)?;
        let secondary = read(m, e::IRQ2)?;
        let intx = e::Primary::INTA.mask()
            | e::Primary::INTB.mask()
            | e::Primary::INTC.mask()
            | e::Primary::INTD.mask();
        if faults.is_set(e::Faults::LINK_DOWN)
            || secondary.is_set(e::Secondary::COMPLETION)
            || self.cfg.msi.is_none() && primary.0 & intx != 0
            || self.cfg.msi.is_some_and(|v| !v.separate) && secondary.is_set(e::Secondary::MSI_RISE)
        {
            return Err(Invalid::Pending.into());
        }
        if let Some(msi) = self.cfg.msi {
            // linux: exynos_pcie_rc_suspend_noirq. Discard an old summary
            // edge only. Recheck level sources after the W1C so a racing
            // message either aborts sleep or produces a fresh wake edge.
            if msi.separate {
                m.write(e::IRQ2, e::Secondary(e::Secondary::MSI_RISE.mask()));
            }
            for i in 0..usize::from(msi.banks) {
                let pending = self.w.dbi.read(d::MSI_STATUS.at(i, MSI_STRIDE));
                if pending == u32::MAX {
                    read(&self.w.elbi, e::STATE)?;
                }
                if pending & self.msi.leases[i] & !self.msi.mask[i] != 0 {
                    return Err(Invalid::Pending.into());
                }
            }
        }
        Ok(())
    }
    pub(crate) fn disable_interrupts(&self, link_up: bool) -> Result<()> {
        self.interrupts([0; 3])?;
        // DBI access requires a live port. New training initializes
        // every bank before enabling the parent route.
        if link_up && let Some(msi) = self.cfg.msi {
            for i in 0..usize::from(msi.banks) {
                let bank = self.w.dbi.window(i * MSI_STRIDE);
                bank.write(d::MSI_MASK, u32::MAX);
                bank.write(d::MSI_ENABLE, 0);
                verify_msi(
                    &self.w.dbi,
                    &self.w.elbi,
                    d::MSI_MASK.at(i, MSI_STRIDE),
                    u32::MAX,
                )?;
                verify_msi(
                    &self.w.dbi,
                    &self.w.elbi,
                    d::MSI_ENABLE.at(i, MSI_STRIDE),
                    0,
                )?;
            }
        }
        Ok(())
    }
    fn owner(&self) -> Root {
        Root {
            port: self.cfg.port,
            viewport: self.cfg.config.base,
        }
    }
    /// Create the ISR view. It becomes usable when the provider enables
    /// [`crate::Resource::Irq`], and must be quiescent on its release.
    /// For deferred dispatch also refresh the handle after allocating
    /// new messages or restarting the link. Synchronize handlers before
    /// changing the routing. The raw accessors support immediate service.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            dbi: self.w.dbi.clone(),
            elbi: self.w.elbi.clone(),
            msi: self.cfg.msi,
            stamp: Stamp {
                owner: self.owner(),
                link: self.msi.link,
                issued: self.msi.issued,
            },
        }
    }
    /// Block access after a link or transaction fault. Quiesce the
    /// endpoint and call [`Self::recover`] or [`Self::stop`] separately.
    pub fn on_irq(&mut self, h: &(impl Diag + ?Sized), events: Irq) -> Result<()> {
        if !matches!(
            self.state,
            State::Running | State::Suspended | State::Failed
        ) || !self.powered
        {
            return Err(Invalid::State.into());
        }
        if events.fault() {
            enter(h, &mut self.state, State::Failed);
        }
        Ok(())
    }
    /// Apply a deferred interrupt. Pass all leases being serviced by
    /// this worker. Returned MSI bits belong to those leases. A lease
    /// assigned after the ISR handle was acquired receives nothing.
    /// Unrelated live leases in the same
    /// bank remain independent. No MMIO is performed.
    ///
    /// Returns `None` for a capture from an earlier link. A retained
    /// suspend preserves captures. Power-off, recovery and a full stop
    /// retire them, even if MSI assignments survive the restart. Service
    /// link faults before any other work. A fault blocks MSI dispatch.
    pub fn on_capture(
        &mut self,
        h: &(impl Diag + ?Sized),
        captured: Capture,
        leases: &[&MsiRange],
    ) -> Result<Option<Irq>> {
        let Some((issued, mut events)) = captured.current(self.owner(), self.msi.link)? else {
            return Ok(None);
        };
        self.on_irq(h, events)?;
        let mut live = Pending::default();
        if self.state != State::Failed {
            for lease in leases {
                let bank = self.owned(lease)?;
                live.banks[bank] |= lease.visible(issued);
            }
        }
        for (word, allowed) in events.msi.banks.iter_mut().zip(live.banks) {
            *word &= allowed;
        }
        Ok(Some(events))
    }
    /// Allocate a power-of-two set of messages. They start masked.
    /// Choose bank zero for the primary wire on a split controller.
    pub fn allocate_msi(&mut self, bank: u8, count: u8) -> Result<MsiRange> {
        self.running()?;
        if !count.is_power_of_two() || count > 32 {
            return Err(Invalid::Msi.into());
        }
        let used = *self.msi.leases.get(usize::from(bank)).ok_or(Invalid::Msi)?;
        let first = group(used, count).ok_or(Invalid::Full)?;
        self.reserve_msi(bank * 32 + first, count)
    }
    /// Reserve an exact aligned range, e.g. message 32 on a separate wire.
    pub fn reserve_msi(&mut self, first: u8, count: u8) -> Result<MsiRange> {
        self.running()?;
        let msi = self.cfg.msi.ok_or(Invalid::Msi)?;
        let bank = first / 32;
        if bank >= msi.banks
            || !count.is_power_of_two()
            || count > 32
            || !first.is_multiple_of(count)
        {
            return Err(Invalid::Msi.into());
        }
        let i = usize::from(bank);
        let range = MsiRange {
            target: msi.address,
            first,
            count,
            owner: self.owner(),
            issued: self.msi.issued.checked_add(1).ok_or(Invalid::Full)?,
            generation: self.msi.generation,
        };
        let bits = range.mask();
        if self.msi.leases[i] & bits != 0 {
            return Err(Invalid::Full.into());
        }
        read(&self.w.elbi, e::STATE)?;
        let m = self.w.dbi.window(i * MSI_STRIDE);
        let enable = self.msi.leases[i] | bits;
        self.commit_mask(i, self.msi.mask[i] | bits)?;
        m.write(d::MSI_STATUS, bits);
        m.write(d::MSI_ENABLE, enable);
        verify_msi(
            &self.w.dbi,
            &self.w.elbi,
            d::MSI_ENABLE.at(i, MSI_STRIDE),
            enable,
        )?;
        self.msi.leases[i] = enable;
        self.msi.mask[i] |= bits;
        self.msi.issued = range.issued;
        Ok(range)
    }
    fn owned(&self, range: &MsiRange) -> Result<usize> {
        let i = usize::from(range.bank());
        if self
            .cfg
            .msi
            .is_none_or(|m| m.address != range.target || range.bank() >= m.banks)
            || self.owner() != range.owner
            || self.msi.generation != range.generation
            || self.msi.leases[i] & range.mask() != range.mask()
        {
            return Err(Invalid::Msi.into());
        }
        Ok(i)
    }
    fn lease(&self, range: &MsiRange) -> Result<usize> {
        self.running()?;
        let i = self.owned(range)?;
        read(&self.w.elbi, e::STATE)?;
        Ok(i)
    }
    fn commit_mask(&self, index: usize, mask: u32) -> Result<()> {
        let reg = d::MSI_MASK.at(index, MSI_STRIDE);
        self.w.dbi.write(reg, mask);
        verify_msi(&self.w.dbi, &self.w.elbi, reg, mask)
    }
    /// Update individual mask bits within a lease, bit zero denoting
    /// message zero of that lease. Set bits mask, clear bits unmask.
    pub fn mask_msi(&mut self, range: &MsiRange, mask: u32) -> Result<()> {
        let i = self.lease(range)?;
        let new =
            (self.msi.mask[i] & !range.mask()) | ((mask << (range.first() % 32)) & range.mask());
        self.commit_mask(i, new)?;
        self.msi.mask[i] = new;
        Ok(())
    }
    /// Disable, acknowledge and return a range after the endpoint is
    /// quiescent and all corresponding interrupt handlers have completed.
    /// On failure no vectors are returned to the allocator. Use
    /// [`Self::try_release_msi`] to retain the range for a retry.
    pub fn release_msi(&mut self, range: MsiRange) -> Result<()> {
        self.try_release_msi(range).map_err(|(error, _)| error)
    }

    /// Return an isolated allocation, retaining the lease on any
    /// failure. After an unconfirmed mask or disable, keep the endpoint
    /// quiescent until a successful retry or a full controller stop.
    pub fn try_release_msi(
        &mut self,
        range: MsiRange,
    ) -> core::result::Result<(), (Error, MsiRange)> {
        self.release_vectors(&range).map_err(|error| (error, range))
    }
    fn release_vectors(&mut self, range: &MsiRange) -> Result<()> {
        let i = self.lease(range)?;
        let mask = self.msi.mask[i] | range.mask();
        let enable = self.msi.leases[i] & !range.mask();
        self.commit_mask(i, mask)?;
        let m = self.w.dbi.window(i * MSI_STRIDE);
        m.write(d::MSI_ENABLE, enable);
        m.write(d::MSI_STATUS, range.mask());
        verify_msi(
            &self.w.dbi,
            &self.w.elbi,
            d::MSI_ENABLE.at(i, MSI_STRIDE),
            enable,
        )?;
        self.msi.mask[i] = mask;
        self.msi.leases[i] = enable;
        Ok(())
    }
}
