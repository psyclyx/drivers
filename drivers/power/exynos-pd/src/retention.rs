//! Context retention. linux: pmucal_rae_save_seq and pmucal_rae_restore_seq.
//! Cursor progress is stored at section boundaries, including individual
//! lock waits. Resuming a cancelled restore never reapplies earlier PLLs.
use crate::{
    Banks, Domain, Fault, Invalid, Result, Unit, Wait,
    error::access,
    mapping::control,
    regs::{PLL_ENABLE, PLL_STABLE, SYSTEM_CTRL},
};
use hw::{Bound, Diag, Mmio, Reg, Sleep, wait};
use syscon::Syscon;
#[derive(Clone, Copy)]
enum Action {
    Save,
    Sample,
    Conditional { status: Reg<u32>, bit: u16 },
    Lock,
    Select,
}
#[derive(Clone, Copy)]
pub(crate) struct Section {
    pub(crate) unit: Unit,
    regs: &'static [u16],
    action: Action,
}
impl Section {
    const fn words(self) -> usize {
        match self.action {
            Action::Lock | Action::Select => 0,
            _ => self.regs.len(),
        }
    }
}
pub(crate) const fn words(list: &[Section]) -> usize {
    let mut total = 0;
    let mut i = 0;
    while i < list.len() {
        total += list[i].words();
        i += 1;
    }
    total
}
pub(crate) const fn save(unit: Unit, regs: &'static [u16]) -> Section {
    Section {
        unit,
        regs,
        action: Action::Save,
    }
}
pub(crate) const fn sample(unit: Unit, regs: &'static [u16]) -> Section {
    Section {
        unit,
        regs,
        action: Action::Sample,
    }
}
pub(crate) const fn when_on(unit: Unit, regs: &'static [u16], offset: usize, index: u8) -> Section {
    Section {
        unit,
        regs,
        action: Action::Conditional {
            status: Reg::new(offset),
            bit: 1 << index,
        },
    }
}
pub(crate) const fn lock(unit: Unit, regs: &'static [u16]) -> Section {
    Section {
        unit,
        regs,
        action: Action::Lock,
    }
}
pub(crate) const fn select(unit: Unit, regs: &'static [u16]) -> Section {
    Section {
        unit,
        regs,
        action: Action::Select,
    }
}
pub(crate) struct Image<'a> {
    data: &'a mut [u32],
    domain: Option<Domain>,
    conditional: u16,
    captured: bool,
    section: usize,
    word: usize,
    subindex: usize,
}
impl<'a> Image<'a> {
    pub(crate) fn new(
        data: &'a mut [u32],
        required: usize,
        domain: Option<Domain>,
    ) -> Result<Self> {
        if data.len() < required {
            return Err(Invalid::Storage(required).into());
        }
        Ok(Self {
            data,
            domain,
            conditional: 0,
            captured: false,
            section: 0,
            word: 0,
            subindex: 0,
        })
    }
    // Retention words can legitimately be all ones. Check the owning
    // PMU status before publishing an image or advancing past a write
    // sequence. A failed check leaves the whole section available to retry.
    fn check(&self, p: &impl Syscon) -> Result<()> {
        if let Some(domain) = self.domain {
            if p.status(domain.status()).map_err(access)? & 1 == 0 {
                return Err(Fault::Changed.into());
            }
        } else {
            p.status(SYSTEM_CTRL).map_err(access)?;
        }
        Ok(())
    }

    pub(crate) fn capture(
        &mut self,
        list: &[Section],
        banks: &Banks<'_, impl Mmio>,
        p: &impl Syscon,
    ) -> Result<()> {
        let required = words(list);
        if self.data.len() < required {
            return Err(Invalid::Storage(required).into());
        }
        self.captured = false;
        self.conditional = 0;
        self.section = 0;
        self.word = 0;
        self.subindex = 0;
        let mut offset = 0;
        for s in list {
            let n = s.words();
            if n == 0 {
                continue;
            }
            if let Action::Conditional { status, bit } = s.action {
                if p.status(status).map_err(access)? & 1 == 0 {
                    offset += n;
                    continue;
                }
                self.conditional |= bit;
            }
            let m = banks.get(s.unit)?;
            for &reg in s.regs {
                // Clock gating masks and diagnostic payloads may contain all ones.
                self.data[offset] = m.read32(usize::from(reg));
                offset += 1;
            }
        }
        if self.domain.is_some() || !list.is_empty() {
            self.check(p)?;
        }
        self.captured = true;
        Ok(())
    }
    pub(crate) fn get(&self, list: &[Section], unit: Unit, reg: Reg<u32>) -> Option<u32> {
        if !self.captured {
            return None;
        }
        let mut offset = 0;
        for s in list {
            if s.unit == unit
                && s.words() != 0
                && let Some(i) = s.regs.iter().position(|&r| usize::from(r) == reg.offset)
            {
                if let Action::Conditional { bit, .. } = s.action
                    && self.conditional & bit == 0
                {
                    return None;
                }
                return self.data.get(offset + i).copied();
            }
            offset += s.words();
        }
        None
    }
    pub(crate) async fn restore<H: Sleep + Diag + ?Sized>(
        &mut self,
        list: &[Section],
        banks: &Banks<'_, impl Mmio>,
        p: &impl Syscon,
        h: &H,
        bound: Bound,
    ) -> Result<()> {
        while let Some(&s) = list.get(self.section) {
            let m = banks.get(s.unit)?;
            let index = self.word;
            match s.action {
                Action::Save | Action::Conditional { .. } => {
                    let enabled = match s.action {
                        Action::Conditional { bit, status } => {
                            self.conditional & bit != 0
                                && p.status(status).map_err(access)? & 1 != 0
                        }
                        _ => true,
                    };
                    if self.captured && enabled {
                        for (i, &reg) in s.regs.iter().enumerate() {
                            m.write32(usize::from(reg), self.data[index + i]);
                        }
                        self.check(p)?;
                    }
                }
                Action::Sample => {}
                Action::Select => {
                    for &reg in s.regs {
                        banks.update(s.unit, Reg::new(usize::from(reg)), 16, 16)?;
                    }
                    self.check(p)?;
                }
                Action::Lock => {
                    while let Some(&reg) = s.regs.get(self.subindex) {
                        let r = Reg::new(usize::from(reg));
                        // CHECK_SKIP immediately precedes each WAIT.
                        if control(m, r)? & PLL_ENABLE != 0 {
                            wait::bit(h, Wait::Lock, m, r, PLL_STABLE, true, bound).await?;
                        }
                        self.subindex += 1;
                    }
                }
            }
            self.section += 1;
            self.word += s.words();
            self.subindex = 0;
        }
        Ok(())
    }
    pub(crate) fn discard(&mut self) {
        self.captured = false;
        self.section = 0;
        self.word = 0;
        self.subindex = 0;
    }
}
