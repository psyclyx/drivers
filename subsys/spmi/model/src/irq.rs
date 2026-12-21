//! QPNP peripheral interrupt registers used over SPMI and I²C.
//! Keep simulated line sampling separate from the bus adapter and PIC.
use hw::error::Kind;
use spmi::{
    Data,
    irq::{EN_CLR, EN_SET, LATCHED_CLR, LATCHED_STS, PENDING_STS, RT_STS, SET_TYPE},
};

/// A single peripheral's eight interrupt inputs, before parent routing.
#[derive(Debug, Default)]
pub struct Interrupts {
    sense: [u8; 3],
    enabled: u8,
    latched: u8,
    levels: u8,
}
impl Interrupts {
    /// No lines selected, all masked.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            sense: [0; 3],
            enabled: 0,
            latched: 0,
            levels: 0,
        }
    }
    /// Sample raw levels, latching selected edges and asserted levels.
    pub fn input(&mut self, levels: u8) {
        let [edge, positive, negative] = self.sense;
        let changed = levels ^ self.levels;
        self.levels = levels;
        self.latched |= (changed | !edge) & ((levels & positive) | (!levels & negative));
    }
    /// Record short peripheral events or inject individual latches.
    pub fn latch(&mut self, mask: u8) {
        self.latched |= mask;
    }
    /// Read and consume all latches directly in a model without a PIC.
    pub fn take(&mut self) -> u8 {
        let old = core::mem::take(&mut self.latched);
        self.input(self.levels);
        old
    }
    /// Enabled lines.
    #[must_use]
    pub const fn enabled(&self) -> u8 {
        self.enabled
    }
    /// Active lines driving the parent.
    #[must_use]
    pub const fn pending(&self) -> u8 {
        self.latched & self.enabled
    }
    /// Read one byte, or return `None` for other peripheral registers.
    #[must_use]
    pub fn read(&self, reg: u8) -> Option<u8> {
        Some(match reg {
            RT_STS => self.levels,
            SET_TYPE..=0x13 => self.sense[usize::from(reg - SET_TYPE)],
            LATCHED_CLR | EN_CLR => 0,
            EN_SET => self.enabled,
            LATCHED_STS => self.latched,
            PENDING_STS => self.pending(),
            _ => return None,
        })
    }
    /// Accept a write to a programmable interrupt register. The bus
    /// resamples current input levels after each byte.
    pub fn write(&mut self, reg: u8, value: u8) -> bool {
        match reg {
            SET_TYPE..=0x13 => self.sense[usize::from(reg - SET_TYPE)] = value,
            LATCHED_CLR => self.latched &= !value,
            EN_SET => self.enabled |= value,
            EN_CLR => self.enabled &= !value,
            _ => return false,
        }
        true
    }
    /// An extended SPMI command within the interrupt block. Reserved
    /// bytes read as zero. Writes to read-only or reserved bytes are ignored.
    pub fn transfer(&mut self, off: u8, data: Data<'_>) -> Result<(), Kind> {
        if !(RT_STS..=PENDING_STS).contains(&off)
            || !spmi::fits(off, data.len())
            || data.len() > usize::from(PENDING_STS - off) + 1
        {
            return Err(Kind::Invalid);
        }
        match data {
            Data::Read(buf) => {
                for (i, b) in buf.iter_mut().enumerate() {
                    *b = self.read(off + i as u8).unwrap_or(0);
                }
            }
            Data::Write(buf) => {
                for (i, &b) in buf.iter().enumerate() {
                    if self.write(off + i as u8, b) {
                        self.input(self.levels);
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn masked_edges_and_persistent_levels() {
        let mut ic = Interrupts::new();
        ic.transfer(SET_TYPE, Data::Write(&[1, 3, 0])).unwrap();
        ic.input(3);
        assert_eq!(ic.read(LATCHED_STS), Some(3));
        assert_eq!(ic.pending(), 0);
        ic.transfer(LATCHED_CLR, Data::Write(&[3, 3])).unwrap();
        assert_eq!(ic.pending(), 2);
        ic.input(0);
        ic.input(1);
        assert_eq!(ic.pending(), 3);
        ic.transfer(EN_CLR, Data::Write(&[2])).unwrap();
        assert_eq!(ic.read(EN_SET), Some(1));
        assert_eq!(ic.pending(), 1);
        assert_eq!(ic.take(), 3);
        assert_eq!(ic.pending(), 0);
    }

    #[test]
    fn invalid_spans_leave_registers_alone() {
        let mut ic = Interrupts::new();
        for (off, len) in [
            (0, 1),
            (EN_SET, 0),
            (SET_TYPE, 9),
            (EN_SET, 6),
            (u8::MAX, 1),
        ] {
            assert_eq!(
                ic.transfer(off, Data::Write(&[0xff; 9][..len])),
                Err(Kind::Invalid)
            );
        }
        assert_eq!(ic.enabled(), 0);
        assert_eq!(ic.read(SET_TYPE), Some(0));
    }
}
