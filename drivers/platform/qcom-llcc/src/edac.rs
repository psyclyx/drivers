//! ECC errors of the tag and data RAMs. linux: drivers/edac/qcom_edac.c.
use crate::{Error, Fault, Result, regs};
use hw::{Mmio, Reg};

/// Errors of one kind in one RAM.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Errors {
    /// How many since the last clear.
    pub count: u8,
    /// Ways with an error, one bit each.
    pub ways: u16,
    /// Syndrome: eight words for data, six for tags, the rest zero.
    pub syndrome: [u32; 8],
}
/// One RAM of one bank.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ram {
    /// Single-bit errors. The data is right.
    pub corrected: Option<Errors>,
    /// Double-bit errors. The data is lost, Linux panics.
    pub uncorrected: Option<Errors>,
}
/// One bank.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Bank {
    /// Data RAM.
    pub data: Ram,
    /// Tag RAM.
    pub tag: Ram,
}
/// All banks at one time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Report<const N: usize>(pub [Bank; N]);
impl<const N: usize> Report<N> {
    /// Some data is lost.
    pub fn is_fatal(&self) -> bool {
        let lost = |b: &Bank| b.data.uncorrected.is_some() || b.tag.uncorrected.is_some();
        self.0.iter().any(lost)
    }
    /// Not this interrupt.
    pub fn is_empty(&self) -> bool {
        self.0.iter().all(|b| *b == Bank::default())
    }
}
struct Layout {
    status: Reg<u32>,
    ways: Reg<u32>,
    count: Reg<u32>,
    single: Reg<u32>,
    double: Reg<u32>,
    words: usize,
}
const DATA: Layout = Layout {
    status: regs::DRP_INTERRUPT_STATUS,
    ways: regs::DRP_ECC_ERROR_STATUS0,
    count: regs::DRP_ECC_ERROR_STATUS1,
    single: regs::DRP_ECC_SB_ERR_SYN0,
    double: regs::DRP_ECC_DB_ERR_SYN0,
    words: 8,
};
const TAG: Layout = Layout {
    status: regs::TRP_INTERRUPT_0_STATUS,
    ways: regs::TRP_ECC_ERROR_STATUS0,
    count: regs::TRP_ECC_ERROR_STATUS1,
    single: regs::TRP_ECC_SB_ERR_SYN0,
    double: regs::TRP_ECC_DB_ERR_SYN0,
    words: 6,
};
/// Count and ways of corrected (low ways, count from bit 16) and
/// uncorrected errors (high ways, count from bit 0).
#[must_use]
pub const fn decode(count: u32, ways: u32, double: bool) -> (u8, u16) {
    if double {
        (count as u8 & 0x1f, (ways >> 16) as u16)
    } else {
        ((count >> 16) as u8, ways as u16)
    }
}
fn ram(m: &impl Mmio, l: &Layout) -> Result<Ram> {
    let status = match m.read(l.status) {
        u32::MAX => return Err(Error::Gone),
        v => v,
    };
    let fetch = |double: bool| {
        let first = if double { l.double } else { l.single };
        let mut syndrome = [0; 8];
        for (i, word) in syndrome.iter_mut().take(l.words).enumerate() {
            *word = m.read(first.at(i, 4));
        }
        let (count, ways) = decode(m.read(l.count), m.read(l.ways), double);
        Errors {
            count,
            ways,
            syndrome,
        }
    };
    Ok(Ram {
        corrected: (status & 1 != 0).then(|| fetch(false)),
        uncorrected: (status & 2 != 0).then(|| fetch(true)),
    })
}
/// The ECC side of all banks. With the interrupt (level, high) call
/// [`Self::take_irq`] from the handler. Without it Linux polls each 5 s.
#[derive(Clone)]
pub struct Edac<M, const N: usize> {
    banks: [M; N],
    any: M,
}
impl<M: Mmio, const N: usize> Edac<M, N> {
    /// All banks in order, and the OR broadcast window.
    pub const fn new(banks: [M; N], any: M) -> Self {
        Self { banks, any }
    }
    /// Report each error from the first on. linux: qcom_llcc_core_setup.
    pub fn enable(&self) -> Result<()> {
        let banks = match self.banks.first().map(|b| b.read(regs::COMMON_STATUS0)) {
            Some(u32::MAX) => return Err(Error::Gone),
            v => v.unwrap_or(0) >> 28,
        };
        if banks as usize != N {
            return Err(Fault::Banks(banks as u8).into());
        }
        let m = &self.any;
        m.modify(regs::CMN_INTERRUPT_0_ENABLE, |v| v | 1);
        m.modify(regs::TRP_INTERRUPT_0_ENABLE, |v| v | 3);
        m.write(regs::DRP_ECC_ERROR_CFG, 1 << 24);
        m.modify(regs::CMN_INTERRUPT_0_ENABLE, |v| v | 1 << 6);
        m.write(regs::DRP_INTERRUPT_ENABLE, 3);
        match m.read(regs::CMN_INTERRUPT_0_ENABLE) {
            u32::MAX => Err(Error::Gone),
            _ => Ok(()),
        }
    }
    /// Read all banks, then clear what they showed.
    ///
    /// Linux clears through the broadcast window after each bank and so can
    /// lose the errors of the next ones. If a bank has single- and
    /// double-bit errors it reports only the first kind. This reports both.
    // linux: llcc_ecc_irq_handler, qcom_llcc_clear_error_status.
    pub fn take_irq(&self) -> Result<Report<N>> {
        let mut report = Report([Bank::default(); N]);
        for (bank, m) in report.0.iter_mut().zip(&self.banks) {
            *bank = Bank {
                data: ram(m, &DATA)?,
                tag: ram(m, &TAG)?,
            };
        }
        if report.0.iter().any(|b| b.data != Ram::default()) {
            self.any.write(regs::DRP_INTERRUPT_CLEAR, 3);
            self.any.write(regs::DRP_ECC_ERROR_CNTR_CLEAR, 3);
        }
        if report.0.iter().any(|b| b.tag != Ram::default()) {
            self.any.write(regs::TRP_INTERRUPT_0_CLEAR, 3);
            self.any.write(regs::TRP_ECC_ERROR_CNTR_CLEAR, 3);
        }
        // A bank that left in between gave ones for its syndrome.
        match self.any.read(regs::COMMON_HW_INFO) {
            u32::MAX => Err(Error::Gone),
            _ => Ok(report),
        }
    }
}
