//! Read-only module identification before selecting an image.
//!
//! linux: `dhd_custom_cis.c` cis_tuple_addr_ranges, read_otp_from_bp,
//! `siutils.c` si_backplane_access and `include/pcicfg.h`.
use super::{Controller, State, config, select};
use crate::{
    Error, Invalid, Result,
    regs::{CIS, config::CORE2_WIN},
    wire::cis::Module,
};
use hw::{Mmio, PciConfig};

// BCM4390 NCI module CIS, 0x1801115c..=0x180111b3.
const REGION: u32 = 0x1801_1000;

impl<M: Mmio> Controller<M> {
    /// Inspect the module's CIS between [`Self::prepare`] and
    /// [`Self::boot`]. Supply the mapped byte count of BAR0. This
    /// operation uses the fifth 4 KiB page and temporarily selects
    /// the read-only chip module records in CORE2_WIN.
    ///
    /// Returns None if no BCM4390 aperture is known for the detected
    /// chip or the records lack a usable pair. The host selects an
    /// authorized firmware and calibration from any identifiers it
    /// trusts. On a selector restore failure retry here or call
    /// [`Self::stop`] before attempting a download.
    pub fn module(&mut self, p: &impl PciConfig, bar0_bytes: usize) -> Result<Option<Module>> {
        if self.state != State::Halted {
            return Err(Invalid::State.into());
        }
        if self.detected.ok_or(Invalid::State)?.id != 0x4390 {
            return Ok(None);
        }
        if bar0_bytes < 0x5000 {
            return Err(Invalid::Config.into());
        }
        let saved = self.saved.as_mut().ok_or(Invalid::State)?;
        let prior = if let Some(v) = saved.secondary {
            v
        } else {
            let v = config(p, CORE2_WIN)?;
            saved.secondary = Some(v);
            v
        };
        let result = self.read_cis(p);
        if result == Err(Error::Gone) {
            return result;
        }
        select(p, CORE2_WIN, prior)?;
        self.saved.as_mut().ok_or(Invalid::State)?.secondary = None;
        result
    }
    pub(crate) fn module_pending(&self) -> bool {
        self.saved.is_some_and(|s| s.secondary.is_some())
    }
    fn read_cis(&self, p: &impl PciConfig) -> Result<Option<Module>> {
        select(p, CORE2_WIN, REGION)?;
        let mut bytes = [0; 88];
        for (i, word) in bytes.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let value = self.bar.read(CIS.at(i, 4));
            // Erased dwords are valid here. Distinguish removal
            // with a chipcommon access before considering the tuple.
            if value == u32::MAX {
                self.presence()?;
            }
            word.copy_from_slice(&value.to_le_bytes());
        }
        Module::parse(&bytes)
    }
}
