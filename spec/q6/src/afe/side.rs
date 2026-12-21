//! AFE sidetone calibration and loopback. linux: afe_loopback,
//! afe_sidetone_iir, afe_sidetone and afe_sidetone_enable.
use super::{Port, config::words};
use crate::{Encoded, Error, Id, Layout, Result, wire::Writer};
/// Per-path Q13 gain.
pub const LOOPBACK_GAIN: Id = Id::new(0x0001_0205, 0x0001_0206);
/// Destination, mode and enable state.
pub const LOOPBACK_CONFIG: Id = Id::new(0x0001_0205, 0x0001_020b);
/// Standard AFE sidetone filter module.
pub const SIDETONE_FILTER: u32 = 0x0001_0202;

/// Caller-supplied sidetone biquad calibration. The coefficient block is opaque to the AFE host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Iir<'a> {
    /// Calibration module ID, normally [`SIDETONE_FILTER`].
    pub module: u32,
    /// Enable the filter.
    pub enabled: bool,
    /// Number of cascaded biquads, five through ten.
    pub stages: u16,
    /// Q13 gain applied before filtering.
    pub pregain: u16,
    /// Exactly 22 bytes per stage in calibration order, excluding word padding.
    pub coefficients: &'a [u8],
}

impl Iir<'_> {
    /// Required calibration bytes before the transport's word padding.
    pub const fn size(stages: u16) -> Result<usize> {
        if stages < 5 || stages > 10 {
            return Err(Error::Field);
        }
        Ok(stages as usize * 22)
    }
    pub(super) fn encode(self, src: Port, layout: Layout, dst: &mut [u8]) -> Result<Encoded> {
        if self.module == 0 {
            return Err(Error::Field);
        }
        if self.coefficients.len() != Self::size(self.stages)? {
            return Err(Error::Length);
        }
        src.target().inline(layout, dst, |w| {
            Id::new(self.module, 0x0001_0203)
                .record(layout, w, |w| w.u32(u32::from(self.enabled)))?;
            Id::new(self.module, 0x0001_0204).record(layout, w, |w| {
                words(w, &[self.stages, self.pregain])?;
                w.bytes(self.coefficients)?;
                w.pad()
            })
        })
    }
}
pub(super) fn path(w: &mut Writer<'_>, rx: Port, mode: u16, on: bool) -> Result<()> {
    w.u32(1)?;
    words(w, &[rx.id(), mode, u16::from(on), 0])
}
pub(super) fn sidetone(
    src: Port,
    layout: Layout,
    dst: &mut [u8],
    rx: Port,
    gain: u16,
    on: bool,
) -> Result<Encoded> {
    src.target().inline(layout, dst, |w| {
        LOOPBACK_GAIN.record(layout, w, |w| words(w, &[rx.id(), gain]))?;
        LOOPBACK_CONFIG.record(layout, w, |w| path(w, rx, 2, on))
    })
}

#[cfg(kani)]
#[kani::proof]
fn filter_byte_count() {
    let n: u16 = kani::any();
    if let Ok(bytes) = Iir::size(n) {
        let extent = bytes.next_multiple_of(4);
        assert!((5..=10).contains(&n));
        assert!(extent <= 224);
        assert_eq!(extent - bytes, if n & 1 == 0 { 0 } else { 2 });
    } else {
        assert!(!(5..=10).contains(&n));
    }
}
