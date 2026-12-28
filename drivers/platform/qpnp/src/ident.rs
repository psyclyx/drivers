//! Unique identity of a PMIC die. linux: soc/qcom/qcom-pmic-ecid.c.
use crate::{Result, error::bus};
use core::fmt;
use hw::{Diag, Sleep};
use spmi::{MAX_BYTES, Peripheral, Spmi};

const ECID: u8 = 0xf3;

/// Twelve ECID bytes in register order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Ecid(pub [u8; 12]);
impl Ecid {
    /// Read the identity from the REVID page of a PMIC (page 1).
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        revid: Peripheral,
    ) -> Result<Self> {
        let mut out = [0; 12];
        for (i, chunk) in out.chunks_mut(MAX_BYTES).enumerate() {
            revid
                .read(b, h, ECID + (i * MAX_BYTES) as u8, chunk)
                .await
                .map_err(bus)?;
        }
        Ok(Self(out))
    }
}
/// The form Linux exports: `0x` and 24 digits, first register first.
impl fmt::Display for Ecid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("0x")?;
        self.0.iter().try_for_each(|b| write!(f, "{b:02x}"))
    }
}
