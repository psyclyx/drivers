//! Linux gs-chipid.c. Read calibration bytes without widening them
//! into adjacent words. The product is the presence sentinel.
use crate::{
    Error, Fault, Identity, Invalid, Product, Result, Unsupported,
    regs::{AP_HW_TUNE, ASV_TABLE, CHIPID_REV, DVFS_VERSION, HPM_ASV, PRODUCT_ID, UNIQUE_ID},
    wire,
};
use hw::{Diag, Mmio, Sleep};
/// Physical mapping and optional product restriction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Number of mapped bytes.
    pub span: u32,
    /// Reject a different product even if it has a supported layout.
    pub expected: Option<Product>,
}
impl Config {
    /// Minimum aperture covering every documented field.
    pub const FULL: Self = Self {
        span: 0xc320,
        expected: None,
    };
}
/// Shared read-only CHIPID window.
pub struct Controller<M> {
    m: M,
    cfg: Config,
}
impl<M: Mmio> Controller<M> {
    /// Require the product register without touching hardware.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if cfg.span < 4 {
            return Err(Invalid::Range.into());
        }
        Ok(Self { m, cfg })
    }
    fn check(&self, offset: u32, n: usize) -> Result<()> {
        if wire::readable(self.cfg.span, offset, n) {
            Ok(())
        } else {
            Err(Invalid::Range.into())
        }
    }
    fn begin(&self) -> Result<u32> {
        let value = self.m.read(PRODUCT_ID);
        let chip = Product::decode(value)?;
        if self.cfg.expected.is_some_and(|p| p != chip) {
            return Err(Unsupported::Product(chip as u32).into());
        }
        Ok(value)
    }
    fn end(&self, old: u32) -> Result<()> {
        match self.m.read(PRODUCT_ID) {
            u32::MAX => Err(Error::Gone),
            v if v != old => Err(Fault::Changed.into()),
            _ => Ok(()),
        }
    }
    /// Decode the variant, major/minor stepping, packaging and DVFS version.
    pub fn identify(&self) -> Result<Identity> {
        self.check(DVFS_VERSION.offset as u32, 1)?;
        let id = self.begin()?;
        let info = Identity::decode(id, self.m.read(CHIPID_REV), self.m.read(DVFS_VERSION))?;
        self.end(id)?;
        Ok(info)
    }
    /// Explicitly read the unique ID. An all-ones payload is valid.
    pub fn unique_id(&self) -> Result<u64> {
        self.check(4, 8)?;
        let id = self.begin()?;
        let lo = u64::from(self.m.read(UNIQUE_ID));
        let hi = u64::from(self.m.read(UNIQUE_ID.at(1, 4)));
        self.end(id)?;
        Ok(hi << 32 | lo)
    }
    fn bytes(&self, offset: usize, out: &mut [u8]) {
        for (i, byte) in out.iter_mut().enumerate() {
            *byte = self.m.read8(offset + i);
        }
    }
    /// Read a single contiguous identity or calibration region.
    pub fn read(&self, offset: u32, out: &mut [u8]) -> Result<()> {
        self.check(offset, out.len())?;
        if out.is_empty() {
            return Ok(());
        }
        let id = self.begin()?;
        self.bytes(offset as usize, out);
        self.end(id)
    }
    /// AP hardware tuning array, in address order.
    pub fn tuning(&self) -> Result<[u8; 32]> {
        let mut out = [0; 32];
        self.read(AP_HW_TUNE.offset as u32, &mut out)?;
        Ok(out)
    }
    /// Binary input to the Linux raw hex attribute. Includes the first
    /// six unique bytes, variable HPM prefix and first sixteen ASV bytes.
    /// Returns the written length. At most 86 bytes are needed.
    pub fn raw(&self, out: &mut [u8]) -> Result<usize> {
        let id = self.begin()?;
        let product = Product::decode(id)?;
        let n = product.raw_len();
        self.check(HPM_ASV.offset as u32, product.hpm_len())?;
        let buf = out.get_mut(..n).ok_or(Invalid::Range)?;
        self.bytes(UNIQUE_ID.offset, &mut buf[..6]);
        self.bytes(HPM_ASV.offset, &mut buf[6..n - 16]);
        self.bytes(ASV_TABLE.offset, &mut buf[n - 16..]);
        self.end(id)?;
        Ok(n)
    }
}
impl<M: Mmio> nvmem::Reader for Controller<M> {
    type Error = Error;
    fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        _: &H,
        offset: u32,
        out: &mut [u8],
    ) -> impl core::future::Future<Output = Result<()>> {
        core::future::ready(self.read(offset, out))
    }
}
