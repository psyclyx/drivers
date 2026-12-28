//! CSR layout, BAM blocks and byte counter encoding.
use crate::{
    Invalid, Result,
    regs::{FLUSH, PERIOD},
};

hw::flags! {
    /// Functions advertised by the platform, one set per CSR.
    pub struct Features(u8){
        /// USB BAM output and flush.
        USB=0,"qcom,usb-bam-support";
        /// External hardware events.
        EVENTS=1,"qcom,hwctrl-set-support";
        /// Eight-byte counter.
        COUNT=2,"qcom,set-byte-cntr-support";
        /// Trace timestamp latch.
        TIMESTAMP=3,"qcom,timestamp-support";
        /// Timestamp-only layout with offsets reduced by 0x14.
        AO=4,"qcom,aodbg-csr-support";
    }
}
impl Features {
    /// Always-on timestamp CSR.
    pub const ALWAYS_ON: Self = Self::AO.with(Self::TIMESTAMP);
    /// Reject aliases, empty and unknown feature masks.
    pub const fn valid(self) -> bool {
        if self.contains(Self::AO) {
            return self.0 == Self::ALWAYS_ON.0;
        }
        self.0 != 0 && self.0 < Self::AO.0
    }
}
/// BAM block size in bytes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Block {
    /// 256 bytes.
    B256,
    /// 512 bytes.
    B512,
    /// 1024 bytes.
    B1024,
    /// 2048 bytes.
    B2048,
}

impl Block {
    /// Size in bytes.
    pub const fn bytes(self) -> u16 {
        256 << (self as u8)
    }
    /// Program a disabled BAM control without changing unrelated fields.
    pub const fn control(self, old: u32) -> u32 {
        (old & !7) | (self as u32)
    }
}
/// Request BAM output with optional periodic flushing.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Usb {
    /// Block size negotiated with the BAM peer.
    pub block: Block,
    /// Flush interval in hardware units, or no automatic flush.
    pub period: Option<u16>,
}
impl Usb {
    /// linux: FLUSHPERIOD_2048.
    pub const fn new(block: Block) -> Self {
        Self {
            block,
            period: Some(0x800),
        }
    }
    /// Flush field and enable preserving unrelated bits.
    pub const fn flush(self, old: u32) -> u32 {
        match self.period {
            Some(n) => (old & !PERIOD) | ((n as u32) << 2) | FLUSH,
            None => old & !FLUSH,
        }
    }
}
/// A trace router whose accepted trace IDs this CSR selects.
/// linux: csr-atid-offset.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum Router {
    /// Offset 0xf8, of the application processors.
    Apps,
    /// Offset 0x108, lent to the modem.
    Modem,
}
impl Router {
    /// Word index in the array and bit of a trace ID.
    /// linux: CSR_ATID_REG_OFFSET, CSR_ATID_REG_BIT.
    pub const fn bit(self, id: coresight::TraceId) -> (usize, u32) {
        let id = id.get();
        (self as usize * 4 + (id / 32) as usize, 1 << (id % 32))
    }
}
/// Convert an aligned byte interval to the CSR count. Zero disarms it.
/// linux: coresight-byte-cntr.c, coresight_csr_set_byte_cntr(..., size / 8).
pub const fn count(bytes: u64) -> Result<u32> {
    if bytes & 7 != 0 || bytes >> 3 > u32::MAX as u64 {
        return Err(crate::Error::Invalid(Invalid::Bytes(bytes)));
    }
    Ok((bytes >> 3) as u32)
}
