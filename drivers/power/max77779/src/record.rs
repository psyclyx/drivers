//! Validated learned parameters in caller-selected storage.
//!
//! linux: max77779_fg_model.c, max77779_{save,load}_state_data,
//! max77779_fg_check_state_data. GMSR uses nine little-endian words,
//! four reserved bytes and a CRC-8 over the preceding 22 bytes. MDLV
//! is separate. The caller associates both cells with a specific pack.
use crate::{Error, Fault, Invalid, Result, gauge::Learned};
use hw::{Diag, Kind, Sleep, error::BusError};
use nvmem::{Reader, Writer};

mod cycles;
pub mod history;
pub use cycles::Cycles;

/// Serialized GBMS GMSR size.
pub const SIZE: usize = 23;
const INVALID: u8 = 0xff;
/// Validate capacity and compensation before accepting an old state.
/// Limits apply to raw counts on the same pack and sense resistor.
pub const fn valid(d: Learned, design: u16) -> bool {
    let min = design / 2;
    let max = design as u32 * 110 / 100;
    design != 0
        && d.cycles != u16::MAX
        && d.rcomp0 != 0
        && d.rcomp0 != u16::MAX
        && d.tempco != 0
        && d.tempco != u16::MAX
        && d.full_nom != 0
        && d.full_rep != 0
        && d.full_nom >= min
        && d.full_nom as u32 <= max
        && d.full_rep >= min
        && d.full_rep as u32 <= max
}
fn crc(bytes: &[u8]) -> u8 {
    // The same MSB-first polynomial as SMBus PEC, initialized to 0xff.
    i2c::smbus::pec(0xff, bytes)
}
/// Produce a compatible record, clearing the unused reserved bytes.
pub fn encode(d: Learned, design: u16) -> Result<[u8; SIZE]> {
    if !valid(d, design) {
        return Err(Invalid::Record.into());
    }
    let mut bytes = [0; SIZE];
    let [cold, cool, warm, hot] = d.residual;
    let fields = [
        cold, cool, warm, hot, d.full_nom, d.full_rep, d.rcomp0, d.tempco, d.cycles,
    ];
    for (dst, v) in bytes.as_chunks_mut::<2>().0.iter_mut().zip(fields) {
        *dst = v.to_le_bytes();
    }
    bytes[SIZE - 1] = crc(&bytes[..SIZE - 1]);
    Ok(bytes)
}
/// Check length, CRC and learned values. Reserved bytes are covered
/// by the CRC but ignored for compatibility with older records.
pub fn decode(bytes: &[u8], design: u16) -> Result<Learned> {
    if bytes.len() != SIZE || crc(&bytes[..SIZE - 1]) != bytes[SIZE - 1] {
        return Err(Invalid::Record.into());
    }
    let words = bytes.as_chunks::<2>().0;
    let word = |i: usize| u16::from_le_bytes(words[i]);
    let learned = Learned {
        residual: core::array::from_fn(word),
        full_nom: word(4),
        full_rep: word(5),
        rcomp0: word(6),
        tempco: word(7),
        cycles: word(8),
    };
    if !valid(learned, design) {
        return Err(Invalid::Record.into());
    }
    Ok(learned)
}

/// Caller-assigned cells. A version of 0xff marks this slot invalid.
/// Use a distinct location or pack binding when changing batteries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    mdlv: u32,
    gmsr: u32,
}
/// Expected model version and design capacity of the current pack.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pack {
    /// Model version. A usable slot requires a value below 255.
    pub version: u8,
    /// Factory design capacity in gauge counts.
    pub design: u16,
}
pub(crate) fn storage(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => Fault::Storage(kind).into(),
    }
}
impl Slot {
    /// Supply non-overlapping MDLV and GMSR byte offsets.
    pub const fn new(mdlv: u32, gmsr: u32) -> Option<Self> {
        let Some(last) = gmsr.checked_add(SIZE as u32 - 1) else {
            return None;
        };
        if mdlv >= gmsr && mdlv <= last {
            None
        } else {
            Some(Self { mdlv, gmsr })
        }
    }
    /// Read the model version and record. A stale or unpublished
    /// version yields `None`. A corrupt matching record is an error.
    pub async fn restore<B: ?Sized, H: Sleep + Diag + ?Sized, N: Reader<B> + ?Sized>(
        self,
        n: &mut N,
        b: &mut B,
        h: &H,
        pack: Pack,
    ) -> Result<Option<Learned>> {
        if pack.version == INVALID || pack.design == 0 {
            return Err(Invalid::Model.into());
        }
        let mut version = [0];
        n.read_at(b, h, self.mdlv, &mut version)
            .await
            .map_err(storage)?;
        if version[0] != pack.version {
            return Ok(None);
        }
        let mut saved = [0; SIZE];
        n.read_at(b, h, self.gmsr, &mut saved)
            .await
            .map_err(storage)?;
        decode(&saved, pack.design).map(Some)
    }
    /// Invalidate before replacing the record, verify every byte, then
    /// publish the version. Serialize all readers and writers throughout.
    /// A cancelled write can lose the previous record. Use factory
    /// seeds unless a new read confirms the version and checksum.
    pub async fn save<B: ?Sized, H: Sleep + Diag + ?Sized, N: Writer<B> + ?Sized>(
        self,
        n: &mut N,
        b: &mut B,
        h: &H,
        pack: Pack,
        d: Learned,
    ) -> Result<()> {
        if pack.version == INVALID {
            return Err(Invalid::Model.into());
        }
        let bytes = encode(d, pack.design)?;
        store(n, b, h, self.mdlv, [INVALID]).await?;
        store(n, b, h, self.gmsr, bytes).await?;
        store(n, b, h, self.mdlv, [pack.version]).await
    }
}

// A successful page-program acknowledgement alone cannot distinguish
// a write-protected part from a committed update.
async fn store<B: ?Sized, H: Sleep + Diag + ?Sized, N: Writer<B> + ?Sized, const M: usize>(
    n: &mut N,
    b: &mut B,
    h: &H,
    offset: u32,
    bytes: [u8; M],
) -> Result<()> {
    n.write_at(b, h, offset, &bytes).await.map_err(storage)?;
    let mut observed = [0; M];
    n.read_at(b, h, offset, &mut observed)
        .await
        .map_err(storage)?;
    if observed != bytes {
        return Err(Fault::Verification.into());
    }
    Ok(())
}
