//! Errors of all records.
use hw::{Mmio, Reg, error::BusError};
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// The node is too short or too long for the record.
        Window => "Node size does not fit the record",
        /// Too long, empty, or not printable.
        Serial => "Serial number cannot be stored",
    }
    /// Unsupported hardware.
    pub enum Unsupported {}
    /// Device faults.
    pub enum Fault {
        /// A word did not keep what was written.
        Write(usize) => "word {:#x} not written",
        /// Nobody knows this download target.
        Target(u32) => "download target {:#x}",
        /// Nobody knows this dump mode.
        Mode(u32) => "dump mode {:#x}",
        /// The secure monitor refused or lost a request.
        Monitor(hw::Kind) => "secure register access {:?}",
    }
}
pub(crate) fn monitor(e: impl BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Monitor(k).into(),
    }
}
/// Read a word that is never all ones.
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
/// Write such a word and check it.
pub(crate) fn write(m: &impl Mmio, r: Reg<u32>, v: u32) -> Result<()> {
    m.write(r, v);
    if read(m, r)? != v {
        return Err(Fault::Write(r.offset).into());
    }
    Ok(())
}
/// Check the size of a node.
pub(crate) const fn fits(bytes: usize, need: usize) -> Result<()> {
    if bytes < need {
        return Err(Error::Invalid(Invalid::Window));
    }
    Ok(())
}
