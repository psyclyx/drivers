//! The shared protocols' error vocabulary and how it reaches a driver's
//! own [`hw::Error`].
//!
//! The protocols in this crate run inside a driver's control path, so the
//! error they return must *be* the driver's error: an `Event::Waited` from
//! an `MDIC` wait in igb says `igb: wait MdicReady …`, and `?` in igb's
//! code needs no conversion. A driver opts in by giving its `errors!`
//! vocabulary a same-named variant for each value below and three `From`
//! impls (orphan rules forbid `From<intel_eth::Wait> for hw::Error<_>`, so
//! the conversion is on the driver's enums):
//!
//! ```ignore
//! hw::errors! {
//!     pub enum Wait { MdicReady => "MDIC.READY", EerdDone => "EERD.DONE", /* … */ }
//!     pub enum Invalid { PhyRegister(u32) => "PHY register {:#x}", /* … */ }
//!     pub enum Fault { Mdi { reg: u8 } => "MDI error reading PHY register {reg:#x}" }
//! }
//! impl From<intel_eth::Wait> for Wait { /* one arm per variant */ }
//! impl From<intel_eth::Invalid> for Invalid { /* … */ }
//! impl From<intel_eth::Fault> for Fault { /* … */ }
//! ```
//!
//! after which `Vocab: intel_eth::Vocab` holds by the blanket impl and the
//! protocol values ([`Mdic<Vocab>`](crate::mdic::Mdic),
//! [`Eerd<Vocab>`](crate::nvm::Eerd), [`Semaphore<Vocab>`](crate::sem::Semaphore))
//! return `hw::Error<Vocab>`, which is the driver's `Error`.

use core::fmt;

use hw::error::Vocabulary;

/// What a shared protocol waits for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `MDIC.READY` after an MDI transaction.
    MdicReady,
    /// `EERD.DONE` after an NVM word read.
    EerdDone,
    /// `EEWR.DONE` after an NVM word write.
    EewrDone,
    /// `SWSM.SMBI` to read clear (the inter-port semaphore).
    SwsmSmbi,
    /// `SWSM.SWESMBI` to latch (the firmware semaphore).
    SwsmSwesmbi,
    /// The `SW_FW_SYNC` resource bits to be free.
    SwFwSync,
    /// `EECD.GNT` after `EECD.REQ`.
    NvmGrant,
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::MdicReady => "MDIC.READY",
            Self::EerdDone => "EERD.DONE",
            Self::EewrDone => "EEWR.DONE",
            Self::SwsmSmbi => "SWSM.SMBI to clear",
            Self::SwsmSwesmbi => "SWSM.SWESMBI to latch",
            Self::SwFwSync => "the SW_FW_SYNC resource to be free",
            Self::NvmGrant => "EECD.GNT",
        })
    }
}

/// Arguments a shared protocol rejects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A clause-22 PHY register above 31 (`MAX_PHY_REG_ADDRESS`).
    PhyRegister(u32),
    /// An NVM access outside `0..word_size`, or of zero words
    /// (`-E1000_ERR_NVM` in `*_read_nvm_eerd()`).
    NvmRange {
        /// First word.
        offset: u16,
        /// Words asked for.
        words: u16,
        /// Words the NVM holds.
        word_size: u16,
    },
}

impl fmt::Display for Invalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::PhyRegister(r) => write!(f, "PHY register {r:#x} above 31"),
            Self::NvmRange {
                offset,
                words,
                word_size,
            } => write!(
                f,
                "NVM words {offset:#x}+{words} outside a {word_size}-word NVM"
            ),
        }
    }
}

/// Faults the device reports through a shared protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `MDIC.E`: the PHY did not answer (`"MDI Error"`).
    Mdi {
        /// The PHY register.
        reg: u8,
    },
    /// `MDIC.REGADD` is not the register asked for (`"MDI Read offset
    /// error"`, e1000e).
    MdicOffset {
        /// The register asked for.
        requested: u8,
        /// The register `MDIC` reports.
        returned: u8,
    },
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Mdi { reg } => write!(f, "MDI error on PHY register {reg:#x}"),
            Self::MdicOffset {
                requested,
                returned,
            } => write!(
                f,
                "MDIC answered for PHY register {returned:#x}, not {requested:#x}"
            ),
        }
    }
}

/// A driver vocabulary the shared protocols can report in: one that takes
/// each of [`Wait`], [`Invalid`] and [`Fault`]. Implemented for every such
/// vocabulary; see the [module docs](self).
pub trait Vocab: Vocabulary<Wait: From<Wait>, Invalid: From<Invalid>, Fault: From<Fault>> {}

impl<V> Vocab for V
where
    V: Vocabulary,
    V::Wait: From<Wait>,
    V::Invalid: From<Invalid>,
    V::Fault: From<Fault>,
{
}

/// The driver's error for a shared fault.
#[inline]
pub(crate) fn fault<V: Vocab>(f: Fault) -> hw::Error<V> {
    hw::Error::Device(f.into())
}

/// The driver's error for a shared invalid argument.
#[inline]
pub(crate) fn invalid<V: Vocab>(i: Invalid) -> hw::Error<V> {
    hw::Error::Invalid(i.into())
}

/// The driver's label for a shared wait.
#[inline]
pub(crate) fn label<V: Vocab>(w: Wait) -> V::Wait {
    w.into()
}
