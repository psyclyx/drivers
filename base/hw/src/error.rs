//! The error shape every driver shares.
//!
//! A driver's errors fall into five kinds, and only the *vocabulary* inside
//! each differs from driver to driver:
//!
//! | Variant of [`Error<V>`] | Means | Payload |
//! |---------|-------|---------|
//! | `Timeout { waiting_for, timeout }` | a bounded wait elapsed | the crate's `Wait` label and the [`Timeout`] |
//! | `Gone` | a register read all ones: the device left the bus | – |
//! | `Invalid(_)` | the caller passed something the driver rejects | the crate's `Invalid` |
//! | `Unsupported(_)` | the device or driver cannot do what was asked | the crate's `Unsupported` |
//! | `Device(_)` | the device reported a fault (CFS, HCE, PxIS, a command status) | the crate's `Fault` |
//!
//! A crate declares its vocabulary with [`errors!`](crate::errors), which
//! emits the four enums with their messages and aliases `Error` and
//! `Result`. Matching reads as before: `Error::Timeout { waiting_for:
//! Wait::Ready, .. }`, `Error::Gone`, `Error::Invalid(Invalid::Queue(3))`.
//! [`Error::kind`] classifies any driver's error the same way, which is
//! what an embedder maps to its own error codes.

use core::fmt::{self, Debug, Display};

use crate::event::Label;
use crate::wait::Waited;

/// A bounded wait elapsed without the awaited condition becoming true.
///
/// Carries the bound that was missed and, for a register wait, the last
/// value read, so the caller can report how long it waited and what it saw.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeout {
    /// How long the driver was prepared to wait.
    pub after: core::time::Duration,
    /// The last register value a register wait read, widened to 64 bits.
    pub last: Option<u64>,
}

impl Timeout {
    /// A timeout after `after` with no register value.
    #[inline]
    #[must_use]
    pub const fn new(after: core::time::Duration) -> Self {
        Self { after, last: None }
    }
}

impl Display for Timeout {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "timed out after {:?}", self.after)?;
        if let Some(v) = self.last {
            write!(f, " (last read {v:#x})")?;
        }
        Ok(())
    }
}

impl core::error::Error for Timeout {}

/// A crate's error vocabulary: the payload types of [`Error`].
///
/// Implemented by the marker type [`errors!`](crate::errors) emits
/// (`Vocab`); a crate never writes it by hand.
pub trait Vocabulary: 'static {
    /// What a timed-out wait was for.
    type Wait: Label + Copy + Eq + Debug + Display;
    /// Arguments the driver rejected.
    type Invalid: Copy + Eq + Debug + Display;
    /// What the device or driver does not do.
    type Unsupported: Copy + Eq + Debug + Display;
    /// Faults the device reports.
    type Fault: Copy + Eq + Debug + Display;
}

/// A driver error: one of five kinds, each carrying the crate's own
/// vocabulary. See the [module docs](self).
pub enum Error<V: Vocabulary> {
    /// A bounded wait elapsed.
    Timeout {
        /// What was waited for.
        waiting_for: V::Wait,
        /// The bound and the last value seen.
        timeout: Timeout,
    },
    /// A register read all ones: the device has left the bus.
    Gone,
    /// The caller passed something the driver rejects.
    Invalid(V::Invalid),
    /// The device or driver cannot do what was asked.
    Unsupported(V::Unsupported),
    /// The device reported a fault.
    Device(V::Fault),
}

/// The five kinds of [`Error`], without payload: one classification for
/// every driver's errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    /// [`Error::Timeout`].
    Timeout,
    /// [`Error::Gone`].
    Gone,
    /// [`Error::Invalid`].
    Invalid,
    /// [`Error::Unsupported`].
    Unsupported,
    /// [`Error::Device`].
    Device,
}

/// Classify an adapter failure without erasing its own vocabulary.
/// Use this bound when a client needs to distinguish surprise removal
/// or a timeout across a transport boundary.
pub trait BusError: Debug + Copy + Eq {
    /// The transport-independent class.
    fn bus_kind(&self) -> Kind;
}

impl<V: Vocabulary> BusError for Error<V> {
    #[inline]
    fn bus_kind(&self) -> Kind {
        self.kind()
    }
}

impl BusError for Kind {
    #[inline]
    fn bus_kind(&self) -> Kind {
        *self
    }
}

impl<V: Vocabulary> Error<V> {
    /// Which of the five kinds this is.
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> Kind {
        match self {
            Self::Timeout { .. } => Kind::Timeout,
            Self::Gone => Kind::Gone,
            Self::Invalid(_) => Kind::Invalid,
            Self::Unsupported(_) => Kind::Unsupported,
            Self::Device(_) => Kind::Device,
        }
    }

    /// The value of a register that never reads all ones, or `Gone` if it
    /// does. Not for a mask, counter, address or payload that may hold all
    /// ones: read those as they are and check another register.
    ///
    /// ```
    /// # pub const DEVICE: &str = "timer";
    /// # hw::errors! { pub enum Fault { Latch => "a write did not latch" } }
    /// # fn main() {
    /// assert_eq!(Error::live(0x11), Ok(0x11));
    /// assert_eq!(Error::live(u32::MAX), Err(Error::Gone));
    /// # }
    /// ```
    #[inline]
    pub const fn live(v: u32) -> core::result::Result<u32, Self> {
        match v {
            u32::MAX => Err(Self::Gone),
            v => Ok(v),
        }
    }

    /// The driver's own error for a failure of the bus or provider below
    /// it. Removal stays [`Error::Gone`]; `fault` names any other kind.
    ///
    /// ```
    /// # pub const DEVICE: &str = "codec";
    /// hw::errors! {
    ///     pub enum Fault {
    ///         /// A transfer failed.
    ///         Bus(hw::Kind) => "transfer: {:?}",
    ///     }
    /// }
    /// # fn main() {
    /// use hw::Kind;
    /// assert_eq!(Error::from_bus(Kind::Gone, Fault::Bus), Error::Gone);
    /// let timeout = Error::Device(Fault::Bus(Kind::Timeout));
    /// assert_eq!(Error::from_bus(Kind::Timeout, Fault::Bus), timeout);
    /// # }
    /// ```
    #[inline]
    pub fn from_bus(e: impl BusError, fault: impl FnOnce(Kind) -> V::Fault) -> Self {
        match e.bus_kind() {
            Kind::Gone => Self::Gone,
            k => Self::Device(fault(k)),
        }
    }
}

impl<V: Vocabulary> From<Waited<V::Wait>> for Error<V> {
    /// A timeout keeps its label and bound; an all-ones read is `Gone`.
    #[inline]
    fn from(w: Waited<V::Wait>) -> Self {
        match w {
            Waited::TimedOut { what, timeout } => Self::Timeout {
                waiting_for: what,
                timeout,
            },
            Waited::Gone { .. } => Self::Gone,
        }
    }
}

impl<V: Vocabulary> Display for Error<V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Self::Gone => f.write_str("device not responding (register reads all ones)"),
            Self::Invalid(i) => write!(f, "invalid argument: {i}"),
            Self::Unsupported(u) => write!(f, "unsupported: {u}"),
            Self::Device(d) => write!(f, "{d}"),
        }
    }
}

impl<V: Vocabulary> Debug for Error<V> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => f
                .debug_struct("Timeout")
                .field("waiting_for", waiting_for)
                .field("timeout", timeout)
                .finish(),
            Self::Gone => f.write_str("Gone"),
            Self::Invalid(i) => f.debug_tuple("Invalid").field(i).finish(),
            Self::Unsupported(u) => f.debug_tuple("Unsupported").field(u).finish(),
            Self::Device(d) => f.debug_tuple("Device").field(d).finish(),
        }
    }
}

// Written out rather than derived: a derive would demand `V: Clone + …` of
// the marker type, when only the payload types matter.
impl<V: Vocabulary> Clone for Error<V> {
    #[inline]
    fn clone(&self) -> Self {
        *self
    }
}
impl<V: Vocabulary> Copy for Error<V> {}
impl<V: Vocabulary> PartialEq for Error<V> {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (
                Self::Timeout {
                    waiting_for: a,
                    timeout: t,
                },
                Self::Timeout {
                    waiting_for: b,
                    timeout: u,
                },
            ) => a == b && t == u,
            (Self::Gone, Self::Gone) => true,
            (Self::Invalid(a), Self::Invalid(b)) => a == b,
            (Self::Unsupported(a), Self::Unsupported(b)) => a == b,
            (Self::Device(a), Self::Device(b)) => a == b,
            _ => false,
        }
    }
}
impl<V: Vocabulary> Eq for Error<V> {}

impl<V: Vocabulary> core::error::Error for Error<V> {}

/// The vocabulary of a category a crate does not use: an enum with no
/// values. `errors!` fills it in for an omitted `Invalid`, `Unsupported`
/// or `Fault` block, so `Error::Device(_)` cannot be constructed for a
/// device that reports no faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Never {}

impl Display for Never {
    fn fmt(&self, _: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {}
    }
}

impl Label for Never {
    const DEVICE: &'static str = "";
    fn name(&self) -> &'static str {
        match *self {}
    }
}

/// Declare a crate's error vocabulary as tables of variants and messages.
///
/// ```
/// /// The crate's device name (one line in every driver's `lib.rs`).
/// pub const DEVICE: &str = "pit";
///
/// hw::errors! {
///     /// What a timed-out wait was for.
///     pub enum Wait {
///         /// arch/x86/kernel/i8253.c: "Modern chipsets can disable the PIT clock".
///         Counting => "the latched count to change",
///     }
///     /// Arguments the driver rejected.
///     pub enum Invalid {
///         /// Below 19 Hz, or zero.
///         Frequency(u32) => "tick rate {} Hz has no 16-bit latch",
///         /// The caller's buffer is shorter than the structure.
///         BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
///         Channel(u8) => "no channel {}",
///     }
///     /// What this driver does not do.
///     pub enum Unsupported {
///         Bcd => "BCD counting",
///     }
///     // No `enum Fault`: the PIT reports nothing (it becomes `hw::error::Never`).
/// }
///
/// fn main() {
///     let e: Error = Invalid::Frequency(3).into();
///     assert_eq!(e.to_string(), "invalid argument: tick rate 3 Hz has no 16-bit latch");
///     assert_eq!(e.kind(), hw::error::Kind::Invalid);
///     assert!(matches!(e, Error::Invalid(Invalid::Frequency(3))));
///     use hw::Label;
///     assert_eq!(Wait::Counting.name(), "Counting");
///     assert_eq!(<Wait as Label>::DEVICE, "pit");
/// }
/// ```
///
/// Each block is `enum <Wait|Invalid|Unsupported|Fault> { rows }`, in any
/// order, each at most once; any may be omitted (an omitted `Wait`, for a
/// driver that never waits, is `pub type Wait = hw::error::Never`). A row
/// is `Variant => "message"`, `Variant(T, ..) => "message with {} per
/// field"` (fields are passed positionally, at most four, and each must be
/// used) or `Variant { a: T, .. } => "message with {a}"` (fields by name;
/// the message documents them, so they need no doc comments). Doc comments
/// and attributes on blocks and rows are kept.
///
/// A row's attributes also go on its `Display` and `Label` match arms, so
/// a `#[cfg(..)]` row is a per-feature variant: with the feature off, the
/// variant and both arms are gone together (a block itself cannot be
/// `cfg`'d; gate its rows).
///
/// ```
/// pub const DEVICE: &str = "virtio";
/// hw::errors! {
///     pub enum Wait {
///         Reset => "the device to finish resetting",
///         /// Only with the network class.
///         #[cfg(any())] // a real driver: #[cfg(feature = "net")]
///         Ctrl { cmd: u8 } => "control command {cmd} to complete",
///     }
/// }
/// fn main() {
///     use hw::Label;
///     assert_eq!(Wait::Reset.name(), "Reset");
///     // `Wait::Ctrl` does not exist in this build.
/// }
/// ```
///
/// The example expands to what one would write by hand:
///
/// ```ignore
/// #[derive(Debug, Clone, Copy, PartialEq, Eq)]
/// pub enum Wait { Counting }
/// impl core::fmt::Display for Wait { /* Counting => "the latched count to change" */ }
/// impl hw::Label for Wait { const DEVICE = crate::DEVICE; /* Counting => "Counting" */ }
/// // … the same for Invalid and Unsupported, plus
/// impl From<Invalid> for hw::Error<Vocab> { /* Error::Invalid(v) */ }
/// impl From<Unsupported> for hw::Error<Vocab> { /* Error::Unsupported(v) */ }
/// // (and From<Fault> → Error::Device when there is a Fault block)
///
/// /// This crate's error vocabulary.
/// pub enum Vocab {}
/// impl hw::error::Vocabulary for Vocab {
///     type Wait = Wait; type Invalid = Invalid;
///     type Unsupported = Unsupported; type Fault = hw::error::Never;
/// }
/// pub type Error = hw::Error<Vocab>;
/// pub type Result<T, E = Error> = core::result::Result<T, E>;
/// ```
///
/// `From<hw::wait::Waited<Wait>> for Error` comes with `hw::Error`, so a
/// labelled wait converts with `?`.
#[macro_export]
#[allow(clippy::crate_in_macro_def)] // `crate::DEVICE` is the caller's, by design
macro_rules! errors {
    // -- collect the four blocks, in any order, each at most once ---------
    (@munch [] [$($i:tt)*] [$($u:tt)*] [$($f:tt)*]
        $(#[$m:meta])* $vis:vis enum Wait { $($rows:tt)* } $($rest:tt)*) => {
        $crate::errors!(@munch [$(#[$m])* ($vis) Wait { $($rows)* }] [$($i)*] [$($u)*] [$($f)*] $($rest)*);
    };
    (@munch [$($w:tt)*] [] [$($u:tt)*] [$($f:tt)*]
        $(#[$m:meta])* $vis:vis enum Invalid { $($rows:tt)* } $($rest:tt)*) => {
        $crate::errors!(@munch [$($w)*] [$(#[$m])* ($vis) Invalid { $($rows)* }] [$($u)*] [$($f)*] $($rest)*);
    };
    (@munch [$($w:tt)*] [$($i:tt)*] [] [$($f:tt)*]
        $(#[$m:meta])* $vis:vis enum Unsupported { $($rows:tt)* } $($rest:tt)*) => {
        $crate::errors!(@munch [$($w)*] [$($i)*] [$(#[$m])* ($vis) Unsupported { $($rows)* }] [$($f)*] $($rest)*);
    };
    (@munch [$($w:tt)*] [$($i:tt)*] [$($u:tt)*] []
        $(#[$m:meta])* $vis:vis enum Fault { $($rows:tt)* } $($rest:tt)*) => {
        $crate::errors!(@munch [$($w)*] [$($i)*] [$($u)*] [$(#[$m])* ($vis) Fault { $($rows)* }] $($rest)*);
    };
    // An omitted `Wait` block: the crate never waits (a timer whose
    // registers are its whole state), so the label is `Never`.
    (@munch [] [$($i:tt)*] [$($u:tt)*] [$($f:tt)*]) => {
        /// What a timed-out wait was for: nothing, this crate never waits.
        pub type Wait = $crate::error::Never;
        $crate::errors!(@vocab [$($i)*] [$($u)*] [$($f)*]);
    };
    (@munch [$($w:tt)+] [$($i:tt)*] [$($u:tt)*] [$($f:tt)*]) => {
        $crate::errors!(@enum $($w)+);
        $crate::errors!(@vocab [$($i)*] [$($u)*] [$($f)*]);
    };
    (@vocab [$($i:tt)*] [$($u:tt)*] [$($f:tt)*]) => {
        $crate::errors!(@opt Invalid $($i)*);
        $crate::errors!(@opt Unsupported $($u)*);
        $crate::errors!(@opt Fault $($f)*);

        /// This crate's error vocabulary (the payload types of [`Error`]).
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub enum Vocab {}
        impl $crate::error::Vocabulary for Vocab {
            type Wait = Wait;
            type Invalid = $crate::errors!(@ty Invalid $($i)*);
            type Unsupported = $crate::errors!(@ty Unsupported $($u)*);
            type Fault = $crate::errors!(@ty Fault $($f)*);
        }
        /// This crate's error: `hw::Error` over [`Vocab`].
        pub type Error = $crate::Error<Vocab>;
        /// `Result` with this crate's [`Error`].
        pub type Result<T, E = Error> = ::core::result::Result<T, E>;
    };

    // -- an omitted block is `Never`; a present one is the enum ----------
    (@ty $Name:ident) => { $crate::error::Never };
    (@ty $Name:ident $($block:tt)+) => { $Name };
    (@opt $kind:ident) => {};
    (@opt Invalid $($block:tt)+) => {
        $crate::errors!(@enum $($block)+);
        $crate::errors!(@from Invalid Invalid);
    };
    (@opt Unsupported $($block:tt)+) => {
        $crate::errors!(@enum $($block)+);
        $crate::errors!(@from Unsupported Unsupported);
    };
    (@opt Fault $($block:tt)+) => {
        $crate::errors!(@enum $($block)+);
        $crate::errors!(@from Fault Device);
    };
    (@from $Name:ident $Variant:ident) => {
        impl ::core::convert::From<$Name> for $crate::Error<Vocab> {
            #[inline]
            fn from(v: $Name) -> Self {
                Self::$Variant(v)
            }
        }
    };

    // -- one enum with Display and Label ---------------------------------
    (@enum $(#[$m:meta])* ($vis:vis) $Name:ident {
        $(
            $(#[$vm:meta])*
            $V:ident $( ( $($T:ty),+ $(,)? ) )? $( { $($F:ident : $FT:ty),+ $(,)? } )? => $msg:literal
        ),* $(,)?
    }) => {
        $(#[$m])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        $vis enum $Name {
            $(
                $(#[$vm])*
                // Fields are documented by the row's message.
                $V $( ( $($T),+ ) )? $( { $( #[allow(missing_docs)] $F : $FT ),+ } )?,
            )*
        }

        impl ::core::fmt::Display for $Name {
            #[allow(unused_variables, unreachable_patterns)] // one-row blocks: the `_` arm is dead
            // A row's attributes go on its arms too, so a `#[cfg(..)]` row
            // drops its arm with its variant; its doc comment there is inert.
            #[allow(unused_doc_comments)]
            fn fmt(&self, f: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                match *self {
                    $(
                        $(#[$vm])*
                        Self::$V { .. } => $crate::errors!(
                            @fmt f self $V $( ( $($T),+ ) )? $( { $($F),+ } )? $msg
                        ),
                    )*
                }
            }
        }

        impl $crate::event::Label for $Name {
            const DEVICE: &'static str = crate::DEVICE;
            #[inline]
            #[allow(unused_doc_comments)]
            fn name(&self) -> &'static str {
                match *self {
                    $( $(#[$vm])* Self::$V { .. } => ::core::stringify!($V), )*
                }
            }
        }
    };

    // -- one Display arm, by variant shape -------------------------------
    (@fmt $f:ident $s:ident $V:ident $msg:literal) => {
        $f.write_fmt(::core::format_args!($msg))
    };
    (@fmt $f:ident $s:ident $V:ident { $($F:ident),+ } $msg:literal) => {
        match $s {
            Self::$V { $($F),+ } => $f.write_fmt(::core::format_args!($msg)),
            _ => ::core::unreachable!(),
        }
    };
    (@fmt $f:ident $s:ident $V:ident ($A:ty) $msg:literal) => {
        match $s {
            Self::$V(a) => $f.write_fmt(::core::format_args!($msg, a)),
            _ => ::core::unreachable!(),
        }
    };
    (@fmt $f:ident $s:ident $V:ident ($A:ty, $B:ty) $msg:literal) => {
        match $s {
            Self::$V(a, b) => $f.write_fmt(::core::format_args!($msg, a, b)),
            _ => ::core::unreachable!(),
        }
    };
    (@fmt $f:ident $s:ident $V:ident ($A:ty, $B:ty, $C:ty) $msg:literal) => {
        match $s {
            Self::$V(a, b, c) => $f.write_fmt(::core::format_args!($msg, a, b, c)),
            _ => ::core::unreachable!(),
        }
    };
    (@fmt $f:ident $s:ident $V:ident ($A:ty, $B:ty, $C:ty, $D:ty) $msg:literal) => {
        match $s {
            Self::$V(a, b, c, d) => $f.write_fmt(::core::format_args!($msg, a, b, c, d)),
            _ => ::core::unreachable!(),
        }
    };

    // -- entry: must come last, it matches anything -----------------------
    ($($body:tt)*) => {
        $crate::errors!(@munch [] [] [] [] $($body)*);
    };
}

#[cfg(test)]
mod tests {
    use super::Kind;
    use crate::time::ms;
    use crate::wait::Waited;
    use std::string::ToString;

    // `pub` items in a private module: as a driver's `error.rs` would be,
    // minus the re-export from its root.
    #[allow(unreachable_pub)]
    mod vocab {
        crate::errors! {
        /// Waits.
        pub enum Wait {
            /// CSTS.RDY.
            Ready => "CSTS.RDY to set",
            Port(u8) => "port {} to settle",
        }
        pub enum Fault {
            Fatal { csts: u32 } => "controller fatal status (CSTS {csts:#x})",
            Command(u8, u16) => "command {:#04x} failed with status {:#x}",
        }
        pub enum Invalid {
            BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
            Unused { a: u8, b: u8 } => "a is {a}",
        }
        }
    }
    use vocab::*;

    #[test]
    fn messages_and_kinds() {
        let e: Error = Fault::Fatal { csts: 3 }.into();
        assert_eq!(e.to_string(), "controller fatal status (CSTS 0x3)");
        assert_eq!(e.kind(), Kind::Device);
        assert_eq!(super::BusError::bus_kind(&e), Kind::Device);
        assert_eq!(super::BusError::bus_kind(&Kind::Gone), Kind::Gone);
        let e: Error = Fault::Command(0x06, 0x4002).into();
        assert_eq!(e.to_string(), "command 0x06 failed with status 0x4002");
        let e: Error = Invalid::BufferTooSmall { need: 64, have: 8 }.into();
        assert_eq!(e.to_string(), "invalid argument: need 64 bytes, have 8");
        assert_eq!(Invalid::Unused { a: 1, b: 2 }.to_string(), "a is 1");
        assert_eq!(Error::Gone.kind(), Kind::Gone);
        assert_eq!(Wait::Port(2).to_string(), "port 2 to settle");
    }

    #[test]
    fn waits_convert_with_question_mark() {
        fn run(w: Waited<Wait>) -> Result<()> {
            Err(w)?
        }
        let t = super::Timeout {
            after: ms(5),
            last: Some(1),
        };
        let e = run(Waited::TimedOut {
            what: Wait::Ready,
            timeout: t,
        })
        .unwrap_err();
        assert_eq!(
            e,
            Error::Timeout {
                waiting_for: Wait::Ready,
                timeout: t
            }
        );
        assert_eq!(
            e.to_string(),
            "timed out after 5ms (last read 0x1) waiting for CSTS.RDY to set"
        );
        assert_eq!(
            run(Waited::Gone { what: Wait::Ready }).unwrap_err(),
            Error::Gone
        );
        assert!(std::format!("{e:?}").starts_with("Timeout { waiting_for: Ready"));
    }

    /// A crate that never waits omits `Wait`.
    #[allow(unreachable_pub, dead_code)]
    mod no_wait {
        crate::errors! {
            pub enum Invalid { Delta(u64) => "delta {}" }
        }
    }

    #[test]
    fn wait_block_may_be_omitted() {
        let e: no_wait::Error = no_wait::Invalid::Delta(3).into();
        assert_eq!(e.to_string(), "invalid argument: delta 3");
        let none: Option<no_wait::Wait> = None::<super::Never>;
        assert!(none.is_none());
    }

    /// Rows gated on a `cfg`: the variant and its arms come and go together.
    #[allow(unreachable_pub, dead_code)]
    mod gated {
        crate::errors! {
            pub enum Wait {
                Always => "always",
                /// Gated off.
                #[cfg(any())]
                Off { x: u8 } => "off {x}",
                #[cfg(all())]
                On(u8) => "on {}",
            }
            pub enum Fault {
                #[cfg(any())]
                Gone => "only variant, gated off",
            }
        }
    }

    #[test]
    fn cfg_rows_gate_variant_and_arms() {
        use crate::event::Label;
        assert_eq!(gated::Wait::On(2).to_string(), "on 2");
        assert_eq!(gated::Wait::On(2).name(), "On");
        assert_eq!(gated::Wait::Always.name(), "Always");
        // `Off` is gone: the enum has the other two variants only.
        let all = [gated::Wait::Always, gated::Wait::On(0)];
        assert!(all.iter().all(|w| match w {
            gated::Wait::Always | gated::Wait::On(_) => true,
        }));
        // A block whose only row is gated off is an empty enum.
        let none: Option<gated::Fault> = None;
        assert!(none.is_none());
    }

    #[test]
    fn labels_name_variants_and_device() {
        use crate::event::Label;
        assert_eq!(Wait::Port(9).name(), "Port");
        assert_eq!(Fault::Fatal { csts: 0 }.name(), "Fatal");
        assert_eq!(<Invalid as Label>::DEVICE, "test");
    }
}
