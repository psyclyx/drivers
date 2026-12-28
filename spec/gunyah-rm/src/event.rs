//! What the resource manager reports on its own.
use crate::{Vmid, half, mem, vm::Status, word};

/// A decoded event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Memory that this machine can accept.
    MemShared {
        /// Handle for the accept call.
        handle: u32,
        /// Device registers and not DRAM.
        io: bool,
        /// How it was given.
        transfer: mem::Transfer,
        /// Whose memory it is.
        owner: Vmid,
        /// Name of the memory.
        label: u32,
        /// Service that uses it.
        tag: u32,
        /// Access, sizes and attributes.
        lists: mem::Lists<'a>,
    },
    /// Another machine is done with memory of this one.
    MemReleased {
        /// Its handle.
        handle: u32,
        /// The other machine.
        by: Vmid,
        /// Service that uses it.
        tag: u32,
    },
    /// Another machine maps memory of this one.
    MemAccepted {
        /// Its handle.
        handle: u32,
        /// The other machine.
        by: Vmid,
        /// Service that uses it.
        tag: u32,
    },
    /// A machine changed its state.
    Status {
        /// The machine.
        vmid: Vmid,
        /// Its new state.
        status: Status,
    },
    /// A machine ended.
    Exited {
        /// The machine.
        vmid: Vmid,
        /// linux: `GH_RM_VM_EXIT_TYPE_*`.
        kind: u16,
        /// Details that depend on `kind`.
        reason: &'a [u8],
    },
    /// This machine has to end, for a [`crate::vm::StopReason`].
    Shutdown(u32),
    /// An interrupt that this machine can accept.
    IrqLent {
        /// Whose it is.
        owner: Vmid,
        /// Handle for the accept call.
        handle: u32,
        /// Name of the interrupt.
        label: u32,
    },
    /// Another machine is done with an interrupt of this one.
    IrqReleased(u32),
    /// Another machine uses an interrupt of this one.
    IrqAccepted(u32),
    /// Text on the console of a machine.
    Console(Vmid, &'a [u8]),
    /// Another event.
    Unknown(u32, &'a [u8]),
}
impl<'a> Event<'a> {
    /// Decode an event. `None` if the payload has the wrong length.
    /// linux: `gh_rm_notif_size()`.
    pub fn parse(id: u32, b: &'a [u8]) -> Option<Self> {
        let sized = |n: usize| (b.len() == n).then_some(());
        Some(match id {
            0x5110_0011 => Self::MemShared {
                handle: word(b, 0)?,
                io: *b.get(4)? == 1,
                transfer: mem::Transfer::from_raw(*b.get(5)?)?,
                owner: half(b, 8)?,
                label: word(b, 12)?,
                tag: word(b, 16)?,
                lists: mem::Lists::parse(b.get(20..)?)?,
            },
            0x5110_0012 | 0x5110_0013 => {
                sized(12)?;
                let (handle, by, tag) = (word(b, 0)?, half(b, 4)?, word(b, 8)?);
                if id == 0x5110_0012 {
                    Self::MemReleased { handle, by, tag }
                } else {
                    Self::MemAccepted { handle, by, tag }
                }
            }
            0x5610_0001 => {
                let reason = b.get(8..)?;
                let n = usize::try_from(word(b, 4)?).ok()?;
                (reason.len() == n).then_some(())?;
                Self::Exited {
                    vmid: half(b, 0)?,
                    kind: half(b, 2)?,
                    reason,
                }
            }
            0x5610_0002 => {
                sized(4)?;
                Self::Shutdown(word(b, 0)?)
            }
            0x5610_0008 => Self::Status {
                vmid: half(b, 0)?,
                status: Status::parse(b.get(4..)?)?,
            },
            0x5610_0011 => {
                sized(12)?;
                Self::IrqLent {
                    owner: half(b, 0)?,
                    handle: word(b, 4)?,
                    label: word(b, 8)?,
                }
            }
            0x5610_0012 => {
                sized(4)?;
                Self::IrqReleased(word(b, 0)?)
            }
            0x5610_0013 => {
                sized(4)?;
                Self::IrqAccepted(word(b, 0)?)
            }
            0x5610_0080 => {
                let text = b.get(4..)?;
                (text.len() == usize::from(half(b, 2)?)).then_some(())?;
                Self::Console(half(b, 0)?, text)
            }
            id => Self::Unknown(id, b),
        })
    }
}
