//! Neighbor Awareness Networking (Wi-Fi Aware) over the `nan` iovar.
//!
//! linux: `include/bcmiov.h` bcm_iov_batch_buf_t and
//! bcm_iov_batch_subcmd_t, `include/wlioctl.h` WL_NAN_CMD_* and
//! `wl_cfgnan.c` wl_cfgnan_execute_ioctl.
//!
//! [`Batch`] checks commands and sizes before publishing anything.
//! Initialize first, query capabilities, set a management address,
//! subscribe to events and configure the cluster before enabling.
//! Additional band, power and security policy belongs to the host.
//! An accepted command is distinct from the asynchronous radio result.
mod command;
mod event;
mod reply;

use super::xtlv::{Writer, xtlv};
use super::{Request, scan::half};
use crate::{Invalid, Result};
pub use command::{
    Command, Data, Discovery, Election, FollowUp, Instance, Match, Publish, Service,
};
pub use event::{
    Attribute, Attributes, Cluster, DataPath, Descriptor, Events, Expired, Message, Notice, Status,
    Termination,
};
pub use reply::{Capabilities, Replies, Reply};

const VERSION: u16 = 0x8000;
const ALIGN32: u32 = 1;
const HEADER: usize = 4;
const SUB: usize = 8;
const OPT: usize = 4;

/// One checked group of commands sharing a single GET_VAR or SET_VAR.
/// A firmware error can leave earlier subcommands applied.
#[derive(Clone, Copy, Debug)]
pub struct Batch<'a> {
    commands: &'a [Command<'a>],
    bytes: usize,
    response: usize,
    set: bool,
}

impl<'a> Batch<'a> {
    /// Check the arguments, direction, count and firmware length limits.
    pub fn new(commands: &'a [Command<'a>]) -> Result<Self> {
        let set = commands.first().ok_or(Invalid::Command)?.is_set();
        if commands.len() > usize::from(u8::MAX) || commands.iter().any(|c| c.is_set() != set) {
            return Err(Invalid::Command.into());
        }
        let mut batch = Self {
            commands,
            bytes: 0,
            response: HEADER + if set { 4 } else { 0 },
            set,
        };
        batch.bytes = batch.write(None)?;
        for cmd in commands {
            batch.response += SUB + cmd.response_bytes();
        }
        // WLC includes the iovar name in its 16-bit transfer length.
        if batch.bytes + 4 > usize::from(u16::MAX) || batch.response > usize::from(u16::MAX) {
            return Err(Invalid::Command.into());
        }
        Ok(batch)
    }

    /// Argument length, excluding the four-byte `nan\0` name.
    #[must_use]
    pub const fn bytes(self) -> usize {
        self.bytes
    }

    /// Space for the returned batch including the iovar name on SET.
    #[must_use]
    pub const fn response_bytes(self) -> usize {
        self.response
    }

    /// Encode the argument and borrow it for a WLC request.
    pub fn request(self, out: &mut [u8]) -> Result<Request<'_>> {
        if self.bytes > out.len() {
            return Err(Invalid::Command.into());
        }
        self.write(Some(out))?;
        let body = &out[..self.bytes];
        Ok(if self.set {
            Request::set("nan", body)
        } else {
            Request::get("nan", body)
        })
    }

    fn write(self, out: Option<&mut [u8]>) -> Result<usize> {
        let mut w = Writer { out, at: 0 };
        w.put(&VERSION.to_le_bytes())?;
        w.put(&[self.commands.len() as u8, u8::from(self.set)])?;
        for cmd in self.commands {
            let start = w.at;
            w.put(&cmd.id().to_le_bytes())?;
            w.zeros(2)?;
            w.put(&ALIGN32.to_le_bytes())?;
            cmd.write(&mut w)?;
            let bytes = w.at - start - OPT;
            if let Some(dst) = w.out.as_deref_mut() {
                half(dst, start + 2, bytes as u16);
            }
            w.align(bytes)?;
        }
        Ok(w.at)
    }
}
