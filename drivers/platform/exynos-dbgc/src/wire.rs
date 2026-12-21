//! DBGC shared-register protocol. linux: exynos-adv-tracer.h,
//! exynos-adv-tracer.c adv_tracer_ipc_request_channel.
use crate::{Error, Fault, Invalid, Result};
use hw::Reg;
/// Hardware doorbells including the framework.
pub const COUNT: usize = 8;
/// Maximum words in adv_tracer_ipc_cmd.
pub const WORDS: usize = 20;
/// Framework shared-register index.
pub const FRAMEWORK: u16 = 16;
/// Fixed framework message length.
pub const CONTROL: u8 = 4;
/// Firmware returned an answer.
pub const RESPONSE: u32 = 1 << 16;
/// Service error flag.
pub const RET_ERR: u32 = 1 << 18;
/// Successful polling response.
pub const OK: u32 = 1 << 19;
/// Firmware still processing.
pub const BUSY: u32 = 1 << 20;
/// Response is polled in the shared words.
pub const MANUAL: u32 = 1 << 21;
/// No response expected.
pub const ONE_WAY: u32 = 1 << 22;
/// Initialize one channel.
pub const CH_INIT: u16 = 1;
/// Return a channel to firmware.
pub const CH_RELEASE: u16 = 2;
/// Discard assignments from an earlier boot.
pub const CH_CLEAR: u16 = 3;
/// Remote boot notification.
pub const BOOT_DBGC: u16 = 4;
/// Remote exception notification.
pub const EXCEPTION_DBGC: u16 = 5;
/// Query the availability of one plugin.
pub const IS_ATTACHED: u16 = 6;
/// Host boot notification.
pub const KERNEL_BOOT: u16 = 0xb002;
/// Sample the AP debug status on the framework channel.
pub const SJTAG_STATUS: u16 = 0xcd06;
/// Publish the AP debug timer to the snapshot header.
pub const SJTAG_TIME: u16 = 0xcd07;
hw::regs! {
    /// Shared words on the DBGC mailbox. Doorbells use [gs_mailbox::regs::MBOX].
    pub map SHARED{
        /// SR(n), relative to the mailbox.
        SR:u32=0x80,array(992,4),unordered;
    }
}
/// Physical mailbox size supported by the register map.
pub const BYTES: usize = 0x1000;
/// Plugin name and negotiated command width.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plugin {
    /// Name bytes from the plugin binding, zero-padded to four.
    pub name: [u8; 4],
    /// Message length including header, in words.
    pub words: u8,
}
impl Plugin {
    /// Reserved framework channel.
    pub(crate) const FRAMEWORK: Self = Self {
        name: *b"FRM\0",
        words: CONTROL,
    };
    /// Check the service and size before making a firmware request.
    #[must_use]
    pub const fn valid(self) -> bool {
        self.name[0] != 0
            && u32::from_le_bytes(self.name) != u32::from_le_bytes(Self::FRAMEWORK.name)
            && self.words != 0
            && (self.words as usize) <= WORDS
    }
}
/// Validated firmware allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Channel {
    pub(crate) plugin: Plugin,
    pub(crate) index: u8,
    pub(crate) start: u16,
    pub(crate) generation: u64,
}
impl Channel {
    pub(crate) const fn control(generation: u64) -> Self {
        Self {
            plugin: Plugin::FRAMEWORK,
            index: 0,
            start: FRAMEWORK,
            generation,
        }
    }
    /// Corresponding plugin.
    #[must_use]
    pub const fn plugin(self) -> Plugin {
        self.plugin
    }
    /// Hardware doorbell index.
    #[must_use]
    pub const fn index(self) -> u8 {
        self.index
    }
    /// Shared register index of the channel header.
    #[must_use]
    pub const fn start(self) -> u16 {
        self.start
    }
    /// Number of words.
    #[must_use]
    pub const fn words(self) -> u8 {
        self.plugin.words
    }
    /// Interrupt bit.
    #[must_use]
    pub const fn bit(self) -> u16 {
        1 << self.index
    }
    pub(crate) fn reg(self, i: usize) -> Reg<u32> {
        SR.at(usize::from(self.start) + i, 4)
    }
    pub(crate) const fn overlap(self, rhs: Self) -> bool {
        self.start < rhs.start + rhs.words() as u16 && rhs.start < self.start + self.words() as u16
    }
    pub(crate) const fn parse(
        plugin: Plugin,
        response: [u32; 4],
        bytes: usize,
        generation: u64,
    ) -> Result<Self> {
        let [_, words, start, id] = response;
        if !plugin.valid()
            || id == 0
            || id >= COUNT as u32
            || words != plugin.words as u32
            || start >= 992
            || bytes > BYTES
            || SR.offset + (start as usize + words as usize) * 4 > bytes
        {
            return Err(Error::Device(Fault::Assignment));
        }
        let ch = Self {
            plugin,
            index: id as u8,
            start: start as u16,
            generation,
        };
        if ch.overlap(Self::control(generation)) {
            return Err(Error::Device(Fault::Assignment));
        }
        Ok(ch)
    }
}
/// Completion mechanism.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Poll the shared response bit.
    Polling,
    /// Wait for an interrupt carrying a response.
    Interrupt,
    /// Wait for transport consumption without expecting a reply.
    OneWay,
}

impl Mode {
    /// Form the outbound header. Do not echo response-only bits.
    #[must_use]
    pub const fn header(self, command: u16) -> u32 {
        (command as u32)
            | match self {
                Self::Polling => MANUAL,
                Self::Interrupt => 0,
                Self::OneWay => ONE_WAY,
            }
    }
}
/// One incoming message or a consumption confirmation for a one-way post.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    pub(crate) len: u8,
    pub(crate) data: [u32; WORDS],
}
impl Message {
    pub(crate) const fn empty(len: u8) -> Self {
        Self {
            len,
            data: [0; WORDS],
        }
    }
    /// Raw words including the transport header.
    #[must_use]
    pub fn words(&self) -> &[u32] {
        &self.data[..usize::from(self.len)]
    }
    /// Raw first word including transport flags.
    #[must_use]
    pub const fn header(&self) -> u32 {
        self.data[0]
    }
    /// Service command, with transport flags removed.
    #[must_use]
    pub const fn command(&self) -> u16 {
        self.header() as u16
    }
    /// Recover the service format of an RPC response.
    pub fn service<const N: usize>(&self) -> Result<[u32; N]> {
        if N == 0 || N != usize::from(self.len) {
            return Err(Invalid::Message.into());
        }
        let mut words = [0; N];
        words.copy_from_slice(self.words());
        words[0] = u32::from(self.command());
        Ok(words)
    }
    pub(crate) fn validate(&self, mode: Mode) -> Result<()> {
        let word = self.header();
        if word & (RESPONSE | ONE_WAY) != RESPONSE || word & BUSY != 0 {
            return Err(Fault::Reply(word).into());
        }
        if word & RET_ERR != 0 || mode == Mode::Polling && word & OK == 0 {
            return Err(Fault::Rejected(word).into());
        }
        Ok(())
    }
}
