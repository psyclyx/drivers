//! The 16-byte ring element (`struct mhi_ring_element`) and its three
//! readings: a command (`MHI_TRE_CMD_*`), a transfer descriptor
//! (`MHI_TRE_DATA_*`) and an event (`MHI_TRE_GET_EV_*`), from
//! `drivers/bus/mhi/common.h`.

use super::types::{CmdType, Ee, EvCode, MhiState, PktType};

/// Bytes per ring element (`sizeof(struct mhi_ring_element)`).
pub const ELEMENT_SIZE: usize = 16;

/// `struct mhi_ring_element { __le64 ptr; __le32 dword[2]; }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Element {
    /// `ptr`.
    pub ptr: u64,
    /// `dword[0]`, `dword[1]`.
    pub dword: [u32; 2],
}

const fn field(v: u32, shift: u32, width: u32) -> u32 {
    (v >> shift) & ((1u32 << width) - 1)
}

impl Element {
    /// The little-endian bytes.
    #[must_use]
    pub fn to_bytes(self) -> [u8; ELEMENT_SIZE] {
        let mut b = [0; ELEMENT_SIZE];
        b[..8].copy_from_slice(&self.ptr.to_le_bytes());
        b[8..12].copy_from_slice(&self.dword[0].to_le_bytes());
        b[12..].copy_from_slice(&self.dword[1].to_le_bytes());
        b
    }
    /// Read an element from its bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; ELEMENT_SIZE]) -> Self {
        let mut p = [0; 8];
        p.copy_from_slice(&b[..8]);
        let mut d0 = [0; 4];
        d0.copy_from_slice(&b[8..12]);
        let mut d1 = [0; 4];
        d1.copy_from_slice(&b[12..]);
        Self {
            ptr: u64::from_le_bytes(p),
            dword: [u32::from_le_bytes(d0), u32::from_le_bytes(d1)],
        }
    }
    /// The packet type, `dword[1]` bits 23..16 (`MHI_TRE_GET_EV_TYPE`).
    #[must_use]
    pub const fn pkt_type(self) -> PktType {
        PktType(field(self.dword[1], 16, 8) as u8)
    }
    /// The channel, `dword[1]` bits 31..24 (`MHI_TRE_GET_EV_CHID`,
    /// `MHI_TRE_GET_CMD_CHID`).
    #[must_use]
    pub const fn chid(self) -> u8 {
        field(self.dword[1], 24, 8) as u8
    }
    /// `dword[0]` bits 31..24: an event's code, state or EE.
    #[must_use]
    pub const fn code_byte(self) -> u8 {
        field(self.dword[0], 24, 8) as u8
    }
}

/// A command for the primary command ring (`mhi_send_cmd()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// `MHI_CMD_NOP`.
    Nop,
    /// `MHI_CMD_RESET_CHAN`.
    Reset(u8),
    /// `MHI_CMD_STOP_CHAN`.
    Stop(u8),
    /// `MHI_CMD_START_CHAN`.
    Start(u8),
}

impl Command {
    /// The element: `MHI_TRE_CMD_{NOOP,RESET,STOP,START}_{PTR,DWORD0,DWORD1}`.
    #[must_use]
    pub const fn encode(self) -> Element {
        let (ty, ch) = match self {
            Self::Nop => (CmdType::NOP, 0),
            Self::Reset(c) => (CmdType::RESET_CHAN, c),
            Self::Stop(c) => (CmdType::STOP_CHAN, c),
            Self::Start(c) => (CmdType::START_CHAN, c),
        };
        Element {
            ptr: 0,
            dword: [0, ((ch as u32) << 24) | ((ty.0 as u32) << 16)],
        }
    }
    /// The command an element holds (`MHI_TRE_GET_CMD_TYPE`/`CHID`).
    #[must_use]
    pub const fn decode(e: Element) -> Option<Self> {
        let ch = e.chid();
        match CmdType(field(e.dword[1], 16, 8) as u8) {
            CmdType::NOP => Some(Self::Nop),
            CmdType::RESET_CHAN => Some(Self::Reset(ch)),
            CmdType::STOP_CHAN => Some(Self::Stop(ch)),
            CmdType::START_CHAN => Some(Self::Start(ch)),
            _ => None,
        }
    }
    /// The channel the command is for (0 for `Nop`).
    #[must_use]
    pub const fn chan(self) -> u8 {
        match self {
            Self::Nop => 0,
            Self::Reset(c) | Self::Stop(c) | Self::Start(c) => c,
        }
    }
}

/// `enum mhi_flags` of a queued buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TreFlags {
    /// `MHI_EOB`: interrupt at end of block.
    pub eob: bool,
    /// `MHI_EOT`: interrupt at end of transfer.
    pub eot: bool,
    /// `MHI_CHAIN`: the transfer continues in the next element.
    pub chain: bool,
}

impl TreFlags {
    /// `MHI_EOT`, what `mhi_queue_buf(.., MHI_EOT)` callers pass.
    pub const EOT: Self = Self {
        eob: false,
        eot: true,
        chain: false,
    };
}

/// A transfer ring element (`MHI_TRE_DATA_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Tre {
    /// The buffer's bus address.
    pub ptr: u64,
    /// Its length (`dword[0]` bits 15..0).
    pub len: u16,
    /// `BEI`: block event interrupt (bit 10).
    pub bei: bool,
    /// `IEOT` (bit 9).
    pub ieot: bool,
    /// `IEOB` (bit 8).
    pub ieob: bool,
    /// `CHAIN` (bit 0).
    pub chain: bool,
}

impl Tre {
    /// `MHI_TRE_DATA_PTR`/`DWORD0`/`DWORD1(bei, ieot, ieob, chain)`.
    #[must_use]
    pub const fn encode(self) -> Element {
        Element {
            ptr: self.ptr,
            dword: [
                self.len as u32,
                ((PktType::TRANSFER.0 as u32) << 16)
                    | ((self.bei as u32) << 10)
                    | ((self.ieot as u32) << 9)
                    | ((self.ieob as u32) << 8)
                    | (self.chain as u32),
            ],
        }
    }
    /// `MHI_TRE_DATA_GET_*`.
    #[must_use]
    pub const fn decode(e: Element) -> Self {
        let d1 = e.dword[1];
        Self {
            ptr: e.ptr,
            len: field(e.dword[0], 0, 16) as u16,
            bei: d1 & (1 << 10) != 0,
            ieot: d1 & (1 << 9) != 0,
            ieob: d1 & (1 << 8) != 0,
            chain: d1 & 1 != 0,
        }
    }
}

/// A transfer completion (`MHI_PKT_TYPE_TX_EVENT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer {
    /// The channel (`MHI_TRE_GET_EV_CHID`).
    pub chan: u8,
    /// The transfer element it completes (`MHI_TRE_GET_EV_PTR`).
    pub ptr: u64,
    /// Bytes transferred into/out of that element (`MHI_TRE_GET_EV_LEN`).
    pub len: u16,
    /// `MHI_TRE_GET_EV_CODE`.
    pub code: EvCode,
}

/// An event ring element, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// `MHI_PKT_TYPE_TX_EVENT`.
    Transfer(Transfer),
    /// `MHI_PKT_TYPE_STATE_CHANGE_EVENT` (`MHI_TRE_GET_EV_STATE`).
    StateChange(MhiState),
    /// `MHI_PKT_TYPE_CMD_COMPLETION_EVENT`.
    CmdCompletion {
        /// The command element it completes.
        ptr: u64,
        /// Its completion code.
        code: EvCode,
    },
    /// `MHI_PKT_TYPE_EE_EVENT` (`MHI_TRE_GET_EV_EXECENV`).
    Ee(Ee),
    /// `MHI_PKT_TYPE_BW_REQ_EVENT`.
    BwReq {
        /// `MHI_TRE_GET_EV_LINKSPEED`.
        speed: u8,
        /// `MHI_TRE_GET_EV_LINKWIDTH`.
        width: u8,
    },
    /// Anything else (`RSC_TX`, `TSYNC`, unknown).
    Other(PktType),
}

impl Event {
    /// Decode an event element.
    #[must_use]
    pub const fn decode(e: Element) -> Self {
        match e.pkt_type() {
            PktType::TX_EVENT => Self::Transfer(Transfer {
                chan: e.chid(),
                ptr: e.ptr,
                len: field(e.dword[0], 0, 16) as u16,
                code: EvCode(e.code_byte()),
            }),
            PktType::STATE_CHANGE_EVENT => Self::StateChange(MhiState(e.code_byte())),
            PktType::CMD_COMPLETION_EVENT => Self::CmdCompletion {
                ptr: e.ptr,
                code: EvCode(e.code_byte()),
            },
            PktType::EE_EVENT => Self::Ee(Ee(e.code_byte() as u32)),
            PktType::BW_REQ_EVENT => Self::BwReq {
                speed: e.chid(),
                width: field(e.dword[0], 0, 8) as u8,
            },
            t => Self::Other(t),
        }
    }

    /// Encode, as a device writes it (`MHI_TRE_EV_*`, `MHI_SC_EV_*`,
    /// `MHI_EE_EV_*`, `MHI_CC_EV_*`). `Other(t)` encodes an empty element
    /// of type `t`.
    #[must_use]
    pub const fn encode(self) -> Element {
        const fn d1(chan: u8, ty: PktType) -> u32 {
            ((chan as u32) << 24) | ((ty.0 as u32) << 16)
        }
        match self {
            Self::Transfer(t) => Element {
                ptr: t.ptr,
                dword: [
                    ((t.code.0 as u32) << 24) | t.len as u32,
                    d1(t.chan, PktType::TX_EVENT),
                ],
            },
            Self::StateChange(s) => Element {
                ptr: 0,
                dword: [(s.0 as u32) << 24, d1(0, PktType::STATE_CHANGE_EVENT)],
            },
            Self::CmdCompletion { ptr, code } => Element {
                ptr,
                dword: [(code.0 as u32) << 24, d1(0, PktType::CMD_COMPLETION_EVENT)],
            },
            Self::Ee(ee) => Element {
                ptr: 0,
                dword: [(ee.0 & 0xff) << 24, d1(0, PktType::EE_EVENT)],
            },
            Self::BwReq { speed, width } => Element {
                ptr: 0,
                dword: [width as u32, d1(speed, PktType::BW_REQ_EVENT)],
            },
            Self::Other(t) => Element {
                ptr: 0,
                dword: [0, d1(0, t)],
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// The values `common.h`'s macros produce, spelled out.
    #[test]
    fn matches_linux_macros() {
        // MHI_TRE_CMD_START_DWORD1(20)
        assert_eq!(
            Command::Start(20).encode().dword,
            [0, (20 << 24) | (18 << 16)]
        );
        // MHI_TRE_CMD_NOOP_DWORD1
        assert_eq!(Command::Nop.encode().dword[1], 1 << 16);
        // MHI_TRE_DATA_DWORD1(0, 1, 0, 0)
        let t = Tre {
            ptr: 0x1000,
            len: 64,
            ieot: true,
            ..Tre::default()
        };
        assert_eq!(t.encode().dword, [64, (2 << 16) | (1 << 9)]);
        let e = Element {
            ptr: 0,
            dword: [0x0200_0000, 0x0020_0000],
        };
        assert_eq!(Event::decode(e), Event::StateChange(MhiState::M0));
        let e = Element {
            ptr: 0,
            dword: [0x0200_0000, 0x0040_0000],
        };
        assert_eq!(Event::decode(e), Event::Ee(Ee::AMSS));
    }

    fn element() -> impl Strategy<Value = Element> {
        (any::<u64>(), any::<u32>(), any::<u32>()).prop_map(|(p, a, b)| Element {
            ptr: p,
            dword: [a, b],
        })
    }

    proptest! {
        #[test]
        fn bytes_roundtrip(e in element()) {
            prop_assert_eq!(Element::from_bytes(&e.to_bytes()), e);
        }

        #[test]
        fn tre_roundtrip(ptr: u64, len: u16, bei: bool, ieot: bool, ieob: bool, chain: bool) {
            let t = Tre { ptr, len, bei, ieot, ieob, chain };
            prop_assert_eq!(Tre::decode(t.encode()), t);
            prop_assert_eq!(t.encode().pkt_type(), PktType::TRANSFER);
        }

        #[test]
        fn command_roundtrip(kind in 0u8..4, ch: u8) {
            let c = [Command::Nop, Command::Reset(ch), Command::Stop(ch), Command::Start(ch)][kind as usize];
            prop_assert_eq!(Command::decode(c.encode()), Some(c));
        }

        /// Every event the device can write decodes back to itself.
        #[test]
        fn event_roundtrip(chan: u8, ptr: u64, len: u16, code: u8, st: u8, ee: u8, w: u8) {
            let evs = [
                Event::Transfer(Transfer { chan, ptr, len, code: EvCode(code) }),
                Event::StateChange(MhiState(st)),
                Event::CmdCompletion { ptr, code: EvCode(code) },
                Event::Ee(Ee(u32::from(ee))),
                Event::BwReq { speed: chan, width: w },
            ];
            for e in evs {
                prop_assert_eq!(Event::decode(e.encode()), e);
            }
        }

        /// Decoding never panics and always classifies by packet type.
        #[test]
        fn decode_total(e in element()) {
            let ev = Event::decode(e);
            if let Event::Other(t) = ev {
                prop_assert_eq!(t, e.pkt_type());
            }
        }
    }
}
