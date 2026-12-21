//! Next-generation device registers, relative to one satellite window.
//! linux: `drivers/slimbus/slim-msm-ngd.c ngd_reg, ngd_offsets and ngd_intr`.

hw::regs! {
    /// Next-generation device registers, relative to one satellite window.
    pub map NGD {
        /// Satellite and queue enables.
        CFG: Control = 0x000, unordered;
        /// Logical address validity and message pipe assignment.
        STATUS: Status = 0x004, unordered;
        /// Receive message timeout.
        RX_MSGQ_CFG: RxConfig = 0x008, unordered;
        /// Interrupt sources.
        INT_EN: Interrupt = 0x010, unordered;
        /// Pending interrupts.
        INT_STAT: Interrupt = 0x014, unordered;
        /// Write one to clear.
        INT_CLR: Interrupt = 0x018, unordered;
        /// Outgoing message in little-endian words.
        TX_MSG: u32 = 0x030, array(8, 4), unordered;
        /// Incoming message in little-endian words.
        RX_MSG: u32 = 0x070, array(8, 4), unordered;
        /// Information element status.
        IE_STAT: u32 = 0x0f0, unordered;
        /// Value element status.
        VE_STAT: u32 = 0x100, unordered;
    }
}
hw::bitfield! {
    /// Satellite and queue enables.
    pub struct Control(u32) {
        ENABLE: [0],
        RX_MSGQ_EN: [1],
        TX_MSGQ_EN: [2],
    }
}
hw::bitfield! {
    /// Logical address validity and message pipe assignment.
    pub struct Status(u32) {
        ENUMERATED: [0],
        LADDR: [1],
        PIPE: [2..10],
        MSGQ_SUPPORT: [10],
        ERROR: [11..13],
        ACKED_MC: [13..20],
        NACKED_MC: [20..27],
    }
}
hw::bitfield! {
    /// Receive message timeout.
    pub struct RxConfig(u32) {
        TIMEOUT: [16..22],
    }
}
hw::bitfield! {
    /// Interrupt sources.
    pub struct Interrupt(u32) {
        RECFG_DONE: [24],
        TX_NACKED_2: [25],
        MSG_BUF_CONTE: [26],
        MSG_TX_INVAL: [27],
        IE_VE_CHG: [28],
        DEV_ERR: [29],
        RX_MSG_RCVD: [30],
        TX_MSG_SENT: [31],
    }
}

use crate::{Error, Invalid, Result};
use hw::{Mmio, Reg, bits::Register, mmio::Access};
hw::regs! {
    /// Component register, relative to the parent MMIO.
    pub map COMPONENT{
        /// Revision in upper half.
        VERSION:u32=0,unordered;
    }
}

/// Offset of the selected satellite. The low bit of the controller
/// number selects the first (odd) or second (even) satellite of the
/// instance identified by the remaining bits.
// linux: NGD_BASE_V1 and NGD_BASE_V2.
#[must_use]
pub const fn base(revision: u16, id: u8) -> usize {
    match (revision == 0, id & 1 == 1) {
        (true, true) => 0x800,
        (true, false) => 0xa00,
        (false, true) => 0x1000,
        (false, false) => 0x2000,
    }
}

/// Receive pipe followed by transmit pipe.
// linux: slim-msm.c msm_slim_init_rx_msgq and msm_slim_init_tx_msgq.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pipes {
    /// Producer fills memory from the satellite.
    pub rx: u8,
    /// Consumer transmits host messages.
    pub tx: u8,
}
impl Pipes {
    /// The receive pipe and its consecutive transmit pipe.
    pub fn new(rx: u8) -> Result<Self> {
        let tx = rx.checked_add(1).ok_or(Invalid::Pipes)?;
        Ok(Self { rx, tx })
    }
}
/// Read-only component and satellite discovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Version high word.
    pub revision: u16,
    /// Parent-relative window.
    pub base: usize,
    /// Satellite status at discovery.
    pub status: Status,
}
impl Identity {
    /// Probe a powered controller without changing the satellite.
    pub fn read(m: &impl Mmio, id: u8) -> Result<Self> {
        let revision = (read(m, VERSION)? >> 16) as u16;
        let base = base(revision, id);
        let status = read(&m.window(base), STATUS)?;
        Ok(Self {
            revision,
            base,
            status,
        })
    }
    /// Valid logical address at probe time.
    #[must_use]
    pub fn assigned(self) -> bool {
        self.status.is_set(Status::LADDR)
    }
    /// BAM assignment. A component without message queues can use PIO.
    pub fn pipes(self) -> Result<Option<Pipes>> {
        if !self.status.is_set(Status::MSGQ_SUPPORT) {
            return Ok(None);
        }
        Pipes::new(self.status.get(Status::PIPE) as u8).map(Some)
    }
}
pub(crate) fn read<T: Register + Access>(m: &impl Mmio, r: Reg<T>) -> Result<T> {
    let value = m.read(r);
    if value.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(value)
    }
}
