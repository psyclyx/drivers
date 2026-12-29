//! CCI command packets and bus timings. Linux `i2c-qcom-cci.c`
//! (`cci_hw_params`, `cci_init`) and `cam_cci_core.c`
//! (`cam_cci_data_queue`, `cam_cci_burst_read`, `cam_cci_read`).

use crate::{Invalid, Result, Unsupported};

/// Master on the control interface.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Master {
    /// Master zero.
    M0,
    /// Master one.
    M1,
}
impl Master {
    /// Both masters in register order.
    pub const ALL: [Self; 2] = [Self::M0, Self::M1];
}

/// CCI command RAM.
#[repr(u8)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Queue {
    /// High priority write queue.
    Priority,
    /// Reads and synchronised writes.
    Sync,
}

/// Queue capacities detected from HW_VERSION by `cam_cci_init_master`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Revision(u32);
impl Revision {
    /// The 1.2.9 controller has a smaller FIFO and lacks threshold support.
    pub const V1_2_9: u32 = 0x1002_0009;
    /// The 1.10.0 controller has a 1024-word priority queue.
    pub const V1_10_0: u32 = 0x100a_0000;
    /// The integrated sequencer encodes major in bits 31..28.
    pub const fn decode(raw: u32) -> core::result::Result<Self, Unsupported> {
        if raw >= Self::V1_2_9 && raw >> 28 <= 2 {
            Ok(Self(raw))
        } else {
            Err(Unsupported::Revision(raw))
        }
    }
    /// Raw HW_VERSION.
    #[must_use]
    pub const fn raw(self) -> u32 {
        self.0
    }
    /// True if the read FIFO supports threshold interrupts.
    #[must_use]
    pub const fn burst(self) -> bool {
        self.0 != Self::V1_2_9
    }
    /// Size of a queue in words.
    #[must_use]
    pub const fn capacity(self, q: Queue) -> usize {
        match (q, self.0) {
            (Queue::Priority, Self::V1_10_0) => 1024,
            (Queue::Priority, Self::V1_2_9) => 64,
            (Queue::Priority, _) => 128,
            (Queue::Sync, Self::V1_2_9) => 16,
            (Queue::Sync, _) => 32,
        }
    }
    /// Largest read before a new address phase. Linux CCI_I2C_MAX_READ
    /// and CCI_READ_MAX_V_1_2. The 1.10.0 limit is the one of the OnePlus
    /// SM8850 tree, which raises CCI_I2C_MAX_READ to 35840.
    #[must_use]
    pub const fn max_read(self) -> usize {
        match self.0 {
            Self::V1_10_0 => 35840,
            Self::V1_2_9 => 14,
            _ => 20480,
        }
    }
    /// Largest believable read FIFO level. The depth of 1.10.0 is not
    /// published and Linux has no limit, so only the length bounds it.
    pub(crate) const fn max_level(self) -> u32 {
        if self.0 == Self::V1_10_0 {
            u32::MAX
        } else {
            64
        }
    }
}

/// Bus frequency choices with upstream timings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Speed {
    /// 100 kHz.
    Standard,
    /// 400 kHz.
    Fast,
    /// 1 MHz.
    FastPlus,
}

/// Source-clock counts. The caller can also provide characterised values
/// for other input frequencies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timing {
    /// SCL high period.
    pub high: u16,
    /// SCL low period.
    pub low: u16,
    /// STOP setup.
    pub stop_setup: u16,
    /// Repeated START setup.
    pub start_setup: u16,
    /// Data hold.
    pub data_hold: u16,
    /// START hold.
    pub start_hold: u16,
    /// Minimum bus-free time between a STOP and a START.
    pub bus_free: u16,
    /// Read hold (4 bits).
    pub read_hold: u8,
    /// Spike suppression (4 bits).
    pub spike: u8,
    /// Permit target clock stretching.
    pub stretch: bool,
}
impl Timing {
    /// Linux `cci_hw_params` and `cci_init`. Set `stretch` to false if
    /// the bus requires the camera driver's non-stretching operation.
    #[must_use]
    pub const fn linux(source_hz: u32, speed: Speed) -> Option<Self> {
        let [
            high,
            low,
            stop_setup,
            start_setup,
            data_hold,
            start_hold,
            bus_free,
            hold,
            spike,
        ] = match (source_hz, speed) {
            (19_200_000, Speed::Standard) => [78, 114, 28, 28, 10, 77, 118, 6, 1],
            (19_200_000, Speed::Fast) => [20, 28, 21, 21, 13, 18, 32, 6, 3],
            (37_500_000, Speed::Standard) => [201, 174, 204, 231, 22, 162, 227, 6, 3],
            (37_500_000, Speed::Fast) => [38, 56, 40, 40, 22, 35, 62, 6, 3],
            (37_500_000, Speed::FastPlus) => [16, 22, 17, 18, 16, 15, 24, 3, 3],
            _ => return None,
        };
        Some(Self {
            high,
            low,
            stop_setup,
            start_setup,
            data_hold,
            start_hold,
            bus_free,
            read_hold: hold as u8,
            spike: spike as u8,
            stretch: true,
        })
    }
    /// Register order SCL, SDA0, SDA1, SDA2, MISC.
    pub const fn words(self) -> core::result::Result<[u32; 5], Invalid> {
        if self.high == 0 || self.low == 0 || self.read_hold > 15 || self.spike > 15 {
            return Err(Invalid::Timing);
        }
        Ok([
            (self.high as u32) << 16 | self.low as u32,
            (self.stop_setup as u32) << 16 | self.start_setup as u32,
            (self.data_hold as u32) << 16 | self.start_hold as u32,
            self.bus_free as u32,
            (self.stretch as u32) << 8 | (self.read_hold as u32) << 4 | self.spike as u32,
        ])
    }
}

pub use i2c::batch::Write;

/// Start a batch on a CSID line event using SET_CID_SYNC_TIMER.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncPoint {
    /// CSID timer selector, zero through three.
    pub csid: u8,
    /// Channel ID.
    pub cid: u8,
    /// Line at which execution may start.
    pub line: u16,
}

/// One atomic command RAM submission. The read destination is supplied
/// when servicing the transfer, so no request borrows the controller.
#[derive(Debug, Clone, Copy)]
pub enum Operation<'a> {
    /// One contiguous write. Long writes use the continuation opcode.
    Write(&'a [u8]),
    /// Optional 1..3 byte register address, repeated START and read.
    Read {
        /// Register address bytes in wire order, empty for a bare read.
        prefix: &'a [u8],
        /// Exact number of read bytes.
        len: usize,
    },
    /// One or more writes to the same target, each with a STOP.
    Batch {
        /// Register writes and optional inter-command delays.
        writes: &'a [Write<'a>],
        /// Optional line synchronisation on queue one.
        sync: Option<SyncPoint>,
    },
}

/// The Linux CCI_I2C_* command words.
pub mod command {
    /// Slave address and retry limit.
    pub const SET_PARAM: u32 = 1;
    /// Cycle delay.
    pub const WAIT: u32 = 2;
    /// Line delay.
    pub const WAIT_SYNC: u32 = 3;
    /// Acquire the master.
    pub const LOCK: u32 = 6;
    /// Release the master.
    pub const UNLOCK: u32 = 7;
    /// Completion with interrupt enabled.
    pub const REPORT: u32 = 8 | 1 << 8 | 1 << 9;
    /// I²C write.
    pub const WRITE: u32 = 9;
    /// I²C read.
    pub const READ: u32 = 10;
    /// I²C write without generating STOP.
    pub const WRITE_DISABLE_P: u32 = 11;
}

/// Maximum data in a write packet, including the target register address.
pub const PACKET: usize = 11;

/// Linux `cam_cci_data_queue`. The special count 15 keeps a long write
/// open for the next packet. Unused lanes in the final word are zero.
#[inline]
pub fn packet(bytes: &[u8], more: bool) -> core::result::Result<([u32; 3], usize), Invalid> {
    let n = bytes.len();
    if n == 0 || n > PACKET || (more && n != PACKET) {
        return Err(Invalid::Length(n));
    }
    let mut words = [0; 3];
    words[0] = command::WRITE | (if more { 15 } else { n as u32 }) << 4;
    for (index, byte) in bytes.iter().copied().enumerate() {
        let i = index + 1;
        words[i / 4] |= u32::from(byte) << ((i % 4) * 8);
    }
    Ok((words, (n + 1).div_ceil(4)))
}

/// WAIT cycles rounded up so a programmed hold is never shortened.
#[inline]
pub const fn wait_word(source_hz: u32, delay_us: u32) -> core::result::Result<u32, Invalid> {
    // Exact reduced ratios for the two characterised clock sources.
    // Keep the fractional part narrow on 32-bit controllers.
    let delay = delay_us as u64;
    let cycles = match source_hz {
        19_200_000 => 19 * delay + delay_us.div_ceil(5) as u64,
        37_500_000 => 37 * delay + delay_us.div_ceil(2) as u64,
        _ => (source_hz as u64 * delay).div_ceil(1_000_000),
    };
    if cycles == 0 || cycles >= 1 << 28 {
        return Err(Invalid::Delay(delay_us));
    }
    Ok((cycles as u32) << 4 | command::WAIT)
}

/// One tag byte precedes the data in the read FIFO.
#[inline]
#[must_use]
pub const fn read_words(len: u16) -> u32 {
    (len as u32) / 4 + 1
}

/// Validated size and target of an operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// Hardware queue to load.
    pub queue: Queue,
    /// Expected CUR_WORD_CNT before starting.
    pub words: u32,
    /// Read bytes expected, zero for writes.
    pub receive: u16,
    /// Optional CID timer setting.
    pub sync: Option<SyncPoint>,
}

fn count(data: &[u8], used: usize, capacity: usize) -> Result<usize> {
    if data.is_empty() {
        return Err(Invalid::Length(0).into());
    }
    let packets = (data.len() - 1) / PACKET;
    let tail = (data.len() - 1) % PACKET + 1;
    let need = used + packets * 3 + (tail + 1).div_ceil(4);
    // Linux BURST_MIN_FREE_SIZE requires more than eight free words
    // before issuing a packet with the continuation count.
    if need > capacity || (packets > 0 && used + 3 * (packets - 1) + 9 > capacity) {
        return Err(Invalid::Full {
            need: if packets == 0 {
                need
            } else {
                need.max(used + packets * 3 + 6)
            },
            have: capacity,
        }
        .into());
    }
    Ok(need)
}

impl Operation<'_> {
    /// Check every packet, delay and queue bound before touching hardware.
    pub fn plan(self, version: Revision, hz: u32) -> Result<Plan> {
        let sync = if let Self::Batch { sync, .. } = self {
            sync
        } else {
            None
        };
        if let Some(p) = sync
            && p.csid >= 4
        {
            return Err(Invalid::Sync(p.csid).into());
        }
        let queue = if sync.is_some() || matches!(self, Self::Read { .. }) {
            Queue::Sync
        } else {
            Queue::Priority
        };
        let cap = version.capacity(queue);
        let mut receive = 0;
        // SET_PARAM followed by LOCK or WAIT_SYNC. The continuation
        // watermark counts only the words already resident in the queue.
        let mut used = 2;
        match self {
            Self::Read { prefix, len } => {
                if prefix.len() > 3 {
                    return Err(Invalid::Prefix(prefix.len()).into());
                }
                if len == 0 || len > version.max_read() {
                    return Err(Invalid::Length(len).into());
                }
                used = 4 + usize::from(!prefix.is_empty());
                receive = len as u16;
            }
            Self::Write(bytes) => used = count(bytes, used, cap)?,
            Self::Batch { writes, .. } => {
                if writes.is_empty() {
                    return Err(Invalid::Length(0).into());
                }
                for w in writes {
                    used = count(w.data, used, cap)?;
                    if w.delay_us != 0 {
                        wait_word(hz, w.delay_us)?;
                        used += 1;
                    }
                }
            }
        }
        if receive == 0 {
            // REPORT and the optional UNLOCK.
            used += if sync.is_some() { 1 } else { 2 };
        }
        if used > cap {
            return Err(Invalid::Full {
                need: used,
                have: cap,
            }
            .into());
        }
        Ok(Plan {
            queue,
            words: used as u32,
            receive,
            sync,
        })
    }

    pub(crate) fn emit(self, hz: u32, push: &mut impl FnMut(u32)) -> Result<()> {
        use command as c;
        fn write(push: &mut impl FnMut(u32), data: &[u8]) -> Result<()> {
            let mut chunks = data.chunks(PACKET).peekable();
            while let Some(chunk) = chunks.next() {
                let (words, n) = packet(chunk, chunks.peek().is_some())?;
                for &v in &words[..n] {
                    push(v);
                }
            }
            Ok(())
        }
        match self {
            Self::Read { prefix, len } => {
                if !prefix.is_empty() {
                    let mut v = c::WRITE_DISABLE_P | (prefix.len() as u32) << 4;
                    for (i, &b) in prefix.iter().enumerate() {
                        v |= u32::from(b) << ((i + 1) * 8);
                    }
                    push(v);
                }
                push(c::READ | (len as u32) << 4);
            }
            Self::Write(data) => write(push, data)?,
            Self::Batch { writes, .. } => {
                for w in writes {
                    write(push, w.data)?;
                    if w.delay_us != 0 {
                        push(wait_word(hz, w.delay_us)?);
                    }
                }
            }
        }
        Ok(())
    }
}
