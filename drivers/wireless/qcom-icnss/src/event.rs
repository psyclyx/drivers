//! Firmware notices and persistent identity. The driver copies the short
//! strings because the next reply reuses the same datagram buffer.
use crate::{Fault, Hang, Msa, Result};
use qmi::wlfw::{self, Capabilities, Chip, Indication, Pins};

/// Bounded string supplied by the firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Text<const N: usize> {
    len: usize,
    bytes: [u8; N],
}
impl<const N: usize> Text<N> {
    fn copy(v: &[u8]) -> Self {
        let mut bytes = [0; N];
        let len = v.len().min(N);
        bytes[..len].copy_from_slice(&v[..len]);
        Self { len, bytes }
    }
    /// Bytes without a terminator or UTF-8 assumption.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// Firmware identity retained for board data selection.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Identity {
    /// RF chip ID and family.
    pub chip: Option<Chip>,
    /// Board identifier if supplied.
    pub board: Option<u32>,
    /// SoC identifier.
    pub soc: Option<u32>,
    /// Firmware revision.
    pub revision: Option<u32>,
    /// Firmware build timestamp.
    pub timestamp: Option<Text<32>>,
    /// Build identifier.
    pub build: Option<Text<128>>,
    /// Number of hardware MACs.
    pub macs: Option<u8>,
    /// Optional recommended voltage in mV.
    pub voltage_mv: Option<u32>,
    /// Capability flags.
    pub flags: Option<u64>,
    /// Time counter frequency.
    pub time_frequency: Option<u32>,
    /// RF chain support.
    pub chains: Option<u32>,
}
impl From<Capabilities<'_>> for Identity {
    fn from(c: Capabilities<'_>) -> Self {
        Self {
            chip: c.chip,
            board: c.board,
            soc: c.soc,
            revision: c.firmware.map(|fw| fw.version),
            timestamp: c.firmware.map(|fw| Text::copy(fw.timestamp)),
            build: c.build.map(Text::copy),
            macs: c.macs,
            voltage_mv: c.voltage_mv,
            flags: c.flags,
            time_frequency: c.time_frequency,
            chains: c.chain_capability,
        }
    }
}

/// Details of a requested firmware restart.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Restart {
    /// Reported cause.
    pub cause: Option<u8>,
    /// Requesting subsystem.
    pub subsystem: Option<u8>,
    /// Firmware source line.
    pub line: Option<u16>,
    /// Firmware function name.
    pub function: Option<Text<128>>,
}

/// Pending calibration transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationRequest {
    /// Send a cached file to the device.
    Download {
        /// Temperature index.
        file: u32,
        /// Optional expected size.
        size: Option<u32>,
        /// Location selector to echo.
        location: Option<u32>,
    },
    /// Fetch the named file from the device.
    Update {
        /// Temperature index.
        file: u32,
        /// Exact file size.
        size: u32,
        /// Expected location selector.
        location: Option<u32>,
    },
}

/// Most recent firmware indications. Consuming a reply never clears a
/// concurrent indication. [`crate::Controller::after_reset`] clears the epoch.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Notifications {
    /// Sticky out-of-band fatal request and early-crash indicators.
    pub crash: crate::Crash,
    /// MSA initialized.
    pub msa_ready: bool,
    /// Firmware memory ready.
    pub memory_ready: bool,
    /// Initialization done.
    pub init_done: bool,
    /// Firmware operational.
    pub ready: bool,
    /// Latest valid hang report.
    pub hang: Option<Hang>,
    /// Pin test results.
    pub pins: Option<Pins>,
    /// XO trim.
    pub xo: Option<u8>,
    /// Calibration finished.
    pub calibrated: bool,
    /// Uploaded calibration size.
    pub upload_size: Option<u64>,
    /// Latest restart details.
    pub restart: Option<Restart>,
}

/// Outcome of consuming one datagram.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notice {
    /// A known WLFW indication updated retained values.
    Updated(u16),
    /// An unrecognized firmware event.
    Unknown(u16),
    /// A different peer or an obsolete transaction.
    Stale,
    /// Firmware requested restart. Quiesce DMA and acknowledge.
    Restart,
}

pub(crate) struct Events<const N: usize> {
    pub(crate) latest: Notifications,
    queue: [Option<CalibrationRequest>; N],
    len: usize,
}
impl<const N: usize> Events<N> {
    pub(crate) fn new() -> Self {
        Self {
            latest: Notifications::default(),
            queue: [None; N],
            len: 0,
        }
    }
    pub(crate) fn registered(&mut self, status: u64) {
        self.latest.ready |= status & wlfw::status::FW_READY != 0;
        self.latest.msa_ready |= status & wlfw::status::MSA_READY != 0;
        self.latest.memory_ready |= status & wlfw::status::FW_MEM_READY != 0;
        self.latest.init_done |= status & wlfw::status::FW_INIT_DONE != 0;
    }
    pub(crate) fn peek(&self) -> Option<CalibrationRequest> {
        self.queue.first().copied().flatten()
    }
    pub(crate) fn pop(&mut self) {
        if self.len > 0 {
            self.queue.copy_within(1..self.len, 0);
            self.len -= 1;
            self.queue[self.len] = None;
        }
    }
    fn push(&mut self, req: CalibrationRequest) -> Result<()> {
        let slot = self.queue.get_mut(self.len).ok_or(Fault::Overflow)?;
        *slot = Some(req);
        self.len += 1;
        Ok(())
    }
    pub(crate) fn observe(&mut self, msa: Msa, event: Indication<'_>) -> Result<Notice> {
        let latest = &mut self.latest;
        match event {
            Indication::MsaReady(d) => {
                latest.msa_ready = true;
                if let Some(hang) = msa.hang(d) {
                    latest.hang = Some(hang);
                }
            }
            Indication::InitDone(d) => {
                latest.init_done = true;
                if let Some(hang) = msa.hang(d) {
                    latest.hang = Some(hang);
                }
            }
            Indication::Ready => latest.ready = true,
            Indication::MemoryReady => latest.memory_ready = true,
            Indication::Xo(xo) => latest.xo = Some(xo),
            Indication::Pins(pins) => latest.pins = Some(pins),
            Indication::Calibrated(size) => {
                latest.calibrated = true;
                latest.upload_size = size;
            }
            Indication::Download {
                file,
                size,
                location,
            } => self.push(CalibrationRequest::Download {
                file,
                size,
                location,
            })?,
            Indication::Update {
                file,
                size,
                location,
            } => self.push(CalibrationRequest::Update {
                file,
                size,
                location,
            })?,
            Indication::Restart(r) => {
                latest.ready = false;
                latest.restart = Some(Restart {
                    cause: r.cause,
                    subsystem: r.subsystem,
                    line: r.line,
                    function: r.function.map(Text::copy),
                });
                return Ok(Notice::Restart);
            }
        }
        Ok(Notice::Updated(event.id()))
    }
}
