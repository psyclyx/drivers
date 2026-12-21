//! Pure receiver and path encoding from `cam_tfe_csid530.h`,
//! `cam_tfe_csid_get_format_ipp`, `cam_tfe_csid_get_format_rdi` and
//! `cam_tfe_csid_cid_get`. All routes share a physical input.
use crate::{Invalid, PathIrq, Receiver, Result, Unsupported};
use core::time::Duration;
use csi2::{Lanes, PacketId, Phy, Raw};
use hw::{
    Bound,
    time::{ms, us},
};

/// Hardware path order, starting with the image pixel processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Path {
    /// Image pixel path.
    Ipp,
    /// Raw data interface zero.
    Rdi0,
    /// Raw data interface one.
    Rdi1,
    /// Raw data interface two.
    Rdi2,
}
impl Path {
    /// All four banks in register order.
    pub const ALL: [Self; 4] = [Self::Ipp, Self::Rdi0, Self::Rdi1, Self::Rdi2];
    /// Bitmap for a single path.
    #[must_use]
    pub const fn flag(self) -> Paths {
        Paths(1 << self as u8)
    }
}

hw::flags! {
    /// Selected forwarding paths.
    pub struct Paths(u8) {
        /// Image pixel path.
        IPP=0,"IPP";
        /// Raw data 0.
        RDI0=1,"RDI0";
        /// Raw data 1.
        RDI1=2,"RDI1";
        /// Raw data 2.
        RDI2=3,"RDI2";
    }
}

/// Register-ready crop uses inclusive end coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Crop {
    /// First column.
    pub left: u16,
    /// First line.
    pub top: u16,
    /// Width before any downstream subsampling.
    pub width: u16,
    /// Height.
    pub height: u16,
    /// Generate EOF at the end of the crop.
    pub early_eof: bool,
}
impl Crop {
    /// Horizontal and vertical start/end pairs.
    #[inline]
    pub fn words(self) -> Result<[u32; 2]> {
        fn pair(first: u16, len: u16) -> Result<u32> {
            let last = first
                .checked_add(len.checked_sub(1).ok_or(Invalid::Crop)?)
                .ok_or(Invalid::Crop)?;
            Ok(u32::from(first) | (u32::from(last) << 16))
        }
        Ok([pair(self.left, self.width)?, pair(self.top, self.height)?])
    }
}

/// Pixel-path synchronization with another frontend.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Local start and stop.
    #[default]
    Local,
    /// Coordinate two pixel paths.
    Master,
    /// Follow the master's boundary command.
    Slave,
}
impl Mode {
    /// IPP halt mode and source selector.
    #[must_use]
    pub const fn control(self) -> u32 {
        match self {
            Self::Local => 0,
            Self::Master => 0x38,
            Self::Slave => 0x0c,
        }
    }
    /// A local start or the master's linked start.
    #[must_use]
    pub const fn resume(self) -> u32 {
        match self {
            Self::Slave => self.control(),
            _ => self.control() | 1,
        }
    }
    /// Stop command. A slave follows the master at frame boundaries.
    #[must_use]
    pub const fn halt(self, how: Halt) -> Option<u32> {
        match (self, how) {
            (Self::Slave, Halt::Boundary) => None,
            (Self::Slave, Halt::Immediate) => Some(0x0a),
            (_, Halt::Boundary) => Some(self.control()),
            (_, Halt::Immediate) => Some(self.control() | 2),
        }
    }
}

/// Requested halt boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Halt {
    /// Let the current frame finish.
    Boundary,
    /// Abort without waiting for EOF.
    Immediate,
}

/// One forwarding mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// IPP pixel store with optional crop and dual-frontend synchronization.
    Pixels {
        /// Optional inclusive-coordinate crop.
        crop: Option<Crop>,
        /// Local, master or slave.
        mode: Mode,
    },
    /// RDI bypass. Preserve the complete long-packet payload as bytes.
    Packed,
    /// Decode RAW6/8 to plain 8 bits and RAW10/12/14/16 to plain 16.
    Plain,
}

/// Packet filter and destination policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Virtual channel and packet data type.
    pub packet: PacketId,
    /// Destination format.
    pub output: Output,
    /// Number of input SOFs to skip before resuming an RDI.
    /// For an independent RDI accompanying a split pixel job, Linux
    /// `cam_tfe_csid_enable_rdi_path` drops one frame.
    pub skip: u8,
    /// Optional frame and line interrupts.
    pub events: PathIrq,
}

impl Route {
    /// Start on the first frame and report SOF and EOF.
    #[must_use]
    pub const fn new(packet: PacketId, output: Output) -> Self {
        Self {
            packet,
            output,
            skip: 0,
            events: PathIrq::SOF.with(PathIrq::EOF),
        }
    }

    fn decoded(self, ipp: bool) -> Result<(u32, u32)> {
        let format = self.packet.dt();
        let code = match format.raw() {
            Some(Raw::Bits6) => 0,
            Some(Raw::Bits8) => 1,
            Some(Raw::Bits10) => 2,
            Some(Raw::Bits12) => 3,
            Some(Raw::Bits14) if !ipp => 4,
            Some(Raw::Bits16) if !ipp => 5,
            _ => return Err(Unsupported::Format(format.bits()).into()),
        };
        Ok((code, u32::from(code >= 2)))
    }

    /// Encode one path with a previously reserved CID.
    pub fn program(self, path: Path, cid: u8) -> Result<Program> {
        let vc = self.packet.vc();
        let dt = self.packet.dt();
        if vc > 3 {
            return Err(Unsupported::Channel(vc).into());
        }
        if dt.short() {
            return Err(Unsupported::Format(dt.bits()).into());
        }
        if cid >= 4 {
            return Err(Invalid::Route(path as u8).into());
        }
        if !self.events.without(PathIrq::LINES).is_empty() {
            return Err(Invalid::Events(self.events.0).into());
        }
        let mut cfg =
            1 << 31 | u32::from(cid) << 27 | u32::from(vc) << 22 | u32::from(dt.bits()) << 16;
        let mut mode = Mode::Local;
        let mut window = None;
        let mut irq = PathIrq::RESET | PathIrq::FIFO | self.events;
        match self.output {
            Output::Pixels { crop, mode: sync } => {
                if path != Path::Ipp || self.skip != 0 {
                    return Err(Invalid::Route(path as u8).into());
                }
                let (format, _) = self.decoded(true)?;
                mode = sync;
                cfg |= format << 12 | 1 << 7 | 1 << 1;
                if let Some(area) = crop {
                    window = Some(area.words()?);
                    cfg |= 1 << 5 | 1 << 6 | u32::from(area.early_eof) << 29;
                }
                irq |= PathIrq::IPP_CCIF | PathIrq::IPP_OVERFLOW_RDI_DROP;
            }
            Output::Packed | Output::Plain => {
                if path == Path::Ipp {
                    return Err(Invalid::Route(path as u8).into());
                }
                let (format, plain) = if self.output == Output::Packed {
                    (15, 0)
                } else {
                    self.decoded(false)?
                };
                cfg |= format << 12 | plain << 10 | 1 << 2 | 1;
                irq |= PathIrq::IPP_DROP_RDI_OVERFLOW | PathIrq::RDI_CCIF;
            }
        }
        Ok(Program {
            cfg,
            window,
            mode,
            irq,
            skip: self.skip,
        })
    }
}

/// Complete path settings, resolved before reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Program {
    /// CFG0 including PATH_EN.
    pub cfg: u32,
    /// HCROP and VCROP.
    pub window: Option<[u32; 2]>,
    /// Master/slave selection.
    pub mode: Mode,
    /// Run-time interrupt mask after any initial frame drops.
    pub irq: PathIrq,
    /// Initial SOF countdown.
    pub skip: u8,
}
impl Program {
    /// Hardware channel slot.
    #[must_use]
    pub const fn cid(self) -> u8 {
        ((self.cfg >> 27) & 3) as u8
    }
}

/// Receiver packet capture selection. One filter per packet class.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Capture {
    /// Record short packets on one channel.
    pub short: Option<u8>,
    /// Match a long packet.
    pub long: Option<PacketId>,
    /// Match a C-PHY header.
    pub trio: Option<PacketId>,
}
impl Capture {
    /// RX_CAPTURE_CTRL and additional IRQ bits.
    pub fn words(self, phy: Phy) -> Result<(u32, Receiver)> {
        let mut ctrl = 0;
        let mut mask = Receiver::NONE;
        if let Some(vc) = self.short {
            if vc > 3 {
                return Err(Unsupported::Channel(vc).into());
            }
            ctrl |= 2 | u32::from(vc) << 12;
            mask |= Receiver::SHORT;
        }
        if let Some(p) = self.long {
            if p.extension() != 0 || p.dt().short() {
                return Err(Invalid::Capture.into());
            }
            ctrl |= 1 | u32::from(p.di()) << 4;
            mask |= Receiver::LONG;
        }
        if let Some(p) = self.trio {
            if p.extension() != 0 || phy != Phy::Cphy {
                return Err(Invalid::Capture.into());
            }
            ctrl |= 4 | u32::from(p.di()) << 14;
            mask |= Receiver::CPHY;
        }
        Ok((ctrl, mask))
    }
}

/// Reset, quiesce and split-counter sampling bounds.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Poll for hardware reset, retaining software registers.
    pub logic: Bound,
    /// Register-reset and path-reset completion.
    pub reset: Bound,
    /// Register settlement after the configuration reset.
    pub settle: Duration,
    /// HALT status after command.
    pub halt: Bound,
    /// Retry a changing high timestamp word.
    pub timestamp: Bound,
}
impl Timeouts {
    /// Linux reset and halt timings. Timestamp retries use the same
    /// 100 ms watchdog as polling, with a microsecond between attempts.
    pub const LINUX: Self = Self {
        logic: Bound::new(ms(100), ms(1)),
        reset: Bound::new(ms(1000), ms(1)),
        settle: ms(3),
        halt: Bound::new(ms(100), ms(1)),
        timestamp: Bound::new(ms(100), us(1)),
    };
}

/// Shared CSI-2 receiver with up to four path filters.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Physical input number, zero through three.
    pub phy: u8,
    /// Lane order, count and signaling.
    pub lanes: Lanes,
    /// Availability of the optional IPP bank, from platform capabilities.
    pub pixel_pipe: bool,
    /// Packet routes in [`Path::ALL`] order.
    pub routes: [Option<Route>; 4],
    /// Optional diagnostic filters.
    pub capture: Capture,
    /// Additional receiver status enables, for example per-lane SOT.
    pub diagnostics: Receiver,
    /// Tolerated reception and framing faults before stopping the receiver.
    pub max_errors: u8,
    /// Explicit hardware ID check, if known.
    pub expected: Option<u32>,
    /// Control waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// No active routes. Add one or more using [`Self::route`].
    #[must_use]
    pub const fn new(phy: u8, lanes: Lanes) -> Self {
        Self {
            phy,
            lanes,
            pixel_pipe: true,
            routes: [None; 4],
            capture: Capture {
                short: None,
                long: None,
                trio: None,
            },
            diagnostics: Receiver::NONE,
            max_errors: 5,
            expected: None,
            timeouts: Timeouts::LINUX,
        }
    }

    /// Set or replace a path.
    #[must_use]
    pub const fn route(mut self, path: Path, route: Route) -> Self {
        self.routes[path as usize] = Some(route);
        self
    }

    /// RX_CFG0. The v5.3 decoder uses one-based PHY selectors.
    pub fn receiver(&self) -> Result<u32> {
        if self.phy >= 4 {
            return Err(Invalid::Phy(self.phy).into());
        }
        Ok(u32::from(self.lanes.count() - 1)
            | (u32::from(self.lanes.assignment()) << 4)
            | (u32::from(self.phy + 1) << 20)
            | (u32::from(self.lanes.phy() == Phy::Cphy) << 24))
    }

    /// Allocate matching packet IDs to the same CID and prevalidate
    /// every control and data path before the first access.
    pub fn plan(&self) -> Result<Plan> {
        let time = self.timeouts;
        for bound in [time.logic, time.reset, time.halt, time.timestamp] {
            if !bound.is_paced() {
                return Err(Invalid::Interval.into());
            }
        }
        if self.diagnostics.0 & !Receiver::DIAGNOSTICS.0 != 0 {
            return Err(Invalid::Events(self.diagnostics.0).into());
        }
        let (capture, extra) = self.capture.words(self.lanes.phy())?;
        let mut plan = Plan {
            rx: self.receiver()?,
            capture,
            irq: Receiver::NORMAL | self.diagnostics | extra,
            programs: [None; 4],
            paths: Paths::NONE,
        };
        let mut ids = [None; 4];
        for p in Path::ALL {
            let Some(route) = self.routes[p as usize] else {
                continue;
            };
            if p == Path::Ipp && !self.pixel_pipe {
                return Err(Unsupported::Pixel.into());
            }
            let cid = ids
                .iter()
                .position(|x| x.is_none() || *x == Some(route.packet))
                .ok_or(Invalid::Route(p as u8))?;
            ids[cid] = Some(route.packet);
            plan.programs[p as usize] = Some(route.program(p, cid as u8)?);
            plan.paths |= p.flag();
        }
        if plan.paths.is_empty() {
            return Err(Invalid::Paths(0).into());
        }
        Ok(plan)
    }
}

/// Resolved receiver and path settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// RX_CFG0.
    pub rx: u32,
    /// Capture filter word.
    pub capture: u32,
    /// Receiver interrupt enable bits.
    pub irq: Receiver,
    /// All configured paths.
    pub paths: Paths,
    /// Per-path words, indexed in [`Path::ALL`] order.
    pub programs: [Option<Program>; 4],
}
impl Plan {
    /// Settings for one enabled path.
    pub fn program(&self, p: Path) -> Result<Program> {
        self.programs[p as usize].ok_or_else(|| Invalid::Paths(p.flag().0).into())
    }
}
