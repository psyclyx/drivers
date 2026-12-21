//! Bounded read, capture rearm, IRQ clear and owner-side event
//! classification. Linux `cam_tfe_csid_irq` and
//! `cam_tfe_csid_enable_path_for_init_frame_drop`.

use crate::{
    Controller, Error, Fault, Halt, Invalid, Path, Paths, Result, State, ctrl::read, regs as r,
};
use hw::{Diag, Mmio, lifecycle::enter};

hw::flags! {
    /// CSI-2 receiver interrupt status.
    pub struct Receiver(u32) {
        /// End of transmission on lane 0.
        EOT0=0,"EOT0";
        /// End of transmission on lane 1.
        EOT1=1,"EOT1";
        /// End of transmission on lane 2.
        EOT2=2,"EOT2";
        /// End of transmission on lane 3.
        EOT3=3,"EOT3";
        /// Start of transmission on lane 0.
        SOT0=4,"SOT0";
        /// Start of transmission on lane 1.
        SOT1=5,"SOT1";
        /// Start of transmission on lane 2.
        SOT2=6,"SOT2";
        /// Start of transmission on lane 3.
        SOT3=7,"SOT3";
        /// Long packet captured.
        LONG=8,"LONG";
        /// Short packet captured.
        SHORT=9,"SHORT";
        /// C-PHY header captured.
        CPHY=10,"CPHY";
        /// C-PHY end error.
        CPHY_EOT=11,"CPHY_EOT";
        /// C-PHY start error.
        CPHY_SOT=12,"CPHY_SOT";
        /// C-PHY header CRC.
        CPHY_CRC=13,"CPHY_CRC";
        /// Corrected ECC.
        ECC_WARNING=14,"ECC_WARNING";
        /// Lane 0 FIFO overflow.
        FIFO0=15,"FIFO0";
        /// Lane 1 FIFO overflow.
        FIFO1=16,"FIFO1";
        /// Lane 2 FIFO overflow.
        FIFO2=17,"FIFO2";
        /// Lane 3 FIFO overflow.
        FIFO3=18,"FIFO3";
        /// Payload CRC error.
        CRC=19,"CRC";
        /// Uncorrected header ECC.
        ECC=20,"ECC";
        /// Ambiguous channel mapping.
        MULTI=21,"MULTI";
        /// Unmapped channel.
        UNMAPPED=22,"UNMAPPED";
        /// Stream ended early.
        UNDERFLOW=23,"UNDERFLOW";
        /// Unbounded frame.
        UNBOUNDED=24,"UNBOUNDED";
        /// Receiver reset done.
        RESET=27,"RESET";
    }
}

impl Receiver {
    /// Lane FIFO overflow requires immediate receiver shutdown.
    pub const FATAL: Self = Self(0x0007_8000);
    /// Each asserted bit contributes to the synchronization error budget.
    pub const FRAMING: Self = Self((3 << 11) | (3 << 23));
    /// Additional optional lane-edge, corrected ECC and unmapped events.
    pub const DIAGNOSTICS: Self = Self(0xff | (1 << 14) | (1 << 22));
    /// Default receiver status in `cam_tfe_csid_enable_csi2`.
    pub const NORMAL: Self =
        Self(Self::FATAL.0 | Self::FRAMING.0 | (1 << 13) | (7 << 19) | (1 << 27));

    /// Updated framing-error count and fatal-error decision.
    #[inline]
    #[must_use]
    pub fn classify(self, count: u16, max: u8) -> (u16, bool) {
        let n = count.saturating_add((self.0 & Self::FRAMING.0).count_ones() as u16);
        (n, n > u16::from(max) || self.intersects(Self::FATAL))
    }
}

hw::flags! {
    /// Per-path interrupt status. Two event bits change meaning by path.
    pub struct PathIrq(u32) {
        /// Path reset complete.
        RESET=1,"RESET";
        /// Path FIFO overflow.
        FIFO=2,"FIFO";
        /// Input end of frame.
        EOF=9,"EOF";
        /// Input end of line.
        EOL=10,"EOL";
        /// Input start of line.
        SOL=11,"SOL";
        /// Input start of frame.
        SOF=12,"SOF";
        /// Pixel cross-clock interface violation.
        IPP_CCIF=15,"IPP_CCIF";
        /// Pixel overflow or raw path frame drop.
        IPP_OVERFLOW_RDI_DROP=16,"IPP_OVERFLOW_RDI_DROP";
        /// Pixel frame drop or raw path overflow.
        IPP_DROP_RDI_OVERFLOW=17,"IPP_DROP_RDI_OVERFLOW";
        /// Raw cross-clock interface violation.
        RDI_CCIF=18,"RDI_CCIF";
    }
}

impl PathIrq {
    /// Programmable line and frame events.
    pub const LINES: Self = Self(0xf << 9);
    /// Path-specific overflow indication.
    #[must_use]
    pub const fn overflow(self, p: Path) -> bool {
        self.intersects(match p {
            Path::Ipp => Self::IPP_OVERFLOW_RDI_DROP,
            _ => Self::IPP_DROP_RDI_OVERFLOW,
        })
    }
    /// Path-specific dropped frame indication.
    #[must_use]
    pub const fn dropped(self, p: Path) -> bool {
        self.intersects(match p {
            Path::Ipp => Self::IPP_DROP_RDI_OVERFLOW,
            _ => Self::IPP_OVERFLOW_RDI_DROP,
        })
    }
}

/// Captured data identifier and 16-bit packet field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// CSI-2 data identifier with two low channel bits.
    pub di: u8,
    /// Word count for a long packet or payload for a short packet.
    pub data: u16,
}
impl Header {
    /// Parse a CSID header register.
    #[must_use]
    pub const fn from_word(v: u32) -> Self {
        Self {
            di: (v >> 16) as u8,
            data: v as u16,
        }
    }
    /// Virtual channel.
    #[must_use]
    pub const fn vc(self) -> u8 {
        self.di >> 6
    }
    /// Six-bit data type.
    #[must_use]
    pub const fn dt(self) -> u8 {
        self.di & 63
    }
}

/// Optional captured headers, including error protection fields.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Captured {
    /// Short header and ECC register.
    pub short: Option<(Header, u32)>,
    /// Long header, ECC register, calculated CRC and received CRC.
    pub long: Option<(Header, u32, u16, u16)>,
    /// C-PHY header.
    pub trio: Option<Header>,
}

/// All latch banks and associated packet metadata.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Irq {
    /// Global reset completion.
    pub top: u32,
    /// CSI-2 receiver status.
    pub rx: Receiver,
    /// Forwarding status in [`Path::ALL`] order.
    pub path: [PathIrq; 4],
    /// Capture registers before rearm.
    pub captured: Captured,
}
impl Irq {
    /// No asserted status banks.
    #[must_use]
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.top == 0 && self.rx.is_empty() && self.path == [PathIrq::NONE; 4]
    }
}

/// One dispatch result. Raw status remains available to the owner.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Events {
    /// Acknowledged snapshot.
    pub irq: Irq,
    /// Input frame starts.
    pub sof: Paths,
    /// Input frame ends.
    pub eof: Paths,
    /// Initial frame-drop targets reached.
    pub resumed: Paths,
    /// Path FIFO overflow issued an immediate halt.
    pub halted: Paths,
    /// Other path errors and ordering violations.
    pub errors: Paths,
}

#[inline]
fn capture<M: Mmio>(m: &M, rx: Receiver) -> Result<Captured> {
    let mut data = Captured::default();
    let mut reset = 0;
    if rx.intersects(Receiver::LONG) {
        let header = Header::from_word(m.read(r::RX_LONG));
        let ecc = m.read(r::RX_LONG.at(1, 4));
        let crc = m.read(r::RX_LONG.at(2, 4));
        data.long = Some((header, ecc, (crc >> 16) as u16, crc as u16));
        reset |= 1 << 1;
    }
    if rx.intersects(Receiver::SHORT) {
        let header = Header::from_word(m.read(r::RX_SHORT));
        data.short = Some((header, m.read(r::RX_SHORT.at(1, 4))));
        reset |= 1 << 2;
    }
    if rx.intersects(Receiver::CPHY) {
        data.trio = Some(Header::from_word(m.read(r::RX_CPHY)));
        reset |= 1 << 3;
    }
    if reset != 0 {
        // CRC and ECC may legally contain all ones. Confirm presence separately.
        read(m, r::HW_VERSION)?;
        m.write(r::RX_RST_STROBES, reset);
    }
    Ok(data)
}

#[inline]
pub(crate) fn take<M: Mmio>(m: &M, pixel: bool) -> Result<Irq> {
    let mut irq = Irq {
        top: read(m, r::TOP_IRQ_STATUS)?,
        rx: Receiver(read(m, r::RX_IRQ_STATUS)?),
        ..Irq::default()
    };
    for p in Path::ALL {
        if p != Path::Ipp || pixel {
            irq.path[p as usize] = PathIrq(read(m, p.irq(r::PATH_IRQ_STATUS))?);
        }
    }
    if !irq.is_empty() {
        m.write(r::TOP_IRQ_CLEAR, irq.top);
        m.write(r::RX_IRQ_CLEAR, irq.rx.0);
        for p in Path::ALL {
            if p != Path::Ipp || pixel {
                m.write(p.irq(r::PATH_IRQ_CLEAR), irq.path[p as usize].0);
            }
        }
        m.write(r::IRQ_CMD, 1);
        // Clear status before rearming the capture slots for a new packet.
        irq.captured = capture(m, irq.rx)?;
    }
    Ok(irq)
}

/// Interrupt-only access. IPP availability comes from the owner.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    pixel: bool,
}
impl<M: Mmio> IrqHandle<M> {
    /// Snapshot and acknowledge every populated bank.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        take(&self.regs, self.pixel)
    }
}

impl<M: Mmio> Controller<M> {
    /// Obtain a minimal handle for the interrupt handler.
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            pixel: self.cfg.pixel_pipe,
        }
    }
    /// Snapshot and service all banks on a polling owner.
    #[inline]
    pub fn poll<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Events> {
        self.live()?;
        self.on_irq(h, take(&self.regs, self.cfg.pixel_pipe))
    }

    /// Advance initial frame skips and isolate failed paths. A fatal
    /// receiver error disables forwarding until a full reconfiguration.
    #[inline]
    pub fn on_irq<H: Diag + ?Sized>(&mut self, h: &H, snapshot: Result<Irq>) -> Result<Events> {
        if snapshot == Err(Error::Gone) {
            return Err(self.fail(h, Error::Gone));
        }
        self.live()?;
        let irq = snapshot?;
        let mut event = Events {
            irq,
            ..Events::default()
        };
        let (count, fatal) = irq.rx.classify(self.errors, self.cfg.max_errors);
        self.errors = count;
        if fatal {
            return Err(self.fail(h, Fault::Receiver(irq.rx.0).into()));
        }
        for p in Path::ALL {
            if !self.active.intersects(p.flag()) {
                continue;
            }
            let i = p as usize;
            let bits = irq.path[i];
            if bits.is_empty() {
                continue;
            }
            let program = self.plan.programs[i].ok_or(Invalid::Paths(p.flag().0))?;
            if bits.intersects(PathIrq::SOF) {
                event.sof |= p.flag();
            }
            if bits.intersects(PathIrq::EOF) {
                event.eof |= p.flag();
            }
            if bits.overflow(p) || bits.intersects(PathIrq::IPP_CCIF | PathIrq::RDI_CCIF) {
                event.errors |= p.flag();
            }
            if bits.intersects(PathIrq::FIFO) {
                self.regs.write(p.irq(r::PATH_IRQ_MASK), 0);
                if let Some(cmd) = program.mode.halt(Halt::Immediate) {
                    self.regs.write(p.reg(r::PATH_CTRL), cmd);
                }
                self.active = self.active.without(p.flag());
                self.failed |= p.flag();
                event.halted |= p.flag();
                continue;
            }
            if self.skips[i] > 0 && bits.intersects(PathIrq::SOF) {
                self.skips[i] -= 1;
                if self.skips[i] == 0 {
                    self.regs.write(p.reg(r::PATH_CTRL), program.mode.resume());
                    self.regs.write(p.irq(r::PATH_IRQ_MASK), program.irq.0);
                    event.resumed |= p.flag();
                }
            }
        }
        if self.active.is_empty() && self.state == State::Running {
            enter(h, &mut self.state, State::Ready);
        }
        Ok(event)
    }
}
