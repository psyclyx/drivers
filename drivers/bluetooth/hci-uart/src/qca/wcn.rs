//! WCN7850 setup, and WCN786x by the same steps.
//!
//! linux: hci_qca.c qca_setup and qca_set_speed, btqca.c qca_uart_setup,
//! all for QCA_WCN7850. Nothing published describes the WCN786x setup, so
//! each step taken from its predecessor is a [`Carried`] flag the caller
//! has to grant.
use super::{BAUD, EDL};
use crate::{
    Controller, Detected, Error, Fault, Identity, Invalid, Result, State, Unsupported, Wait,
    ctrl::{Reply, drain},
    error::serial,
    ibs::Ibs,
    transport::Power as Runtime,
    wire::{
        Protocol,
        qca::{self, Baud, Layout, Mode, Nvm, Patch, SEGMENT, Version},
    },
};
use bt_hci::{BdAddr, Opcode, Quirks};
use hw::{Diag, Sleep, lifecycle::enter, wait};
use uart::{Flow, Line, Uart};

hw::flags! {
    /// Steps a WCN786x setup takes over from WCN7850 on trust. Without a
    /// flag its step is left out, or refused if the setup needs it.
    pub struct Carried(u16) {
        /// EDL requests are answered in a command completion that echoes
        /// the request. Always needed.
        REPLIES = 0, "replies";
        /// Command 0xfc48, its speed codes and the missing answer. Needed
        /// for any speed but the power-on one.
        SPEED = 1, "speed";
        /// TLV patch, 243-byte segments and the acknowledgement policy.
        PATCH = 2, "patch";
        /// NVM tags, with the line speed in byte one of the HCI tag.
        NVM = 3, "NVM";
        /// Board ID request. Needed for [`Board::Read`].
        BOARD = 4, "board";
        /// Firmware log switch 0xfc17. Left out without the flag.
        LOGGING = 5, "logging";
        /// Firmware label request. Left out without the flag.
        LABEL = 6, "label";
        /// Address command 0xfc14. Needed to provision an address.
        ADDRESS = 7, "address";
        /// In-band sleep, once an NVM asks for it. The phone's UART node
        /// wakes on 0xfd, the byte this protocol uses.
        SLEEP = 8, "sleep";
        /// Shutdown command 0xfc08.
        SHUTDOWN = 9, "shutdown";
        /// Simultaneous discovery and wideband speech. Not reported
        /// without the flag.
        FEATURES = 10, "features";
    }
}
impl Carried {
    /// Every step of the WCN7850 path.
    pub const WCN7850: Self = Self(0x7ff);
}

/// SoC IDs the vendor's audio driver lists for this radio, under its
/// project name Ganges. That the version reply carries the same number is
/// inferred: for WCN3950, WCN3991 and WCN6855 mainline compares the reply
/// with values of that vendor list's form.
/// linux: vendor btfm_swr_slave.h QCA_GANGES_SOC_ID_0100 and _0200.
pub const WCN786X: [u32; 2] = [0x4021_0100, 0x4021_0200];

/// Which WCN786x revisions to set up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Versions {
    /// Only [`WCN786X`].
    Listed,
    /// Whatever answers. An explicit choice, for the first contact.
    Any,
}
/// Radio on the UART, known from the board description.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// WCN7850, as mainline drives it. Mainline accepts every version.
    Wcn7850,
    /// WCN786x (Peach), its successor.
    Wcn786x {
        /// Steps the caller accepts without a source.
        carried: Carried,
        /// Accepted revisions.
        versions: Versions,
    },
}
impl Chip {
    /// This step may be taken.
    #[must_use]
    pub const fn grants(self, steps: Carried) -> bool {
        match self {
            Self::Wcn7850 => true,
            Self::Wcn786x { carried, .. } => carried.contains(steps),
        }
    }
    /// This SoC ID may be set up.
    #[must_use]
    pub const fn accepts(self, soc: u32) -> bool {
        match self {
            Self::Wcn7850
            | Self::Wcn786x {
                versions: Versions::Any,
                ..
            } => true,
            Self::Wcn786x { .. } => soc == WCN786X[0] || soc == WCN786X[1],
        }
    }
    pub(crate) fn require(self, steps: Carried) -> Result<()> {
        match self {
            Self::Wcn786x { carried, .. } if !self.grants(steps) => {
                Err(Unsupported::Carried(steps.without(carried)).into())
            }
            _ => Ok(()),
        }
    }
}

/// Source of the board ID that selects an NVM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Board {
    /// Ask the patched firmware. If it does not know, use the default.
    Read,
    /// Known to the host.
    Fixed(u16),
}
/// Caller-authenticated files for one radio revision. Every NVM comes from
/// [`Nvm::prepare_wcn7850`] with the same speed.
#[derive(Debug, Clone, Copy)]
pub struct Files<'a> {
    /// `hmtbtfw%02x.tlv` on WCN7850.
    pub patch: Patch<'a>,
    /// Default NVM, `hmtnv%02x.bin` on WCN7850.
    pub nvm: Option<Nvm<'a>>,
    /// NVMs by board ID, `hmtnv%02x.b%02x` on WCN7850.
    pub boards: &'a [(u16, Nvm<'a>)],
    /// Board choice.
    pub board: Board,
}
impl<'a> Files<'a> {
    fn all(&self) -> impl Iterator<Item = Nvm<'a>> + use<'a> {
        self.nvm
            .into_iter()
            .chain(self.boards.iter().map(|&(_, n)| n))
    }
    /// NVM for a board. IDs 0 and 0xffff mean an unprogrammed board, and a
    /// board without its own file gets the default too.
    /// linux: qca_get_nvm_name_by_board, qca_get_alt_nvm_file.
    pub fn select(&self, board: u16) -> Result<Nvm<'a>> {
        let own = self.boards.iter().find(|&&(id, _)| id == board);
        own.filter(|_| !matches!(board, 0 | 0xffff))
            .map(|&(_, nvm)| nvm)
            .or(self.nvm)
            .ok_or_else(|| Unsupported::Board(board).into())
    }
    /// Common speed and sleep request of a consistent set.
    fn check(&self) -> Result<(Baud, bool)> {
        let first = self.all().next().ok_or(Invalid::Firmware)?;
        if self.all().any(|n| n.layout() != Layout::Wcn7850) {
            return Err(Invalid::Version.into());
        }
        if self.all().any(|n| n.baud() != first.baud()) {
            return Err(Invalid::Baud.into());
        }
        Ok((first.baud(), self.all().any(Nvm::ibs)))
    }
}
/// Firmware policy after reading the version.
#[derive(Debug, Clone, Copy)]
pub enum Image<'a> {
    /// Keep the ROM firmware with no in-band sleep.
    Rom(Baud),
    /// Download these files.
    Files(Files<'a>),
}
/// Label of the running firmware, cut to 128 bytes.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Label {
    bytes: [u8; 128],
    len: u8,
}
impl Label {
    fn new(text: &[u8]) -> Self {
        let len = text.len().min(128);
        let mut bytes = [0; 128];
        bytes[..len].copy_from_slice(&text[..len]);
        Self {
            bytes,
            len: len as u8,
        }
    }
    /// The text as sent.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
}
impl core::fmt::Debug for Label {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "\"{}\"", self.bytes().escape_ascii())
    }
}
/// Result of a setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Booted {
    /// For the host stack.
    pub detected: Detected,
    /// Board ID that selected the NVM. None without files.
    pub board: Option<u16>,
    /// Firmware label, if asked for.
    pub label: Option<Label>,
}

impl Controller<'_> {
    /// Query the version of a WCN7850 or WCN786x at the power-on baud.
    /// Power it first, with an empty RX FIFO. A refused version fails the
    /// probe, so power-cycle before trying again with [`Versions::Any`].
    pub async fn probe_wcn<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        chip: Chip,
    ) -> Result<Version> {
        chip.require(Carried::REPLIES)?;
        if self.cfg.line.flow == Flow::Hold {
            return Err(Invalid::Policy.into());
        }
        self.begin(h, Protocol::Qca)?;
        let version = self.read_version(u, h, chip).await;
        self.identified(h, version.map(|v| Identity::Wcn(chip, v)))?;
        version
    }
    async fn read_version<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        chip: Chip,
    ) -> Result<Version> {
        let line = Line::new(Baud::BOOT.rate(), self.cfg.line.flow);
        u.set_line(h, line).await.map_err(serial)?;
        let version = Version::parse_complete(self.edl(u, h, 0x19).await?)?;
        if !chip.accepts(version.soc) {
            return Err(Unsupported::Version(version.soc).into());
        }
        Ok(version)
    }
    /// One EDL request without parameters.
    async fn edl<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        request: u8,
    ) -> Result<&[u8]> {
        self.emit(u, h, EDL, &[], &[request]).await?;
        self.response(u, h, Reply::Edl(request)).await
    }
    /// Raise the speed, download patch and NVM, reset, and provision an
    /// address. In-band sleep starts after the last setup command. On
    /// failure power-cycle and call [`Controller::after_reset`]. Linux
    /// tries the whole sequence up to four times.
    pub async fn load_wcn<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        image: Image<'_>,
        public: Option<BdAddr>,
    ) -> Result<Booted> {
        let Some(Identity::Wcn(chip, version)) = self.id else {
            return Err(Invalid::State.into());
        };
        if self.state != State::Identified {
            return Err(Invalid::State.into());
        }
        if public.is_some_and(|a| a.is_any() || a == BdAddr::NONE) {
            return Err(Invalid::Address.into());
        }
        let mut steps = Carried::NONE;
        let baud = match image {
            Image::Rom(baud) => baud,
            Image::Files(files) => {
                let (baud, ibs) = files.check()?;
                steps |= Carried::PATCH | Carried::NVM;
                if ibs {
                    steps |= Carried::SLEEP;
                }
                if files.board == Board::Read {
                    steps |= Carried::BOARD;
                }
                baud
            }
        };
        if baud != Baud::BOOT {
            steps |= Carried::SPEED;
        }
        if public.is_some() {
            steps |= Carried::ADDRESS;
        }
        chip.require(steps)?;
        enter(h, &mut self.state, State::Loading);
        let result = self.setup(u, h, (chip, version), baud, image, public).await;
        self.finish(h, result.map(|b| b.detected))?;
        result
    }
    async fn setup<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        (chip, mut version): (Chip, Version),
        baud: Baud,
        image: Image<'_>,
        public: Option<BdAddr>,
    ) -> Result<Booted> {
        if baud != Baud::BOOT {
            self.speed(u, h, baud).await?;
        }
        let mut board = None;
        let mut factory = None;
        let mut ibs = false;
        if let Image::Files(files) = image {
            self.segments(u, h, files.patch.bytes(), files.patch.mode())
                .await?;
            wait::delay(h, self.cfg.timeouts.nvm).await;
            let id = match files.board {
                Board::Fixed(id) => id,
                Board::Read => self.board(u, h).await?,
            };
            let nvm = files.select(id)?;
            self.segments(u, h, nvm.bytes(), Mode::Both).await?;
            version.patch = files.patch.revision();
            (board, factory, ibs) = (Some(id), nvm.factory(), nvm.ibs());
            if chip.grants(Carried::LOGGING) {
                self.quiet_log(u, h).await?;
            }
        }
        self.command(u, h, Opcode::RESET, &[]).await?;
        let mut label = None;
        if board.is_some() && chip.grants(Carried::LABEL) {
            let text = qca::label(self.edl(u, h, 0x20).await?).ok_or(Fault::Reply)?;
            label = Some(Label::new(text));
        }
        if let Some(addr) = public {
            // linux: qca_set_bdaddr sends the address in display order.
            self.command(u, h, Opcode(0xfc14), &addr.swapped().0)
                .await?;
        }
        let address = self.address(u, h).await?;
        if public.is_some_and(|a| a != address) {
            return Err(Fault::Address.into());
        }
        let mut quirks = Quirks::NONE;
        if chip.grants(Carried::FEATURES) {
            quirks |= Quirks::SIMULTANEOUS_DISCOVERY | Quirks::WIDEBAND_SPEECH_SUPPORTED;
        }
        if address.is_any()
            || address == BdAddr::NONE
            || (public.is_none() && Some(address) == factory)
        {
            quirks |= Quirks::USE_BDADDR_PROPERTY;
        }
        if ibs {
            self.power = Runtime::InBand(Ibs::new(self.cfg.ibs()));
        }
        Ok(Booted {
            detected: Detected {
                identity: Identity::Wcn(chip, version),
                address: Some(address),
                quirks,
                line: Line::new(baud.rate(), self.cfg.line.flow),
            },
            board,
            label,
        })
    }
    /// The radio changes speed after the command and may send an answer
    /// that Linux does not wait for. With RTS it is held back until the
    /// host has followed. Without, it arrives as noise and is dropped.
    async fn speed<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        baud: Baud,
    ) -> Result<()> {
        self.quiesce(u, h).await?;
        let flow = self.cfg.line.flow;
        let wired = flow == Flow::RtsCts;
        if wired {
            let hold = Line::new(Baud::BOOT.rate(), Flow::Hold);
            u.set_line(h, hold).await.map_err(serial)?;
        }
        self.emit(u, h, BAUD, &[], &[baud.code()]).await?;
        drain(u, h, self.cfg.timeouts.output).await?;
        wait::delay(h, self.cfg.timeouts.speed_change).await;
        if wired {
            let hold = Line::new(baud.rate(), Flow::Hold);
            u.set_line(h, hold).await.map_err(serial)?;
        }
        u.set_line(h, Line::new(baud.rate(), flow))
            .await
            .map_err(serial)?;
        if wired {
            Ok(())
        } else {
            self.flush(u, h).await
        }
    }
    /// Drop raw input until the line has been silent for a while.
    /// Reception errors belong to the noise.
    async fn flush<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<()> {
        let (quiet, bound) = (self.cfg.timeouts.quiet, self.cfg.timeouts.output);
        let mut last = h.now();
        wait::until(
            h,
            Wait::Speed,
            bound.with_limit(quiet + bound.limit),
            || {
                let now = h.now();
                match u.read(&mut [0; 16]).map_err(serial) {
                    Ok(0) => {}
                    Err(Error::Gone) => return Some(Err(Error::Gone)),
                    Ok(_) | Err(_) => last = now,
                }
                (now.since(last) >= quiet).then_some(Ok(()))
            },
        )
        .await??;
        self.rx.reset(Protocol::Qca);
        self.rx_more = false;
        Ok(())
    }
    /// Modes without a vendor event acknowledge the last segment only.
    async fn segments<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        bytes: &[u8],
        mode: Mode,
    ) -> Result<()> {
        let mut chunks = bytes.chunks(SEGMENT);
        while let Some(chunk) = chunks.next() {
            self.emit(u, h, EDL, &[0x1e, chunk.len() as u8], chunk)
                .await?;
            if mode.vendor(chunks.len() == 0)
                && self.response(u, h, Reply::Edl(0x1e)).await?.len() != 2
            {
                return Err(Fault::Reply.into());
            }
        }
        Ok(())
    }
    /// Linux loads the default NVM when this request fails.
    async fn board<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<u16> {
        match self.edl(u, h, 0x23).await {
            Ok(params) => Ok(qca::board(params).unwrap_or(0)),
            Err(Error::Timeout { .. } | Error::Device(Fault::Status(_) | Fault::Reply)) => Ok(0),
            Err(e) => Err(e),
        }
    }
    /// Linux waits for the completion and does not look at its status.
    async fn quiet_log<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<()> {
        match self.command(u, h, Opcode(0xfc17), &[0x14, 0]).await {
            Ok(_) | Err(Error::Device(Fault::Status(_))) => Ok(()),
            Err(e) => Err(e),
        }
    }
}
