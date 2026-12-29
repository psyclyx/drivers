//! WCN7850 setup, and WCN786x Bluetooth once its peripheral core runs.
//!
//! linux: hci_qca.c qca_setup and qca_set_speed, btqca.c qca_uart_setup,
//! all for QCA_WCN7850. For WCN786x there is no published source. Its
//! order, bytes and timing are those of the stock library
//! `android.hardware.bluetooth@1.0-impl-qti.so`, PatchDLManager::SocInit
//! and what it calls, read as interoperability facts. What that reading
//! leaves open is a [`Carried`] flag the caller has to grant.
use super::{BAUD, EDL};
use crate::{
    Controller, Detected, Error, Fault, Identity, Invalid, Result, State, Unsupported, Wait,
    ctrl::{Reply, drain},
    error::serial,
    ibs::Ibs,
    transport::Power as Runtime,
    wire::{
        Protocol, Signal,
        qca::{self, Baud, Layout, Mode, Nvm, Patch, SEGMENT, Version},
    },
};
use bt_hci::{BdAddr, Opcode, Quirks};
use hw::{Diag, Sleep, lifecycle::enter, wait};
use uart::{Flow, Line, Uart};

hw::flags! {
    /// WCN7850 behaviour whose validity for WCN786x is still open. Without
    /// a flag its step is left out, or refused if the caller asked for it.
    pub struct Carried(u16) {
        /// Address command 0xfc14. The stock library can send it, but its
        /// setup writes the address into the NVM instead, as
        /// [`Nvm::prepare_wcn786x`] does. Needed for any other address.
        ADDRESS = 0, "address";
        /// Simultaneous discovery and wideband speech. Not reported
        /// without the flag.
        FEATURES = 1, "features";
    }
}
impl Carried {
    /// Both, as on WCN7850.
    pub const WCN7850: Self = Self(3);
}

/// SoC IDs the stock library knows for this radio, ROM 0x0100 and 0x0200.
/// It selects files by this number, the product ID (0x1e or 0x21) and the
/// ROM build. Stock: PatchPathManager via HandleEdlCmdResEvt, also vendor
/// btfm_swr_slave.h QCA_GANGES_SOC_ID_0100 and _0200.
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
    /// WCN786x (Peach), its successor. The stock library calls it Ganges,
    /// or Brahma for the variant that `qcom,wcn786x` in the devicetree
    /// stands for. Needs [`Controller::load_peripheral`] first.
    Wcn786x {
        /// Open points the caller accepts.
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
/// Caller-authenticated files for one radio revision and one core. Every
/// NVM comes from [`Nvm::prepare_wcn7850`] or [`Nvm::prepare_wcn786x`] with
/// the same speed. `%02x` is [`Version::suffix`].
///
/// The stock names for `qcom,wcn786x` start with `brh`, for its Ganges
/// variant with `gng`. Stock: LoadPatchMaptable of both managers.
#[derive(Debug, Clone, Copy)]
pub struct Files<'a> {
    /// `hmtbtfw%02x.tlv` on WCN7850. On WCN786x `brhbtfw10.tlv`, and
    /// `brhbtfw20.mbn`, an ELF, before `brhbtfw20.tlv`.
    pub patch: Patch<'a>,
    /// Default NVM, `hmtnv%02x.bin` on WCN7850, `brhbtnv%02x.bin` on
    /// WCN786x.
    pub nvm: Option<Nvm<'a>>,
    /// NVMs by board ID, `hmtnv%02x.b%02x` on WCN7850, `brhbtnv%02x.b%02x`
    /// or, for IDs over 0xff, `.b%04x` on WCN786x.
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
    /// NVM for a board. ID 0xffff and, on WCN7850, 0 mean an unprogrammed
    /// board, and a board without its own file gets the default too.
    /// linux: qca_get_nvm_name_by_board, qca_get_alt_nvm_file.
    /// Stock: DownloadTlvFile.
    pub fn select(&self, board: u16) -> Result<Nvm<'a>> {
        let own = self.boards.iter().find(|&&(id, _)| id == board);
        own.filter(|(_, nvm)| board != 0xffff && (board != 0 || nvm.layout() == Layout::Wcn786x))
            .map(|&(_, nvm)| nvm)
            .or(self.nvm)
            .ok_or_else(|| Unsupported::Board(board).into())
    }
    /// Common speed and sleep request of a consistent set.
    pub(super) fn check(&self, chip: Chip) -> Result<(Baud, bool)> {
        let layout = if chip == Chip::Wcn7850 {
            self.patch.tlv()?;
            Layout::Wcn7850
        } else {
            Layout::Wcn786x
        };
        let first = self.all().next().ok_or(Invalid::Firmware)?;
        if self.all().any(|n| n.layout() != layout) {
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
    pub(super) fn new(text: &[u8]) -> Self {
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
/// Who has to follow a speed change, and how it answers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Speaker {
    /// WCN7850. Its answer is not waited for.
    Wcn7850,
    /// Peripheral core of a WCN786x.
    Peripheral,
    /// Bluetooth of a WCN786x.
    Bluetooth,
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
    /// Query the Bluetooth version. A WCN7850 needs power, an empty RX FIFO
    /// and the power-on speed. A WCN786x comes here from
    /// [`Controller::load_peripheral`] at the speed set there. A refused
    /// version fails the probe, so power-cycle before trying again with
    /// [`Versions::Any`].
    pub async fn probe_wcn<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        chip: Chip,
    ) -> Result<Version> {
        if self.cfg.line.flow == Flow::Hold {
            return Err(Invalid::Policy.into());
        }
        if chip == Chip::Wcn7850 {
            self.begin(h, Protocol::Qca)?;
        } else {
            let started = matches!(self.id, Some(Identity::Peripheral(c, _)) if c == chip);
            if self.state != State::Activated || !started {
                return Err(Invalid::State.into());
            }
            enter(h, &mut self.state, State::Probing);
        }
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
        let line = Line::new(self.baud.rate(), self.cfg.line.flow);
        if chip == Chip::Wcn7850 {
            u.set_line(h, line).await.map_err(serial)?;
        }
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
    /// Set the speed, download patch and NVM, reset, and provision an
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
        let mut provisioned = false;
        let baud = match image {
            Image::Rom(baud) => baud,
            Image::Files(files) => {
                provisioned = public.is_some() && files.all().all(|n| n.public() == public);
                files.check(chip)?.0
            }
        };
        if public.is_some() && !provisioned {
            chip.require(Carried::ADDRESS)?;
        }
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
        let peach = chip != Chip::Wcn7850;
        if baud != Baud::BOOT {
            let speaker = if peach {
                Speaker::Bluetooth
            } else {
                Speaker::Wcn7850
            };
            self.speed(u, h, baud, speaker).await?;
        }
        let (mut board, mut label) = (None, None);
        let (mut factory, mut own) = (None, None);
        let mut ibs = false;
        if let Image::Files(files) = image {
            self.segments(u, h, files.patch.bytes(), files.patch.mode())
                .await?;
            wait::delay(h, self.cfg.timeouts.nvm).await;
            let id = match files.board {
                Board::Fixed(id) => id,
                Board::Read => self.board(u, h, peach).await?,
            };
            let nvm = files.select(id)?;
            self.segments(u, h, nvm.bytes(), Mode::Both).await?;
            if !files.patch.is_elf() {
                version.patch = files.patch.revision();
            }
            (board, ibs) = (Some(id), nvm.ibs());
            (factory, own) = (nvm.factory(), nvm.public());
            if peach {
                label = Some(self.label(u, h).await?);
            }
            self.quiet_log(u, h).await?;
        }
        self.command(u, h, Opcode::RESET, &[]).await?;
        if board.is_some() && !peach {
            label = Some(self.label(u, h).await?);
        }
        if let Some(addr) = public.filter(|_| own.is_none()) {
            // linux: qca_set_bdaddr sends the address in display order.
            self.command(u, h, Opcode(0xfc14), &addr.swapped().0)
                .await?;
        }
        let public = public.or(own);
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
            let mut votes = Ibs::new(self.cfg.ibs());
            if self.ack {
                votes.received(h.now(), Signal::Wake);
            }
            self.power = Runtime::InBand(votes);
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
    async fn label<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<Label> {
        let text = qca::label(self.edl(u, h, 0x20).await?).ok_or(Fault::Reply)?;
        Ok(Label::new(text))
    }
    /// The radio changes speed after the command. A WCN786x then answers.
    /// A WCN7850 may send an answer that Linux does not wait for. With RTS
    /// it is held back until the host has followed. Without, it arrives as
    /// noise and is dropped.
    pub(super) async fn speed<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        baud: Baud,
        speaker: Speaker,
    ) -> Result<()> {
        self.quiesce(u, h).await?;
        let flow = self.cfg.line.flow;
        let wired = flow == Flow::RtsCts;
        if wired {
            let hold = Line::new(self.baud.rate(), Flow::Hold);
            u.set_line(h, hold).await.map_err(serial)?;
        }
        let t = self.cfg.timeouts;
        let pause = if speaker == Speaker::Wcn7850 {
            self.emit(u, h, BAUD, &[], &[baud.code()]).await?;
            t.speed_change
        } else {
            self.announce(u, h, baud, speaker).await?;
            t.speed_hold
        };
        drain(u, h, t.output).await?;
        wait::delay(h, pause).await;
        if wired {
            let hold = Line::new(baud.rate(), Flow::Hold);
            u.set_line(h, hold).await.map_err(serial)?;
        }
        u.set_line(h, Line::new(baud.rate(), flow))
            .await
            .map_err(serial)?;
        self.baud = baud;
        if speaker != Speaker::Wcn7850 {
            return self.switched(u, h, speaker).await;
        }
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
    /// Linux and the stock library load the default NVM when this request
    /// fails.
    async fn board<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        peach: bool,
    ) -> Result<u16> {
        let unknown = if peach { u16::MAX } else { 0 };
        match self.edl(u, h, 0x23).await {
            // The stock library wants a count of two before the ID.
            Ok([_, _, count, ..]) if peach && *count != 2 => Ok(unknown),
            Ok(params) => Ok(qca::board(params).unwrap_or(unknown)),
            Err(Error::Timeout { .. } | Error::Device(Fault::Status(_) | Fault::Reply)) => {
                Ok(unknown)
            }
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
