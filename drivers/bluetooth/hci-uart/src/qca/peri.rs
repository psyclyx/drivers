//! WCN786x setup before Bluetooth itself: the peripheral core it shares
//! with UWB, the security core behind it, and the start of Bluetooth.
//!
//! No published source shows this part. The order, timing and conditions
//! are those of the stock library's PeriPatchDLManager::PeriSocInit and
//! the functions it calls, read as interoperability facts.
use super::{BAUD, wcn::Speaker};
use crate::{
    Controller, Error, Fault, Identity, Invalid, Result, State, Unsupported, Wait,
    ctrl::output,
    error::serial,
    qca::{Board, Chip, Files, Label},
    wire::{
        Frame, Protocol, Signal,
        peri::{self, Load, Request, Subsystem},
        qca::{Baud, Mode, Patch, SEGMENT, Version},
    },
};
use bt_hci::Event;
use hw::{Bound, Diag, Sleep, lifecycle::enter, wait};
use uart::{Flow, Line, Uart};

/// Caller-authenticated files for the cores before Bluetooth. A core that
/// UWB has loaded already needs none, which only shows during the setup.
#[derive(Debug, Clone, Copy)]
pub struct Shared<'a> {
    /// Speed for the rest of the setup. The stock host uses 4 Mbit/s.
    pub baud: Baud,
    /// `brhperifw%02x` and `brhperinv%02x` of the peripheral core. Each NVM
    /// comes from [`crate::wire::qca::Nvm::prepare_wcn786x`] at this speed.
    pub files: Option<Files<'a>>,
    /// `tmel_peach_%02x.elf` of the security core.
    pub security: Option<Patch<'a>>,
}
/// What the setup before Bluetooth found and did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Started {
    /// State of the peripheral core before this setup.
    pub peripheral: Load,
    /// State of the security core before this setup.
    pub security: Load,
    /// Board ID that selected the NVM, if this host loaded one.
    pub board: Option<u16>,
    /// Firmware label, if this host loaded it.
    pub label: Option<Label>,
}

impl Controller<'_> {
    /// Read the version of a WCN786x's peripheral core at the power-on
    /// speed. Power the radio first and hold the sole access to that core
    /// until [`Controller::load_peripheral`] is done. UWB asks for the same
    /// access, see `qcom-wcn-power`. A refused version fails the probe.
    pub async fn probe_peripheral<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        chip: Chip,
    ) -> Result<Version> {
        if chip == Chip::Wcn7850 {
            return Err(Invalid::Version.into());
        }
        if self.cfg.line.flow == Flow::Hold {
            return Err(Invalid::Policy.into());
        }
        self.begin(h, Protocol::Peripheral)?;
        let version = self.peripheral_version(u, h, chip).await;
        self.identified(h, version.map(|v| Identity::Peripheral(chip, v)))?;
        version
    }
    async fn peripheral_version<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        chip: Chip,
    ) -> Result<Version> {
        let line = Line::new(Baud::BOOT.rate(), self.cfg.line.flow);
        u.set_line(h, line).await.map_err(serial)?;
        self.rouse(u, h).await?;
        let core = Subsystem::Peripheral;
        let version = peri::version(core, self.ask(u, h, Request::Version(core)).await?)?;
        if !chip.accepts(version.soc) {
            return Err(Unsupported::Version(version.soc).into());
        }
        Ok(version)
    }
    /// Raise the speed, load the peripheral and the security core as far as
    /// nobody else did, and start Bluetooth. Then give up the sole access
    /// and go on with [`Controller::probe_wcn`]. On failure power-cycle and
    /// call [`Controller::after_reset`].
    pub async fn load_peripheral<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        shared: Shared<'_>,
    ) -> Result<Started> {
        let Some(Identity::Peripheral(chip, _)) = self.id else {
            return Err(Invalid::State.into());
        };
        if self.state != State::Identified {
            return Err(Invalid::State.into());
        }
        if let Some(files) = shared.files
            && files.check(chip)?.0 != shared.baud
        {
            return Err(Invalid::Baud.into());
        }
        enter(h, &mut self.state, State::Loading);
        let result = self.start_shared(u, h, shared).await;
        match result {
            Ok(_) => enter(h, &mut self.state, State::Activated),
            Err(e) => self.failed(h, e),
        }
        result
    }
    async fn start_shared<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        shared: Shared<'_>,
    ) -> Result<Started> {
        if shared.baud != Baud::BOOT {
            self.speed(u, h, shared.baud, Speaker::Peripheral).await?;
        }
        let (mut board, mut label) = (None, None);
        let core = Subsystem::Peripheral;
        let peripheral = self.arbitrate(u, h, core).await?;
        match peripheral {
            Load::Unpatched => {
                let files = shared.files.ok_or(Unsupported::Unpatched(core))?;
                let (id, text) = self.peripheral_files(u, h, files).await?;
                (board, label) = (Some(id), Some(text));
                self.ask(u, h, Request::Reset).await?;
                self.running_firmware(u, h, core).await?;
            }
            Load::Busy => self.running_firmware(u, h, core).await?,
            Load::Patched => {}
            Load::Absent => return Err(Fault::Reply.into()),
        }
        self.rouse(u, h).await?;
        let core = Subsystem::Security;
        let security = self.arbitrate(u, h, core).await?;
        if security != Load::Absent {
            peri::version(core, self.ask(u, h, Request::Version(core)).await?)?;
        }
        match security {
            Load::Unpatched => {
                let file = shared.security.ok_or(Unsupported::Unpatched(core))?;
                self.core_segments(u, h, core, file.bytes(), file.mode())
                    .await?;
                self.running_firmware(u, h, core).await?;
            }
            Load::Busy => self.running_firmware(u, h, core).await?,
            Load::Patched | Load::Absent => {}
        }
        self.activate(u, h).await?;
        Ok(Started {
            peripheral,
            security,
            board,
            label,
        })
    }
    async fn peripheral_files<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        files: Files<'_>,
    ) -> Result<(u16, Label)> {
        let core = Subsystem::Peripheral;
        self.core_segments(u, h, core, files.patch.bytes(), files.patch.mode())
            .await?;
        let board = match files.board {
            Board::Fixed(id) => id,
            Board::Read => match self.ask(u, h, Request::Board).await {
                Ok(data) => peri::board(data).unwrap_or(u16::MAX),
                Err(Error::Device(Fault::Status(_))) => u16::MAX,
                Err(e) => return Err(e),
            },
        };
        let nvm = files.select(board)?;
        self.core_segments(u, h, core, nvm.bytes(), Mode::Both)
            .await?;
        let data = self.ask(u, h, Request::Label(core)).await?;
        Ok((board, Label::new(peri::label(data).ok_or(Fault::Reply)?)))
    }
    /// Send wake bytes until the radio says anything. The stock library
    /// goes on after the last one too.
    async fn rouse<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<()> {
        let t = self.cfg.timeouts;
        let bound = Bound::new(t.rouse, t.output.poll);
        for _ in 0..self.cfg.retries.rouse {
            output(u, h, &[Signal::Wake as u8], t.output).await?;
            let answer = wait::until(h, Wait::Rouse, bound, || self.poll(u).transpose()).await;
            if let Ok(frame) = answer {
                return frame.map(|_| ());
            }
        }
        Ok(())
    }
    async fn send<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        request: Request<'_>,
    ) -> Result<()> {
        (self.notes.done, self.notes.refused) = (None, None);
        let out = &mut self.queue.command;
        let n = request.encode(out).ok_or(Invalid::Frame)?;
        output(u, h, &out[..n], self.cfg.timeouts.output).await
    }
    /// Send a request and wait until it is finished. Returns the status and
    /// the data.
    async fn exchange<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        request: Request<'_>,
    ) -> Result<(u8, &[u8])> {
        self.send(u, h, request).await?;
        let (id, bound) = (request.id(), self.cfg.timeouts.command);
        let frame = wait::until(h, Wait::Peripheral, bound, || {
            let frame = match self.poll(u) {
                Ok(frame) => frame?,
                Err(e) => return Some(Err(e)),
            };
            match (self.notes.done, self.notes.refused) {
                (Some((done, _)), _) if done == id => Some(Ok(frame)),
                (_, Some((op, status))) if op == id.0 => Some(Err(Fault::Status(status).into())),
                _ => None,
            }
        })
        .await??;
        match self.rx.peripheral(frame).and_then(peri::Event::parse) {
            Some(peri::Event::Complete { status, data, .. }) => Ok((status, data)),
            _ => Err(Fault::Reply.into()),
        }
    }
    /// An exchange that has to succeed.
    async fn ask<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        request: Request<'_>,
    ) -> Result<&[u8]> {
        match self.exchange(u, h, request).await? {
            (0, data) => Ok(data),
            (status, _) => Err(Fault::Status(status).into()),
        }
    }
    /// The completion has the state in place of a status.
    async fn arbitrate<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        core: Subsystem,
    ) -> Result<Load> {
        let (state, data) = self.exchange(u, h, Request::Arbitrate(core)).await?;
        if data.first() != Some(&(core as u8)) {
            return Err(Fault::Reply.into());
        }
        Load::parse(state).ok_or_else(|| Fault::Status(state).into())
    }
    async fn core_segments<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        core: Subsystem,
        bytes: &[u8],
        mode: Mode,
    ) -> Result<()> {
        let mut chunks = bytes.chunks(SEGMENT);
        while let Some(chunk) = chunks.next() {
            let request = Request::Segment(core, chunk);
            if mode.vendor(chunks.len() == 0) {
                self.ask(u, h, request).await?;
            } else {
                self.send(u, h, request).await?;
            }
        }
        Ok(())
    }
    /// Wait for the notification that a core runs its firmware, whoever
    /// loaded it.
    async fn running_firmware<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        core: Subsystem,
    ) -> Result<()> {
        let slot = usize::from(core == Subsystem::Security);
        let bound = self.cfg.timeouts.command;
        wait::until(h, Wait::Firmware, bound, || {
            match self.notes.patched[slot].take() {
                Some(0) => return Some(Ok(())),
                Some(status) => return Some(Err(Fault::Status(status).into())),
                None => {}
            }
            self.poll(u).err().map(Err)
        })
        .await?
    }
    async fn activate<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
    ) -> Result<()> {
        self.notes.active = None;
        self.send(u, h, Request::Activate(true)).await?;
        let bound = self.cfg.timeouts.command;
        wait::until(h, Wait::Activate, bound, || {
            match (self.notes.active, self.notes.refused) {
                (Some(true), _) => return Some(Ok(())),
                (Some(false), _) => return Some(Err(Fault::Reply.into())),
                (_, Some((_, status))) => return Some(Err(Fault::Status(status).into())),
                _ => {}
            }
            self.poll(u).err().map(Err)
        })
        .await?
    }
    /// Tell the core in charge to change its speed.
    pub(super) async fn announce<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        baud: Baud,
        speaker: Speaker,
    ) -> Result<()> {
        if speaker == Speaker::Peripheral {
            self.send(u, h, Request::Speed(baud)).await
        } else {
            self.emit(u, h, BAUD, &[], &[baud.code()]).await
        }
    }
    /// Wait for the answer at the new speed. Before it there can be noise,
    /// since two wires have nothing to hold the radio back. Status one
    /// means done. The stock library insists on that for Bluetooth only.
    pub(super) async fn switched<H: Sleep + Diag + ?Sized, U: Uart + ?Sized>(
        &mut self,
        u: &mut U,
        h: &H,
        speaker: Speaker,
    ) -> Result<()> {
        let bound = self.cfg.timeouts.command;
        wait::until(h, Wait::Speed, bound, || {
            let frame = match self.poll(u) {
                Ok(frame) => frame?,
                Err(Error::Gone) => return Some(Err(Error::Gone)),
                Err(_) => {
                    self.rx.reset(Protocol::Peripheral);
                    self.rx_more = false;
                    return None;
                }
            };
            if speaker == Speaker::Peripheral {
                let id = Request::Speed(Baud::BOOT).id();
                return self.notes.done.filter(|d| d.0 == id).map(|_| Ok(()));
            }
            self.speed_status(frame)
        })
        .await?
    }
    fn speed_status(&self, frame: Frame) -> Option<Result<()>> {
        match Event::parse(self.rx.packet(frame)?.bytes) {
            Ok(Event::CmdComplete { opcode, params, .. }) if opcode == BAUD => {
                Some(match params.first() {
                    Some(1) => Ok(()),
                    Some(&status) => Err(Fault::Status(status).into()),
                    None => Err(Fault::Reply.into()),
                })
            }
            _ => None,
        }
    }
}
