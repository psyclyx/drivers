//! Voice bring-up and reversible shutdown.
//! linux: voc_start_voice_call, voice_setup_vocproc, voc_disable_device,
//! voc_enable_device, voice_destroy_vocproc and voice_destroy_mvm_cvs_session.
use crate::{
    Client, Completion, Config, Controller, Result, State,
    error::{BUSY, CONNECT, IDENTITY, STATE, request},
};
use hw::{DmaBuffer, Hal, lifecycle};
use ipc::Packet;
use q6::{
    Layout,
    voice::{
        Command, Control, Device, Direction, Event, Format, Path, Property, Rate, Registration,
        Service, State as Call, Target, Timing, Tty, Version, id,
    },
};
/// Bidirectional AFE endpoints and their audio formats.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Graph<'a> {
    /// AFE ports and topology IDs.
    pub device: Device,
    /// Microphone format.
    pub tx: Format<'a>,
    /// Speaker format.
    pub rx: Format<'a>,
    /// External echo reference format if selected.
    pub reference: Option<Format<'a>>,
}

impl<'a> Graph<'a> {
    /// Check the formats and echo reference pairing before any APR traffic.
    pub fn check(self) -> Result<()> {
        self.tx.check().map_err(request)?;
        self.rx.check().map_err(request)?;
        if let Some(r) = self.reference {
            r.check().map_err(request)?;
        }
        if self.reference.is_some() != self.device.reference.is_some() {
            return Err(CONNECT);
        }
        Ok(())
    }
    fn commands(
        self,
        c: Config,
        v: Version,
        create: bool,
    ) -> impl Iterator<Item = Command<'a>> + Clone {
        let cvp = c.cvp_api >= 2;
        let stereo = cvp && self.rx.channels.len() > 1;
        let d = self.device;
        let set = |p| Command::Set(Target::Processor, Layout::Legacy, p);
        let endpoint = move |path, port, format| {
            Command::Set(
                Target::Processor,
                c.layout,
                Property::Endpoint(path, port, format),
            )
        };
        (0..10).filter_map(move |step| {
            Some(match step {
                0 if create => Command::Processor(v, d),
                0 => Command::Device(v, d),
                1 if cvp => set(Property::Channels(Path::Rx, self.rx)),
                1 if v.commit() => Command::Channels(self.tx.channels.len() as u16),
                2 if cvp => set(Property::Channels(Path::Tx, self.tx)),
                3 if cvp => set(Property::Channels(Path::Reference, self.reference?)),
                4 if v.endpoints() => endpoint(Path::Rx, d.rx, self.rx),
                5 if v.endpoints() => endpoint(Path::Tx, d.tx, self.tx),
                6 if v.endpoints() => endpoint(Path::Reference, d.reference?, self.reference?),
                7 if v.commit() => Command::Commit,
                8 if stereo => set(Property::Stereo([1 << 14; 2])),
                9 if stereo => set(Property::Mfc(self.rx)),
                _ => return None,
            })
        })
    }
}
/// Initial call controls. Additional settings may use individual commands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Options {
    /// Teleprinter mode.
    pub tty: Tty,
    /// Optional application vocoder rate.
    pub rate: Option<Rate>,
    /// Optional discontinuous transmission setting.
    pub dtx: Option<bool>,
    /// Application vocoder frame timing.
    pub timing: Timing,
    /// Request HD voice.
    pub hd: bool,
    /// Receive tone detection.
    pub dtmf: bool,
    /// Subscribe to microphone break activity.
    pub microphone: bool,
    /// Optional receive volume step and ramp in milliseconds.
    pub volume: Option<(u32, u16)>,
    /// Optional transmit stream mute and ramp in milliseconds.
    pub mute: Option<(bool, u16)>,
}

impl Options {
    /// Use the Linux packet timing with no optional voice features.
    pub const LINUX: Self = Self {
        tty: Tty::Off,
        rate: None,
        dtx: None,
        timing: Timing::LINUX,
        hd: false,
        dtmf: false,
        microphone: false,
        volume: None,
        mute: None,
    };
    fn commands(self, control: Control<'_>) -> impl Iterator<Item = Command<'static>> + Clone {
        let media = match control {
            Control::Passive(_) => None,
            Control::Full(_, _, codec) => Some(codec),
        };
        (0..14).filter_map(move |step| {
            Some(match step {
                0 => Command::Tty(self.tty),
                1 if media.is_some() => Command::CalNetwork(id::CAL_NETWORK_NONE),
                2 => Command::CalMedia(media?.encoder),
                3 => Command::Media(media?.decoder, media?.encoder),
                4 => Command::Rate(self.rate?),
                5 => Command::Dtx(self.dtx?),
                // linux: voice_send_netid_timing_cmd selects the network via SET_CAL_NETWORK.
                6 => Command::CalNetwork(media?.network),
                7 if media.is_some() => Command::Timing(self.timing),
                8 if self.dtmf => Command::Dtmf(true),
                9 if self.hd => Command::Hd(true),
                10 if self.microphone => Command::Activity(true),
                11 => {
                    let (step, ms) = self.volume?;
                    Command::Volume(step, ms)
                }
                12 => {
                    let (on, ms) = self.mute?;
                    Command::Mute(Target::Stream, Direction::Tx, on, ms)
                }
                13 => Command::State(Call::Running),
                _ => return None,
            })
        })
    }
}
impl<D: DmaBuffer> Controller<'_, D> {
    /// First remaining teardown operation. Re-evaluate after each reply.
    /// Use this with split-phase submissions to schedule shutdown externally.
    pub fn next_stop(&self) -> Option<Command<'static>> {
        let s = &self.session;
        if self.host().is_some() {
            return Some(Command::EndPcm);
        }
        if s.playback {
            return Some(Command::Playback(None));
        }
        if s.recording {
            return Some(Command::Record(None));
        }
        if s.hd {
            return Some(Command::Hd(false));
        }
        if s.call != Call::Stopped {
            return Some(Command::State(Call::Stopped));
        }
        if s.dtmf {
            return Some(Command::Dtmf(false));
        }
        if s.activity {
            return Some(Command::Activity(false));
        }
        if s.processor_bound {
            return Some(Command::Detach(Target::Processor, s.processor?));
        }
        if s.enabled {
            return Some(Command::Enable(false));
        }
        if let Some((kind, _)) = self.registrations.iter().rev().flatten().next() {
            return Some(Command::Unregister(*kind));
        }
        if s.processor.is_some() {
            return Some(Command::Destroy(Service::Processor));
        }
        if s.shared {
            return Some(Command::OutOfBand(false));
        }
        if s.stream_bound {
            return Some(Command::Detach(Target::Stream, s.stream?));
        }
        if s.stream.is_some() {
            return Some(Command::Destroy(Service::Stream));
        }
        if let Some(h) = self.windows.iter().find_map(crate::Window::handle) {
            return Some(Command::Unmap(h));
        }
        if s.manager.is_some() {
            return Some(Command::Destroy(Service::Manager));
        }
        None
    }
}
impl<D: DmaBuffer, P: Packet + ?Sized, E: FnMut(Event<'_>)> Client<'_, '_, D, P, E> {
    /// Open the manager and stream. Resume after a rejected create or
    /// attach from the last acknowledged resource boundary.
    pub async fn open<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.c.live()?;
        self.c.idle()?;
        let control = self.c.control;
        if self.c.session.manager.is_none() {
            self.execute(h, Command::Manager(control)).await?;
        }
        if self.c.session.stream.is_none() {
            self.execute(h, Command::Stream(control)).await?;
        }
        if control.full() {
            if !self.c.session.stream_bound {
                let stream = self.c.session.stream.ok_or(CONNECT)?;
                self.execute(h, Command::Attach(Target::Stream, stream))
                    .await?;
            }
        } else if !self.c.session.dual {
            self.execute(h, Command::Dual(true)).await?;
        }
        Ok(())
    }
    /// Publish and map a local window. The descriptor is reused serially.
    pub async fn map<H: Hal + ?Sized>(&mut self, h: &H, index: usize) -> Result<u32> {
        let cmd = self.c.map_command(index)?;
        let Completion::Mapped(handle) = self.execute(h, cmd).await? else {
            return Err(IDENTITY);
        };
        Ok(handle)
    }
    /// Enable out-of-band vocoder operation on a mapped exchange window.
    pub async fn shared<H: Hal + ?Sized>(&mut self, h: &H, index: usize) -> Result<()> {
        let x = self.c.window(index)?.exchange()?;
        if !self.c.session.shared {
            self.execute(h, Command::OutOfBand(true)).await?;
        }
        if self.c.session.exchange != Some(x) {
            self.execute(h, Command::Exchange(x)).await?;
        }
        Ok(())
    }
    fn preflight<'a>(&mut self, commands: impl Iterator<Item = Command<'a>>) -> Result<()> {
        self.c.live()?;
        self.c.idle()?;
        for cmd in commands {
            cmd.write(&mut self.c.scratch[apr::HEADER..])
                .map_err(request)?;
        }
        Ok(())
    }
    /// Create or reconfigure a processor, set channel information, commit
    /// the topology where supported and program the output converter.
    pub async fn graph<H: Hal + ?Sized>(&mut self, h: &H, graph: Graph<'_>) -> Result<()> {
        graph.check()?;
        let sequence = graph.commands(
            self.c.config,
            self.c.session.version,
            self.c.session.processor.is_none(),
        );
        self.preflight(sequence.clone())?;
        for command in sequence {
            self.execute(h, command).await?;
        }
        Ok(())
    }
    /// Install mapped tables in caller order. A rejected command leaves
    /// earlier registrations visible through [`Controller::registrations`].
    pub async fn calibrate<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        tables: &[Registration<'_>],
    ) -> Result<()> {
        self.preflight(tables.iter().copied().map(Command::Register))?;
        for r in tables {
            self.c.checked(r.area, crate::Role::Tables)?;
        }
        for &r in tables {
            self.execute(h, Command::Register(r)).await?;
        }
        Ok(())
    }
    /// Enable and attach the processor, apply optional controls, then
    /// start MVM. For an already activated session resume with
    /// `Command::State(voice::State::Running)`.
    pub async fn run<H: Hal + ?Sized>(&mut self, h: &H, options: Options) -> Result<()> {
        if !self.c.control.full() && (options.rate.is_some() || options.dtx.is_some()) {
            return Err(CONNECT);
        }
        if self.c.session.call != Call::Stopped
            || self.c.session.shared && self.c.session.exchange.is_none()
        {
            return Err(STATE);
        }
        let sequence = options.commands(self.c.control);
        self.preflight(sequence.clone())?;
        if !self.c.session.enabled {
            self.execute(h, Command::Enable(true)).await?;
        }
        if !self.c.session.processor_bound {
            let processor = self.c.session.processor.ok_or(CONNECT)?;
            self.execute(h, Command::Attach(Target::Processor, processor))
                .await?;
        }
        for command in sequence {
            self.execute(h, command).await?;
        }
        Ok(())
    }
    /// Pause an active call and remove device-specific calibration.
    /// Stop any host PCM tap first. Keep the stream and processor attached.
    /// Follow with graph setup, new CVP calibration and a start command.
    pub async fn pause_device<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.c.live()?;
        self.c.idle()?;
        if self.c.host().is_some() {
            return Err(BUSY);
        }
        if self.c.session.call != Call::Paused {
            self.execute(h, Command::State(Call::Paused)).await?;
        }
        for i in (1..4).rev() {
            if let Some((kind, _)) = self.c.registrations[i] {
                self.execute(h, Command::Unregister(kind)).await?;
            }
        }
        Ok(())
    }
    /// Stop audio and retire all acknowledged resources. Retry after
    /// rejection. After timeout first finish the outstanding command.
    pub async fn stop<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.c.live()?;
        self.c.idle()?;
        while let Some(command) = self.c.next_stop() {
            self.execute(h, command).await?;
        }
        if self.c.windows.iter().any(crate::Window::assigned) {
            return Err(BUSY);
        }
        lifecycle::enter(h, &mut self.c.state, State::Stopped);
        Ok(())
    }
}
