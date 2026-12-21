//! Ordered helpers over the acknowledged command interface.
use crate::{
    Client, Command, Error, Event, Fault, Model, Result, Session,
    error::{STATE, VERSION},
};
use hw::{DmaBuffer, Hal};
use ipc::Packet;
use q6::{
    Id,
    lsm::{Media, Mode, Property, Record, id},
};
/// LSM module address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Module {
    /// Module ID.
    pub id: u32,
    /// Instance, zero for legacy layouts.
    pub instance: u16,
}

impl Module {
    /// Original voice wakeup module.
    pub const WAKEUP: Self = Self::new(id::WAKEUP);
    /// Graph framework.
    pub const FRAMEWORK: Self = Self::new(id::FRAMEWORK);
    /// Standard look-ahead module.
    pub const LAB: Self = Self::new(id::LAB);
    /// Instance zero of a module.
    pub const fn new(id: u32) -> Self {
        Self { id, instance: 0 }
    }
    /// One typed parameter of this module.
    pub const fn record(self, parameter: u32, property: Property<'_>) -> Record<'_> {
        Record {
            id: Id {
                module: self.id,
                instance: self.instance,
                parameter,
            },
            property,
        }
    }
}
/// Connection and optional media format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input {
    /// AFE port or the dedicated ADM matrix ID.
    pub port: u16,
    /// Request raw samples directly from AFE.
    pub unprocessed: bool,
    /// Optional graph media format.
    pub media: Option<Media>,
    /// Use the variable-length V2 media format.
    pub variable: bool,
}

impl Input {
    /// Connect without sending a media format parameter.
    pub const fn port(port: u16) -> Self {
        Self {
            port,
            unprocessed: false,
            media: None,
            variable: false,
        }
    }
}
/// Look-ahead buffer setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lab<'a> {
    /// Zero-based detection stage.
    pub stage: u8,
    /// Module hosting LAB.
    pub module: Module,
    /// Host wakeup budget.
    pub latency_ms: u32,
    /// Optional list of channel indices, with 255 for the best channel.
    pub channels: &'a [u8],
}

impl Lab<'_> {
    /// q6lsm_lab_control wakeup latency and initial stage.
    pub const LINUX: Self = Self {
        stage: 0,
        module: Module::LAB,
        latency_ms: 40,
        channels: &[],
    };
}
impl<D: DmaBuffer, P: Packet + ?Sized, E: FnMut(Event<'_>)> Client<'_, '_, D, P, E> {
    /// Connect a microphone stream, optionally configuring channel positions
    /// and sample format. Validate both commands before publication.
    pub async fn connect<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        input: Input,
    ) -> Result<()> {
        let stream = self.c.stream(s);
        if stream.active {
            return Err(STATE);
        }
        if (stream.legacy && input.media.is_some())
            || (input.variable && input.media.is_some() && self.c.config.api < 3)
        {
            return Err(VERSION);
        }
        if input.port == id::ADM_PORT && input.unprocessed {
            return Err(STATE);
        }
        let module = if stream.legacy {
            Module::WAKEUP
        } else {
            Module::FRAMEWORK
        };
        let connect = Command::Set(module.record(
            id::PORT,
            Property::Connection(input.port, input.unprocessed),
        ));
        let media = input.media.map(|m| {
            let record = if input.variable {
                module.record(id::MEDIA_V2, Property::MediaV2(m))
            } else {
                module.record(id::MEDIA, Property::Media(m))
            };
            Command::Set(record)
        });
        if let Some(cmd) = media {
            self.validate(s, cmd)?;
        }
        self.execute(h, s, connect).await?;
        if let Some(cmd) = media {
            self.execute(h, s, cmd).await?;
        }
        Ok(())
    }
    /// Set the legacy wakeup mode and confidence thresholds.
    pub async fn wakeup<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        mode: Mode,
        report: bool,
        confidence: &[u8],
    ) -> Result<()> {
        if !self.c.stream(s).legacy {
            return Err(STATE);
        }
        let operation =
            Command::Set(Module::WAKEUP.record(id::MODE, Property::Operation(mode, report)));
        let scores =
            Command::Set(Module::WAKEUP.record(id::CONFIDENCE, Property::Confidence(confidence)));
        self.validate(s, scores)?;
        self.execute(h, s, operation).await?;
        self.execute(h, s, scores).await?;
        Ok(())
    }
    /// Prepare, map and register one model. A registration rejection keeps
    /// the mapping for a retry via [`Command::Register`] or cleanup.
    pub async fn load<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        index: usize,
        model: Model,
        bytes: &[u8],
    ) -> Result<()> {
        self.checked(h)?;
        self.c.prepare(s, index, model, bytes)?;
        self.execute(h, s, Command::Map(index)).await?;
        self.execute(h, s, Command::Register(index)).await?;
        Ok(())
    }
    /// Deregister a model, if necessary, then release its mapping.
    pub async fn unload<H: Hal + ?Sized>(&mut self, h: &H, s: Session, index: usize) -> Result<()> {
        if self.c.window(index)?.registered().is_some() {
            self.execute(h, s, Command::Deregister(index)).await?;
        }
        self.execute(h, s, Command::Unmap(index)).await?;
        Ok(())
    }
    /// Enable one LAB module, set wakeup latency and select the output
    /// channels. An explicit setup rejection triggers a disable attempt.
    /// Consult [`crate::Stream::lab`] if disabling fails.
    pub async fn lookahead<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        s: Session,
        lab: Lab<'_>,
    ) -> Result<()> {
        let enable = Command::Lab(lab.stage, lab.module, true);
        let latency = Command::Set(
            lab.module
                .record(id::LAB_CONFIG, Property::LabConfig(lab.latency_ms)),
        );
        let channels = Command::Set(
            lab.module
                .record(id::LAB_CHANNELS, Property::LabChannels(lab.channels)),
        );
        let config = [
            Some(latency),
            (!lab.channels.is_empty()).then_some(channels),
        ];
        for cmd in config.into_iter().flatten() {
            self.validate(s, cmd)?;
        }
        self.execute(h, s, enable).await?;
        for cmd in config.into_iter().flatten() {
            if let Err(e) = self.execute(h, s, cmd).await {
                if matches!(e, Error::Device(Fault::Status(_))) {
                    self.execute(h, s, Command::Lab(lab.stage, lab.module, false))
                        .await?;
                }
                return Err(e);
            }
        }
        Ok(())
    }
    /// Shut down one session in reverse dependency order and discard
    /// unread audio. Repeated calls resume after the last confirmed step.
    /// If a command is still in flight call [`Self::finish`] first.
    pub async fn shutdown<H: Hal + ?Sized>(&mut self, h: &H, s: Session) -> Result<()> {
        self.checked(h)?.available()?;
        if self.c.stream(s).buffering {
            self.execute(h, s, Command::EndBuffer).await?;
        }
        if self.c.stream(s).active {
            self.execute(h, s, Command::Stop).await?;
        }
        self.c.discard(s)?;
        for stage in (0..self.c.stream(s).stages).rev() {
            if let Some(module) = self.c.stream(s).lab[usize::from(stage)] {
                self.execute(h, s, Command::Lab(stage, module, false))
                    .await?;
            }
        }
        for index in (0..self.c.windows.len()).rev() {
            if self.c.windows[index].session() == Some(s) {
                self.unload(h, s, index).await?;
            }
        }
        if self.c.stream(s).open() {
            self.execute(h, s, Command::Close).await?;
        }
        Ok(())
    }
}
