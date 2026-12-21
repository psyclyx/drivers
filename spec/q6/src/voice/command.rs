//! Typed service requests. Each route includes the expected completion.
use super::{
    Access, Activity, Area, Calibration, Control, Device, Direction, Exchange, Focus, Map,
    Property, Rate, Recording, Registration, Service, State, Tap, Target, Timing, Tty, Version, id,
    opcode as op,
};
use crate::{Error, Layout, Parameter, Result, wire::Writer};
/// Final reply to a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    /// APR basic status.
    Basic,
    /// APR basic status with a new handle in the sender port.
    Created,
    /// CVD revision string.
    Version,
    /// MVM mapping handle.
    Mapped,
    /// Directional focus sectors.
    Focus,
}

impl Reply {
    /// Service-specific completion opcode. An APR error can complete any command.
    pub const fn opcode(self) -> Option<u32> {
        match self {
            Self::Basic | Self::Created => None,
            Self::Version => Some(op::VERSION_RSP),
            Self::Mapped => Some(op::MAP_RSP),
            Self::Focus => Some(op::FOCUS_RSP),
        }
    }
    /// Whether the command targets a dynamic session port.
    pub const fn session(self) -> bool {
        !matches!(self, Self::Created | Self::Version)
    }
}
/// CVD request and matching response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Route {
    /// APR ADSP service.
    pub service: Service,
    /// Command identifier.
    pub opcode: u32,
    /// Expected final reply.
    pub reply: Reply,
}

impl Route {
    const fn new(service: Service, opcode: u32, reply: Reply) -> Self {
        Self {
            service,
            opcode,
            reply,
        }
    }
    const fn basic(service: Service, opcode: u32) -> Self {
        Self::new(service, opcode, Reply::Basic)
    }
}
/// CVD request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    /// Query CVD interface level.
    Version,
    /// Create MVM.
    Manager(Control<'a>),
    /// Create CVS.
    Stream(Control<'a>),
    /// Create bidirectional CVP.
    Processor(Version, Device),
    /// Destroy a previously created service instance.
    Destroy(Service),
    /// Enable modem state control.
    Dual(bool),
    /// Attach the given session handle to MVM.
    Attach(Target, u16),
    /// Detach the given session handle from MVM.
    Detach(Target, u16),
    /// Set MVM call state.
    State(State),
    /// Set teleprinter mode.
    Tty(Tty),
    /// Set network ID.
    Network(u32),
    /// Select calibration network.
    CalNetwork(u32),
    /// Select calibration codec.
    CalMedia(u32),
    /// Program 20 ms vocoder offsets.
    Timing(Timing),
    /// Control HD voice.
    Hd(bool),
    /// Subscribe to microphone break events.
    Activity(bool),
    /// Grant one block for reading and writing as in the Linux driver.
    Map(Map),
    /// Grant a block with an explicit CVD access mask.
    MapWithAccess(Map, Access),
    /// Revoke one mapped block by handle.
    Unmap(u32),
    /// Decoder and encoder media IDs.
    Media(u32, u32),
    /// Encoder rate.
    Rate(Rate),
    /// Discontinuous transmission.
    Dtx(bool),
    /// Receive-side DTMF detection.
    Dtmf(bool),
    /// Choose shared pages or in-band vocoder packets.
    OutOfBand(bool),
    /// Set encoder and decoder page addresses.
    Exchange(Exchange),
    /// Start in-call playback on this port or stop with None.
    Playback(Option<u16>),
    /// Start recording or stop with None.
    Record(Option<Recording>),
    /// Change CVP endpoints.
    Device(Version, Device),
    /// Legacy CVP microphone count with one playback channel.
    Channels(u16),
    /// Commit a CVP topology.
    Commit,
    /// Enable or disable CVP.
    Enable(bool),
    /// Mute a stream or device path with a ramp in milliseconds.
    Mute(Target, Direction, bool, u16),
    /// Receive volume step and ramp milliseconds.
    Volume(u32, u16),
    /// Install a calibration table.
    Register(Registration<'a>),
    /// Drop a calibration table.
    Unregister(Calibration),
    /// Set module parameters.
    Set(Target, Layout, Property<'a>),
    /// User interface property on the stream.
    Ui(Layout, Parameter<'a>),
    /// Start host PCM over an MVM mapping.
    Pcm(u32, &'a [Tap]),
    /// Stop host PCM.
    EndPcm,
    /// Configure directional focus.
    Focus(Focus),
    /// Query directional focus.
    GetFocus,
    /// Write source tracking data to a mapped range.
    Source(Area),
}

impl Command<'_> {
    /// Destination and expected reply.
    pub const fn route(self) -> Route {
        use Service::{Manager as M, Processor as P, Stream as S};
        match self {
            Self::Version => Route::new(M, op::VERSION, Reply::Version),
            Self::Manager(c) => Route::new(
                M,
                if c.full() {
                    op::FULL_MANAGER
                } else {
                    op::PASSIVE_MANAGER
                },
                Reply::Created,
            ),
            Self::Stream(c) => Route::new(
                S,
                if c.full() {
                    op::FULL_STREAM
                } else {
                    op::PASSIVE_STREAM
                },
                Reply::Created,
            ),
            Self::Processor(v, _) => Route::new(
                P,
                if v.commit() {
                    op::PROCESSOR_V3
                } else {
                    op::PROCESSOR_V2
                },
                Reply::Created,
            ),
            Self::Destroy(service) => Route::basic(service, op::DESTROY),
            Self::Dual(_) => Route::basic(M, op::DUAL),
            Self::Attach(t, _) => Route::basic(
                M,
                match t {
                    Target::Stream => op::ATTACH_STREAM,
                    Target::Processor => op::ATTACH_PROCESSOR,
                },
            ),
            Self::Detach(t, _) => Route::basic(
                M,
                match t {
                    Target::Stream => op::DETACH_STREAM,
                    Target::Processor => op::DETACH_PROCESSOR,
                },
            ),
            Self::State(s) => Route::basic(
                M,
                match s {
                    State::Running => op::START,
                    State::Standby => op::STANDBY,
                    State::Stopped => op::STOP,
                    State::Paused => op::PAUSE,
                },
            ),
            Self::Tty(_) => Route::basic(M, op::TTY),
            Self::Network(_) => Route::basic(M, op::NETWORK),
            Self::CalNetwork(_) => Route::basic(M, op::CAL_NETWORK),
            Self::CalMedia(_) => Route::basic(M, op::CAL_MEDIA),
            Self::Timing(_) => Route::basic(M, op::TIMING),
            Self::Hd(on) => Route::basic(M, if on { op::HD_ON } else { op::HD_OFF }),
            Self::Activity(on) => Route::basic(M, if on { op::LISTEN } else { op::CANCEL }),
            Self::Map(_) | Self::MapWithAccess(..) => Route::new(M, op::MAP, Reply::Mapped),
            Self::Unmap(_) => Route::basic(M, op::UNMAP),
            Self::Media(..) => Route::basic(S, op::MEDIA),
            Self::Rate(r) => Route::basic(
                S,
                match r {
                    Rate::Amr(_) => op::AMR,
                    Rate::Wideband(_) => op::AMR_WB,
                    Rate::Cdma(..) => op::CDMA,
                },
            ),
            Self::Dtx(_) => Route::basic(S, op::DTX),
            Self::Dtmf(_) => Route::basic(S, op::DTMF),
            Self::OutOfBand(_) => Route::basic(S, op::EXCHANGE),
            Self::Exchange(_) => Route::basic(S, op::OOB_CONFIG),
            Self::Playback(port) => Route::basic(
                S,
                if port.is_some() {
                    op::PLAY
                } else {
                    op::END_PLAY
                },
            ),
            Self::Record(r) => Route::basic(
                S,
                if r.is_some() {
                    op::RECORD
                } else {
                    op::END_RECORD
                },
            ),
            Self::Device(v, _) => Route::basic(
                P,
                if v.commit() {
                    op::DEVICE_V3
                } else {
                    op::DEVICE_V2
                },
            ),
            Self::Channels(_) => Route::basic(P, op::CHANNELS),
            Self::Commit => Route::basic(P, op::COMMIT),
            Self::Enable(on) => Route::basic(P, if on { op::ENABLE } else { op::DISABLE }),
            Self::Mute(t, ..) => Route::basic(t.service(), op::MUTE),
            Self::Volume(..) => Route::basic(P, op::STEP),
            Self::Register(reg) => cal(reg.kind, true),
            Self::Unregister(kind) => cal(kind, false),
            Self::Set(t, l, _) => Route::basic(
                t.service(),
                match l {
                    Layout::Legacy => op::SET_V2,
                    Layout::Instances => op::SET_V3,
                },
            ),
            Self::Ui(l, _) => Route::basic(
                S,
                match l {
                    Layout::Legacy => op::UI,
                    Layout::Instances => op::UI_V2,
                },
            ),
            Self::Pcm(..) => Route::basic(P, op::PCM),
            Self::EndPcm => Route::basic(P, op::END_PCM),
            Self::Focus(_) => Route::basic(P, op::SET_FOCUS),
            Self::GetFocus => Route::new(P, op::GET_FOCUS, Reply::Focus),
            Self::Source(_) => Route::basic(P, op::ACTIVITY_MAP),
        }
    }
    /// Encode just the service payload and return its byte count. On
    /// failure discard the partially written scratch contents.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let w = &mut Writer::new(dst);
        match self {
            Self::Version
            | Self::Destroy(_)
            | Self::State(_)
            | Self::Hd(_)
            | Self::Playback(None)
            | Self::Record(None)
            | Self::Commit
            | Self::Enable(_)
            | Self::Unregister(_)
            | Self::EndPcm
            | Self::GetFocus => {}
            Self::Manager(c) => c.write(false, w)?,
            Self::Stream(c) => c.write(true, w)?,
            Self::Processor(_, d) => d.write(true, w)?,
            Self::Device(_, d) => d.write(false, w)?,
            Self::Dual(on) => w.bytes(&[u8::from(on)])?,
            Self::Attach(_, v) | Self::Detach(_, v) => {
                if v == 0 {
                    return Err(Error::Handle);
                }
                w.u16(v)?;
            }
            Self::Tty(v) => w.u32(v as u32)?,
            Self::Network(v) | Self::CalNetwork(v) | Self::CalMedia(v) => w.u32(v)?,
            Self::Timing(t) => t.write(w)?,
            Self::Activity(_) => w.u32(id::ACTIVITY_CLASS)?,
            Self::Map(m) => m.write(w, Access::ReadWrite)?,
            Self::MapWithAccess(m, access) => m.write(w, access)?,
            Self::Unmap(h) => {
                if h == 0 {
                    return Err(Error::Handle);
                }
                w.u32(h)?;
            }
            Self::Media(rx, tx) => {
                w.u32(rx)?;
                w.u32(tx)?;
            }
            Self::Rate(rate) => rate.write(w)?,
            Self::Dtx(on) | Self::Dtmf(on) | Self::OutOfBand(on) => w.u32(u32::from(on))?,
            Self::Exchange(x) => x.write(w)?,
            Self::Playback(Some(port)) => w.u16(port)?,
            Self::Record(Some(r)) => r.write(w)?,
            Self::Channels(n) => {
                if !(1..=4).contains(&n) {
                    return Err(Error::Channel);
                }
                w.u16(n)?;
                w.u16(1)?;
            }
            Self::Mute(_, path, mute, ms) => {
                w.u16(path as u16)?;
                w.u16(u16::from(mute))?;
                ramp(ms, w)?;
            }
            Self::Volume(step, ms) => {
                w.u16(Direction::Rx as u16)?;
                w.u32(step)?;
                ramp(ms, w)?;
            }
            Self::Register(reg) => reg.write(w)?,
            Self::Set(_, layout, p) => p.write(layout, w)?,
            Self::Ui(layout, p) => p.write(layout, w)?,
            Self::Pcm(handle, taps) => Tap::start(handle, taps, w)?,
            Self::Focus(f) => f.write(w)?,
            Self::Source(a) => {
                if (a.data.bytes as usize) < Activity::SIZE {
                    return Err(Error::Length);
                }
                a.write(w)?;
            }
        }
        Ok(w.len())
    }
}
const fn cal(kind: Calibration, add: bool) -> Route {
    let (target, op) = kind.route(add);
    Route::basic(target.service(), op)
}
fn ramp(ms: u16, w: &mut Writer<'_>) -> Result<()> {
    if ms > 5000 {
        return Err(Error::Field);
    }
    w.u16(ms)
}
