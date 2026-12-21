//! Qualcomm location service v2. Fixes, observations, requests and
//! deferred command completions share one indication stream.
//!
//! For an operation such as [`SetMode`], decode the immediate response
//! with [`Method::reply`], then its service completion using
//! `Done(SetMode).read(message)`. Both must succeed. Always match the
//! request transaction for the immediate response and any token or
//! part number inside the indication payload.
//!
//! Protocol references include location_service_v02.{h,c} and libqmi
//! data/qmi-service-loc.json.
use crate::radio::{Empty, Fields, Method, Notice, Supported, fields, methods, notices};
pub mod assist;
pub mod batch;
pub mod fence;
pub mod fix;
pub mod gnss;
pub mod inertial;
pub mod ni;

/// QRTR location service.
pub const SERVICE: u32 = 0x10;
/// Successful completion or final position.
pub const SUCCESS: u32 = 0;
/// Intermediate position.
pub const IN_PROGRESS: u32 = 1;
/// Repeated fixes.
pub const PERIODIC: u32 = 1;
/// Single fix.
pub const SINGLE: u32 = 2;
/// Fix session started.
pub const STARTED: u32 = 1;
/// Fix session finished.
pub const FINISHED: u32 = 2;
/// Position engine running.
pub const ENGINE_ON: u32 = 1;
/// Position engine off.
pub const ENGINE_OFF: u32 = 2;

/// Wire version.
pub const VERSION: u8 = 2;

/// Event subscription bits.
pub mod event {
    /// Final and intermediate positions.
    pub const POSITION: u64 = 1;
    /// Visible satellites.
    pub const SATELLITES: u64 = 1 << 1;
    /// NMEA sentences.
    pub const NMEA: u64 = 1 << 2;
    /// Network-initiated verification.
    pub const VERIFY: u64 = 1 << 3;
    /// Time requests.
    pub const TIME: u64 = 1 << 4;
    /// Orbit assistance requests.
    pub const ORBITS: u64 = 1 << 5;
    /// Coarse fix requests.
    pub const COARSE: u64 = 1 << 6;
    /// Engine state.
    pub const ENGINE: u64 = 1 << 7;
    /// Fix session state.
    pub const SESSION: u64 = 1 << 8;
    /// Sensor data requests.
    pub const SENSORS: u64 = 1 << 10;
    /// Sensor time requests.
    pub const SYNC: u64 = 1 << 11;
    /// Stationary data requests.
    pub const STATIONARY: u64 = 1 << 12;
    /// Server connections.
    pub const LINK: u64 = 1 << 13;
    /// Network region changes.
    pub const FENCE_REQUEST: u64 = 1 << 14;
    /// Region engine alerts.
    pub const FENCE_ALERT: u64 = 1 << 15;
    /// Single breaches.
    pub const FENCE: u64 = 1 << 16;
    /// Step requests.
    pub const STEPS: u64 = 1 << 17;
    /// Motion requests.
    pub const MOTION: u64 = 1 << 18;
    /// Batch full.
    pub const FULL: u64 = 1 << 19;
    /// Live batch reports.
    pub const LIVE: u64 = 1 << 20;
    /// Multiple breaches.
    pub const FENCES: u64 = 1 << 22;
    /// GNSS measurements.
    pub const OBSERVATIONS: u64 = 1 << 24;
    /// Satellite polynomials.
    pub const POLYNOMIALS: u64 = 1 << 25;
    /// Region proximity.
    pub const PROXIMITY: u64 = 1 << 26;
    /// Dwell events.
    pub const DWELL: u64 = 1 << 29;
    /// Local time requests.
    pub const ZONE: u64 = 1 << 30;
    /// Batch status.
    pub const BATCH: u64 = 1 << 31;
}
fields! {
    /// Event subscription.
    #[derive(Default)]
    Registration<'a> {
        required { 0x01 mask: u64 => "Requested events." }
        optional {
            0x10 client: &'a [u8] => "Client name.",
            0x11 kind: u32 => "Client type.",
            0x12 requests: bool => "Notify on positioning requests.",
        }
    }
}

fields! {
    /// Event subscription readback.
    #[derive(Debug, PartialEq, Eq)]
    Events {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 mask: u64 => "Active events." }
    }
}

fields! {
    /// One deferred completion.
    #[derive(Debug, PartialEq, Eq)]
    Status {
        required { 0x01 status: u32 => "Completion code." }
        optional {}
    }
}

fields! {
    /// Word setting, token or state.
    #[derive(Debug, PartialEq, Eq)]
    Word {
        required { 0x01 value: u32 => "Value." }
        optional {}
    }
}

fields! {
    /// Settings query.
    #[derive(Debug, PartialEq, Eq)]
    Mask {
        required { 0x01 mask: u64 => "Requested settings." }
        optional {}
    }
}

fields! {
    /// Word readback.
    #[derive(Debug, PartialEq, Eq)]
    Value {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 value: u32 => "Value." }
    }
}

fields! {
    /// Binary setting.
    #[derive(Debug, PartialEq, Eq)]
    Switch {
        required { 0x01 enabled: bool => "Setting." }
        optional {}
    }
}

fields! {
    /// Binary readback.
    #[derive(Debug, PartialEq, Eq)]
    Enabled {
        required { 0x01 status: u32 => "Completion code." }
        optional { 0x10 enabled: bool => "Setting." }
    }
}

fields! {
    /// Positioning mode.
    #[derive(Debug, PartialEq, Eq)]
    Mode {
        required { 0x01 mode: u32 => "Operating mode." }
        optional { 0x10 interval: u32 => "Minimum interval in milliseconds." }
    }
}

fields! {
    /// Service revision.
    #[derive(Debug)]
    Version<'a> {
        required {
            0x01 status: u32 => "Completion code.",
            0x02 revision: u32 => "Firmware interface revision.",
        }
        optional {
            0x10 measurement: &'a [u8] => "Measurement engine version.",
            0x11 host: &'a [u8] => "Host software version.",
            0x12 software: &'a [u8] => "GNSS software version.",
        }
    }
}

methods! { SERVICE, 'a;
    /// Read the supported operation bitmap.
    SupportedMessages 0x001e (Empty => Supported<'a>)
    /// Send client revision.
    Inform 0x0020 (Word => Empty)
    /// Subscribe to events.
    Register 0x0021 (Registration<'a> => Empty)
    /// Initiate a fix session.
    Start 0x0022 (fix::Criteria<'a> => Empty)
    /// Terminate a fix session.
    Stop 0x0023 (fix::Session => Empty)
}

/// A command whose final result arrives by indication.
pub trait Deferred: Method {
    /// Corresponding indication payload.
    type Completion<'a>: Fields<'a>;
    /// Service completion code. Zero means success.
    fn status(fields: Self::Completion<'_>) -> u32;
}
/// Select the second half of a deferred operation.
#[derive(Clone, Copy, Debug)]
pub struct Done<M>(pub M);
impl<M: Deferred> Notice for Done<M> {
    const SERVICE: u32 = M::SERVICE;
    const ID: u16 = M::ID;
    type Data<'a> = M::Completion<'a>;
}
macro_rules! deferred{
    ($service:expr,$lt:lifetime; $(
        $(#[$a:meta])* $name:ident $id:literal ($input:ty => $result:ty)
    )+)=>{
        methods!{$service,$lt; $( $(#[$a])* $name $id ($input => Empty) )+ }
        $(impl Deferred for $name{
            type Completion<$lt>=$result;
            fn status(fields:Self::Completion<'_>)->u32{fields.status}
        })+
    };
}
deferred! { SERVICE, 'a;
    /// Read firmware version information.
    Revision 0x0032 (Empty => Version<'a>)
    /// Read active settings.
    GetCriteria 0x0033 (Empty => fix::CriteriaReport<'a>)
    /// Send a network-initiated verification decision.
    Respond 0x0034 (ni::Decision<'a> => Status)
    /// Inject one predicted orbit part.
    Orbits 0x0035 (assist::Fragment<'a> => assist::Receipt)
    /// Request predicted orbit sources.
    Source 0x0036 (Empty => assist::OrbitSource<'a>)
    /// Request predicted orbit validity.
    Validity 0x0037 (Empty => assist::Validity)
    /// Supply current time.
    InjectUtc 0x0038 (assist::Utc => Status)
    /// Supply position assistance.
    InjectPosition 0x0039 (fix::Injected<'a> => Status)
    /// Configure engine access.
    SetLock 0x003a (Word => Status)
    /// Query engine access.
    GetLock 0x003b (Empty => Value)
    /// Select satellite augmentation.
    SetSbas 0x003c (Switch => Status)
    /// Query satellite augmentation.
    GetSbas 0x003d (Empty => Enabled)
    /// Select NMEA sentence classes.
    SetNmea 0x003e (Word => Status)
    /// Query NMEA sentence classes.
    GetNmea 0x003f (Empty => Value)
    /// Set low power mode.
    SetLowPower 0x0040 (Switch => Status)
    /// Query low power mode.
    GetLowPower 0x0041 (Empty => Enabled)
    /// Set an assisted positioning server.
    SetServer 0x0042 (assist::Server<'a> => Status)
    /// Query an assisted positioning server.
    GetServer 0x0043 (assist::ServerQuery => assist::ServerInfo<'a>)
    /// Delete selected assistance data.
    Delete 0x0044 (assist::Delete<'a> => Status)
    /// Configure XTRA time sessions.
    SetXtraTime 0x0045 (Switch => Status)
    /// Query XTRA time sessions.
    GetXtraTime 0x0046 (Empty => Enabled)
    /// Read event subscription.
    GetEvents 0x0049 (Empty => Events)
    /// Configure positioning mode.
    SetMode 0x004a (Mode => Status)
    /// Query positioning mode.
    GetMode 0x004b (Empty => Value)
    /// Supply stationary indication.
    SetStationary 0x004c (inertial::Stationary => Status)
    /// Supply external sensor samples.
    InjectSensors 0x004d (inertial::Sensors<'a> => inertial::Accepted)
    /// Supply sensor clock synchronization.
    Sync 0x004e (inertial::Sync => Status)
    /// Set external power state.
    SetExternalPower 0x0051 (Word => Status)
    /// Query external power state.
    GetExternalPower 0x0052 (Empty => Value)
    /// Report connection outcome.
    Connection 0x0053 (assist::LinkStatus<'a> => Status)
    /// Configure assisted positioning protocols.
    SetProtocol 0x0054 (assist::Protocol => assist::ProtocolResult)
    /// Query protocol settings.
    GetProtocol 0x0055 (Mask => assist::ProtocolInfo)
    /// Configure sensor usage.
    SetSensors 0x0056 (inertial::Options => Status)
    /// Query sensor settings.
    GetSensors 0x0057 (Empty => inertial::Settings)
    /// Configure the position engine.
    SetEngine 0x005e (assist::Engine => assist::EngineResult)
    /// Query the position engine.
    GetEngine 0x005f (assist::EngineQuery => assist::EngineInfo)
    /// Add a circular region.
    AddFence 0x0063 (fence::Add => fence::Added)
    /// Delete a region.
    DeleteFence 0x0064 (fence::Region => fence::Deleted)
    /// Query a region.
    QueryFence 0x0065 (fence::Region => fence::Info)
    /// Change region settings.
    EditFence 0x0066 (fence::Update => fence::Updated)
    /// Retrieve a best available fix.
    Best 0x0067 (Word => fix::Best<'a>)
    /// Supply motion data.
    Motion 0x0068 (inertial::Movement => Status)
    /// Supply step data.
    Steps 0x006f (inertial::Steps => Status)
    /// Allocate batch storage.
    Reserve 0x0075 (batch::Capacity => batch::Reserved)
    /// Start collection.
    StartBatch 0x0076 (batch::Options => batch::Started)
    /// Read buffered positions.
    ReadBatch 0x0079 (batch::Read => batch::Records<'a>)
    /// Stop collection.
    StopBatch 0x007a (batch::Halt => batch::Stopped)
    /// Release batch storage.
    Release 0x007b (Word => batch::Released)
    /// Choose XTRA version check.
    XtraVersion 0x0085 (Word => Status)
    /// Select constellations to report.
    Constellations 0x0088 (gnss::Constellations => Status)
    /// Start distance-based tracking.
    StartDistance 0x0092 (batch::Distance => batch::Progress)
    /// Stop distance-based tracking.
    StopDistance 0x0095 (batch::Id => batch::Progress)
    /// Supply local offsets and UTC.
    InjectLocalTime 0x0099 (assist::LocalTime => Status)
    /// Clear selected GNSS service data.
    DeleteGnss 0x00a6 (assist::DeleteService => Status)
    /// Supply one XTRA part.
    Xtra 0x00a7 (assist::Fragment<'a> => assist::Receipt)
}

notices! { SERVICE, 'a;
    /// Current fix.
    Position 0x0024 (fix::Report<'a>)
    /// Satellites in view.
    Visible 0x0025 (gnss::Sky<'a>)
    /// NMEA sentence.
    Nmea 0x0026 (gnss::Sentence<'a>)
    /// Network-initiated verification.
    Verification 0x0027 (ni::Verify<'a>)
    /// Time request.
    NeedTime 0x0028 (assist::TimeRequest<'a>)
    /// Orbit data request.
    NeedOrbits 0x0029 (assist::OrbitRequest<'a>)
    /// Coarse position request.
    NeedPosition 0x002a (fix::PositionRequest)
    /// Power state change.
    EngineState 0x002b (Word)
    /// Session boundary.
    SessionState 0x002c (fix::SessionState)
    /// Alternate recurrence-only format.
    FixRecurrence 0x002c (fix::Recurrence)
    /// Sensor requests.
    SensorStreams 0x002e (inertial::Streams)
    /// Clock synchronization request.
    NeedSync 0x002f (Word)
    /// Stationary indicator request.
    NeedStationary 0x0030 (Switch)
    /// Assistance link request.
    NeedConnection 0x0031 (assist::LinkRequest)
    /// Network region change.
    FenceRequest 0x0060 (fence::Network)
    /// Region engine status.
    FenceAlert 0x0061 (Word)
    /// Region crossing.
    FenceCrossed 0x0062 (fence::Crossing)
    /// Step request.
    NeedSteps 0x006d (inertial::Pedometer)
    /// Motion state request.
    NeedMotion 0x006e (Switch)
    /// Batch threshold reached.
    Full 0x0077 (batch::Filled)
    /// Immediate batch position.
    Live 0x0078 (batch::Live)
    /// Region crossing batch.
    FencesCrossed 0x0080 (fence::Crossings<'a>)
    /// Raw satellite observations.
    Measurements 0x0086 (gnss::Epoch<'a>)
    /// Satellite position and clock coefficients.
    Polynomial 0x0087 (gnss::Polynomial)
    /// Region proximity.
    Proximity 0x008c (fence::Proximity)
    /// Distance-based position.
    Travel 0x0093 (batch::Travel<'a>)
    /// Distance session state.
    DistanceState 0x0094 (batch::Progress)
    /// Region dwell batch.
    Dwell 0x0097 (fence::Dwell<'a>)
    /// Local offset request.
    NeedZone 0x0098 (Status)
    /// Batching status.
    BatchState 0x009c (Word)
}
