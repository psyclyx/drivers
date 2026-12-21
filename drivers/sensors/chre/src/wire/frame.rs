//! MessageContainer union tags and framing.
use super::{
    App, Change, CloseSocket, Connected, Database, Delivery, Directory, DumpResult, Endpoint,
    EndpointId, Hub, HubInfo, Item, Load, LoadResult, Logs, Metric, Nanoapp, OpenSession, Sequence,
    SessionClosed, SessionDelivery, SessionMessage, Socket, SocketResult, Unload, UnloadResult,
};
use crate::{
    Error, Result, Unsupported,
    error::{decode, encode},
};
use flatbuffers::{Builder, Field, Offset, Table};
/// Numeric ChreMessage union tags in declaration order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Tag {
    /// Nanoapp data.
    Nanoapp = 1,
    /// Query hub information.
    QueryHub = 2,
    /// Hub information response.
    Hub = 3,
    /// Request the app inventory.
    ListApps = 4,
    /// Nanoapp inventory.
    Apps = 5,
    /// Load an application or fragment.
    Load = 6,
    /// Load response.
    Loaded = 7,
    /// Request unloading.
    Unload = 8,
    /// Unload response.
    Unloaded = 9,
    /// Legacy packed logs.
    Log = 10,
    /// Host clock offset in nanoseconds.
    Time = 11,
    /// Request a debug dump.
    Dump = 12,
    /// One debug dump data block.
    DumpData = 13,
    /// Debug dump completion.
    DumpResult = 14,
    /// Request host time synchronization.
    QueryTime = 15,
    /// Request low-power microphone access.
    AcquireMic = 16,
    /// Release low-power microphone access.
    ReleaseMic = 17,
    /// Host setting update.
    Setting = 18,
    /// Version two packed logs.
    Logs = 19,
    /// Request an internal self test.
    SelfTest = 20,
    /// Self test result.
    Tested = 21,
    /// Host endpoint connected.
    Connected = 22,
    /// Host endpoint disconnected.
    Disconnected = 23,
    /// One metric.
    Metric = 24,
    /// Batch of metrics.
    Metrics = 25,
    /// Request neighbor awareness configuration.
    NanRequest = 26,
    /// Report neighbor awareness state.
    NanUpdate = 27,
    /// Enable crash on a health monitor failure.
    DebugConfiguration = 28,
    /// Request liveness check.
    Pulse = 29,
    /// Liveness response.
    PulseResponse = 30,
    /// Token database location.
    TokenDatabase = 31,
    /// Reliable nanoapp status.
    Delivery = 32,
    /// Offload an LE socket.
    OpenSocket = 33,
    /// LE socket open result.
    SocketResult = 34,
    /// Firmware requests socket close.
    CloseSocket = 35,
    /// Host acknowledges socket close.
    SocketClosed = 36,
    /// Request message hubs and endpoints.
    Discover = 37,
    /// Message hubs and endpoints.
    Directory = 38,
    /// Register a message hub.
    RegisterHub = 39,
    /// Remove a message hub.
    UnregisterHub = 40,
    /// Register an endpoint.
    RegisterEndpoint = 41,
    /// Remove an endpoint.
    UnregisterEndpoint = 42,
    /// Request an endpoint session.
    OpenSession = 43,
    /// Accept a session.
    SessionOpened = 44,
    /// Close a session or reject a request.
    SessionClosed = 45,
    /// Session data.
    SessionMessage = 46,
    /// Session delivery status.
    SessionDelivery = 47,
}
impl Tag {
    /// Read a schema union tag.
    pub const fn from_wire(value: u8) -> Option<Self> {
        match value {
            1 => Some(Self::Nanoapp),
            2 => Some(Self::QueryHub),
            3 => Some(Self::Hub),
            4 => Some(Self::ListApps),
            5 => Some(Self::Apps),
            6 => Some(Self::Load),
            7 => Some(Self::Loaded),
            8 => Some(Self::Unload),
            9 => Some(Self::Unloaded),
            10 => Some(Self::Log),
            11 => Some(Self::Time),
            12 => Some(Self::Dump),
            13 => Some(Self::DumpData),
            14 => Some(Self::DumpResult),
            15 => Some(Self::QueryTime),
            16 => Some(Self::AcquireMic),
            17 => Some(Self::ReleaseMic),
            18 => Some(Self::Setting),
            19 => Some(Self::Logs),
            20 => Some(Self::SelfTest),
            21 => Some(Self::Tested),
            22 => Some(Self::Connected),
            23 => Some(Self::Disconnected),
            24 => Some(Self::Metric),
            25 => Some(Self::Metrics),
            26 => Some(Self::NanRequest),
            27 => Some(Self::NanUpdate),
            28 => Some(Self::DebugConfiguration),
            29 => Some(Self::Pulse),
            30 => Some(Self::PulseResponse),
            31 => Some(Self::TokenDatabase),
            32 => Some(Self::Delivery),
            33 => Some(Self::OpenSocket),
            34 => Some(Self::SocketResult),
            35 => Some(Self::CloseSocket),
            36 => Some(Self::SocketClosed),
            37 => Some(Self::Discover),
            38 => Some(Self::Directory),
            39 => Some(Self::RegisterHub),
            40 => Some(Self::UnregisterHub),
            41 => Some(Self::RegisterEndpoint),
            42 => Some(Self::UnregisterEndpoint),
            43 => Some(Self::OpenSession),
            44 => Some(Self::SessionOpened),
            45 => Some(Self::SessionClosed),
            46 => Some(Self::SessionMessage),
            47 => Some(Self::SessionDelivery),
            _ => None,
        }
    }
}
/// A single CHRE union member. Variable-length fields borrow the backing packet.
#[derive(Clone, Copy, Debug)]
pub enum Message<'a> {
    /// Nanoapp data.
    Nanoapp(Nanoapp<'a>),
    /// Query hub information.
    QueryHub,
    /// Hub information response.
    Hub(HubInfo<'a>),
    /// Request the app inventory.
    ListApps,
    /// Nanoapp inventory.
    Apps(Sequence<'a, App<'a>>),
    /// Load an application or fragment.
    Load(Load<'a>),
    /// Load response.
    Loaded(LoadResult),
    /// Request unloading.
    Unload(Unload),
    /// Unload response.
    Unloaded(UnloadResult),
    /// Legacy packed logs.
    Log(&'a [u8]),
    /// Host clock offset in nanoseconds.
    Time(i64),
    /// Request a debug dump.
    Dump,
    /// One debug dump data block.
    DumpData(&'a [u8]),
    /// Debug dump completion.
    DumpResult(DumpResult),
    /// Request host time synchronization.
    QueryTime,
    /// Request low-power microphone access.
    AcquireMic,
    /// Release low-power microphone access.
    ReleaseMic,
    /// Host setting update.
    Setting(Change),
    /// Version two packed logs.
    Logs(Logs<'a>),
    /// Request an internal self test.
    SelfTest,
    /// Self test result.
    Tested(bool),
    /// Host endpoint connected.
    Connected(Connected<'a>),
    /// Host endpoint disconnected.
    Disconnected(u16),
    /// One metric.
    Metric(Metric<'a>),
    /// Batch of metrics.
    Metrics(Sequence<'a, Metric<'a>>),
    /// Request neighbor awareness configuration.
    NanRequest(bool),
    /// Report neighbor awareness state.
    NanUpdate(bool),
    /// Enable crash on a health monitor failure.
    DebugConfiguration(bool),
    /// Request liveness check.
    Pulse,
    /// Liveness response.
    PulseResponse,
    /// Token database location.
    TokenDatabase(Database),
    /// Reliable nanoapp status.
    Delivery(Delivery),
    /// Offload an LE socket.
    OpenSocket(Socket<'a>),
    /// LE socket open result.
    SocketResult(SocketResult<'a>),
    /// Firmware requests socket close.
    CloseSocket(CloseSocket<'a>),
    /// Host acknowledges socket close.
    SocketClosed(i64),
    /// Request message hubs and endpoints.
    Discover,
    /// Message hubs and endpoints.
    Directory(Directory<'a>),
    /// Register a message hub.
    RegisterHub(Hub<'a>),
    /// Remove a message hub.
    UnregisterHub(i64),
    /// Register an endpoint.
    RegisterEndpoint(Endpoint<'a>),
    /// Remove an endpoint.
    UnregisterEndpoint(EndpointId),
    /// Request an endpoint session.
    OpenSession(OpenSession<'a>),
    /// Accept a session.
    SessionOpened(u16),
    /// Close a session or reject a request.
    SessionClosed(SessionClosed),
    /// Session data.
    SessionMessage(SessionMessage<'a>),
    /// Session delivery status.
    SessionDelivery(SessionDelivery),
}
impl<'a> Message<'a> {
    /// Numeric discriminator.
    pub const fn tag(self) -> Tag {
        match self {
            Self::Nanoapp(_) => Tag::Nanoapp,
            Self::QueryHub => Tag::QueryHub,
            Self::Hub(_) => Tag::Hub,
            Self::ListApps => Tag::ListApps,
            Self::Apps(_) => Tag::Apps,
            Self::Load(_) => Tag::Load,
            Self::Loaded(_) => Tag::Loaded,
            Self::Unload(_) => Tag::Unload,
            Self::Unloaded(_) => Tag::Unloaded,
            Self::Log(_) => Tag::Log,
            Self::Time(_) => Tag::Time,
            Self::Dump => Tag::Dump,
            Self::DumpData(_) => Tag::DumpData,
            Self::DumpResult(_) => Tag::DumpResult,
            Self::QueryTime => Tag::QueryTime,
            Self::AcquireMic => Tag::AcquireMic,
            Self::ReleaseMic => Tag::ReleaseMic,
            Self::Setting(_) => Tag::Setting,
            Self::Logs(_) => Tag::Logs,
            Self::SelfTest => Tag::SelfTest,
            Self::Tested(_) => Tag::Tested,
            Self::Connected(_) => Tag::Connected,
            Self::Disconnected(_) => Tag::Disconnected,
            Self::Metric(_) => Tag::Metric,
            Self::Metrics(_) => Tag::Metrics,
            Self::NanRequest(_) => Tag::NanRequest,
            Self::NanUpdate(_) => Tag::NanUpdate,
            Self::DebugConfiguration(_) => Tag::DebugConfiguration,
            Self::Pulse => Tag::Pulse,
            Self::PulseResponse => Tag::PulseResponse,
            Self::TokenDatabase(_) => Tag::TokenDatabase,
            Self::Delivery(_) => Tag::Delivery,
            Self::OpenSocket(_) => Tag::OpenSocket,
            Self::SocketResult(_) => Tag::SocketResult,
            Self::CloseSocket(_) => Tag::CloseSocket,
            Self::SocketClosed(_) => Tag::SocketClosed,
            Self::Discover => Tag::Discover,
            Self::Directory(_) => Tag::Directory,
            Self::RegisterHub(_) => Tag::RegisterHub,
            Self::UnregisterHub(_) => Tag::UnregisterHub,
            Self::RegisterEndpoint(_) => Tag::RegisterEndpoint,
            Self::UnregisterEndpoint(_) => Tag::UnregisterEndpoint,
            Self::OpenSession(_) => Tag::OpenSession,
            Self::SessionOpened(_) => Tag::SessionOpened,
            Self::SessionClosed(_) => Tag::SessionClosed,
            Self::SessionMessage(_) => Tag::SessionMessage,
            Self::SessionDelivery(_) => Tag::SessionDelivery,
        }
    }
    fn read(tag: Tag, t: Table<'a>) -> flatbuffers::Result<Self> {
        Ok(match tag {
            Tag::Nanoapp => Self::Nanoapp(Nanoapp::read(t)?),
            Tag::QueryHub => Self::QueryHub,
            Tag::Hub => Self::Hub(HubInfo::read(t)?),
            Tag::ListApps => Self::ListApps,
            Tag::Apps => Self::Apps(Sequence::read(t, 0, true)?),
            Tag::Load => Self::Load(Load::read(t)?),
            Tag::Loaded => Self::Loaded(LoadResult::read(t)?),
            Tag::Unload => Self::Unload(Unload::read(t)?),
            Tag::Unloaded => Self::Unloaded(UnloadResult::read(t)?),
            Tag::Log => Self::Log(t.bytes(0)?.unwrap_or_default()),
            Tag::Time => Self::Time(t.scalar(0, 0)?),
            Tag::Dump => Self::Dump,
            Tag::DumpData => Self::DumpData(t.bytes(0)?.unwrap_or_default()),
            Tag::DumpResult => Self::DumpResult(DumpResult::read(t)?),
            Tag::QueryTime => Self::QueryTime,
            Tag::AcquireMic => Self::AcquireMic,
            Tag::ReleaseMic => Self::ReleaseMic,
            Tag::Setting => Self::Setting(Change::read(t)?),
            Tag::Logs => Self::Logs(Logs::read(t)?),
            Tag::SelfTest => Self::SelfTest,
            Tag::Tested => Self::Tested(t.scalar(0, false)?),
            Tag::Connected => Self::Connected(Connected::read(t)?),
            Tag::Disconnected => Self::Disconnected(t.scalar(0, 0)?),
            Tag::Metric => Self::Metric(Metric::read(t)?),
            Tag::Metrics => Self::Metrics(Sequence::read(t, 0, false)?),
            Tag::NanRequest => Self::NanRequest(t.scalar(0, false)?),
            Tag::NanUpdate => Self::NanUpdate(t.scalar(0, false)?),
            Tag::DebugConfiguration => Self::DebugConfiguration(t.scalar(0, false)?),
            Tag::Pulse => Self::Pulse,
            Tag::PulseResponse => Self::PulseResponse,
            Tag::TokenDatabase => Self::TokenDatabase(Database::read(t)?),
            Tag::Delivery => Self::Delivery(Delivery::read(t)?),
            Tag::OpenSocket => Self::OpenSocket(Socket::read(t)?),
            Tag::SocketResult => Self::SocketResult(SocketResult::read(t)?),
            Tag::CloseSocket => Self::CloseSocket(CloseSocket::read(t)?),
            Tag::SocketClosed => Self::SocketClosed(t.scalar(0, 0)?),
            Tag::Discover => Self::Discover,
            Tag::Directory => Self::Directory(Directory::read(t)?),
            Tag::RegisterHub => Self::RegisterHub(Hub::read(t.required_table(0)?)?),
            Tag::UnregisterHub => Self::UnregisterHub(t.scalar(0, 0)?),
            Tag::RegisterEndpoint => Self::RegisterEndpoint(Endpoint::read(t.required_table(0)?)?),
            Tag::UnregisterEndpoint => {
                Self::UnregisterEndpoint(EndpointId::read(t.required_table(0)?)?)
            }
            Tag::OpenSession => Self::OpenSession(OpenSession::read(t)?),
            Tag::SessionOpened => Self::SessionOpened(t.scalar(0, 0)?),
            Tag::SessionClosed => Self::SessionClosed(SessionClosed::read(t)?),
            Tag::SessionMessage => Self::SessionMessage(SessionMessage::read(t)?),
            Tag::SessionDelivery => Self::SessionDelivery(SessionDelivery::read(t)?),
        })
    }
    fn write(self, b: &mut Builder<'_>) -> flatbuffers::Result<Offset> {
        match self {
            Self::Nanoapp(v) => v.write(b),
            Self::QueryHub
            | Self::ListApps
            | Self::Dump
            | Self::QueryTime
            | Self::AcquireMic
            | Self::ReleaseMic
            | Self::SelfTest
            | Self::Pulse
            | Self::PulseResponse
            | Self::Discover => b.table(&[]),
            Self::Hub(v) => v.write(b),
            Self::Apps(v) => {
                let data = v.write(b)?;
                b.table(&[data.into()])
            }
            Self::Load(v) => v.write(b),
            Self::Loaded(v) => v.write(b),
            Self::Unload(v) => v.write(b),
            Self::Unloaded(v) => v.write(b),
            Self::Log(v) | Self::DumpData(v) => {
                let data = b.bytes(v)?;
                b.table(&[data.into()])
            }
            Self::Time(v) | Self::SocketClosed(v) | Self::UnregisterHub(v) => {
                b.table(&[Field::I64(v)])
            }
            Self::DumpResult(v) => v.write(b),
            Self::Setting(v) => v.write(b),
            Self::Logs(v) => v.write(b),
            Self::Tested(v)
            | Self::NanRequest(v)
            | Self::NanUpdate(v)
            | Self::DebugConfiguration(v) => b.table(&[Field::Bool(v)]),
            Self::Connected(v) => v.write(b),
            Self::Disconnected(v) | Self::SessionOpened(v) => b.table(&[Field::U16(v)]),
            Self::Metric(v) => v.write(b),
            Self::Metrics(v) => {
                let data = v.write(b)?;
                b.table(&[data.into()])
            }
            Self::TokenDatabase(v) => v.write(b),
            Self::Delivery(v) => v.write(b),
            Self::OpenSocket(v) => v.write(b),
            Self::SocketResult(v) => v.write(b),
            Self::CloseSocket(v) => v.write(b),
            Self::Directory(v) => v.write(b),
            Self::RegisterHub(v) => {
                let data = v.write(b)?;
                b.table(&[data.into()])
            }
            Self::RegisterEndpoint(v) => {
                let data = v.write(b)?;
                b.table(&[data.into()])
            }
            Self::UnregisterEndpoint(v) => {
                let data = v.write(b)?;
                b.table(&[data.into()])
            }
            Self::OpenSession(v) => v.write(b),
            Self::SessionClosed(v) => v.write(b),
            Self::SessionMessage(v) => v.write(b),
            Self::SessionDelivery(v) => v.write(b),
        }
    }
}

/// One CHRE MessageContainer.
#[derive(Clone, Copy, Debug)]
pub struct Envelope<'a> {
    /// HostAddress.client_id. Zero is present even for a broadcast.
    pub client: u16,
    /// Typed message body.
    pub message: Message<'a>,
}
impl<'a> Envelope<'a> {
    /// Inspect the required envelope fields and raw union body, including
    /// unknown member types that an integration might handle separately.
    pub fn inspect(bytes: &'a [u8]) -> Result<(u16, u8, Table<'a>)> {
        let root = Table::root(bytes).map_err(decode)?;
        let client = root
            .get(2)
            .map_err(decode)?
            .ok_or_else(|| decode(flatbuffers::Error::Missing))?;
        let tag = root.scalar(0, 0).map_err(decode)?;
        let body = root.required_table(1).map_err(decode)?;
        Ok((client, tag, body))
    }
    /// Decode a known message. List entries are checked when visited.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (client, tag, body) = Self::inspect(bytes)?;
        let kind = Tag::from_wire(tag).ok_or(Error::Unsupported(Unsupported::Tag(tag)))?;
        let message = Message::read(kind, body).map_err(decode)?;
        Ok(Self { client, message })
    }
    /// Build a complete frame into the prefix of the supplied slice.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        let mut b = Builder::new(dst);
        let body = self.message.write(&mut b).map_err(encode)?;
        let root = b
            .table(&[
                Field::U8(self.message.tag() as u8),
                body.into(),
                Field::U16(self.client),
            ])
            .map_err(encode)?;
        b.finish_into(root).map_err(encode)
    }
}
