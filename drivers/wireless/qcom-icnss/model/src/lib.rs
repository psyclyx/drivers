//! Remote WLFW and DMS services with explicit boot phases, calibration
//! files, per-command fault injection and a platform resource ledger.
#![forbid(unsafe_code)]
use hw::Kind;
use ipc::Datagram;
use qcom_icnss::{DMS, Resource, WLFW};
use qmi::{
    Header, Message, Status, code, dms,
    wlfw::{
        self, Calibration, Capabilities, Chip, ConfigView, Diagnostic, Features, Firmware,
        Fragment, Indication, Mode, Pipe, Region, Regions, Registration, Reply, Request, Response,
        ServicePipe, Shadow, id,
    },
};
use qrtr::Address;
use qrtr::Server;
use sim::Presence;
use std::collections::VecDeque;

/// Synthetic integrated firmware service.
pub const WLAN: Server = Server {
    service: WLFW,
    address: Address::new(2, 0x4010),
};
/// Synthetic DMS service.
pub const MODEM: Server = Server {
    service: DMS,
    address: Address::new(2, 0x4011),
};

/// Independent service options.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Firmware status bits reported during registration.
    pub status: u64,
    /// Optional fixed response to MSA_INFO. The default partitions the
    /// host carveout into two regions.
    pub regions: Option<Regions>,
    /// MSA diagnostic record.
    pub diagnostic: Diagnostic,
    /// XO calibration byte.
    pub xo: Option<u8>,
    /// Require board file and calibration report before readiness.
    pub host_board: bool,
    /// Number of RF chains reported during capability exchange.
    pub chains: Option<u32>,
    /// Generate readiness events automatically.
    pub ready: bool,
    /// Optional provisioned MAC address.
    pub mac: Option<[u8; 6]>,
    /// Refuse initial transmit attempts.
    pub blocked: usize,
    /// Empty receive polls after each accepted datagram.
    pub latency: usize,
    /// Remove the transport before this operation, zero based.
    pub remove_at: Option<usize>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            status: 0,
            regions: None,
            diagnostic: Diagnostic {
                offset: Some(0x100),
                length: Some(16),
            },
            xo: Some(12),
            host_board: false,
            chains: Some(2),
            ready: true,
            mac: Some([2, 0, 0, 0, 0, 7]),
            blocked: 0,
            latency: 0,
            remove_at: None,
        }
    }
}

/// The next matching command can be delayed, lost or rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Fail before command execution.
    Reject(u16),
    /// Execute the command without confirming.
    Silence,
    /// Shorten the response after encoding.
    Truncate,
    /// Precede the response with a stale transaction.
    Stale,
    /// Send a matching reply from another peer before the right one.
    OtherPeer,
    /// Send a restart event before the response.
    Restart,
    /// Report an impossible length.
    Oversize,
    /// Wrong offset or segment number in an update response.
    BadSegment,
    /// Reject only the final BDF after accepting all bytes.
    LastMalformed,
}

#[derive(Debug, Default)]
struct Download {
    next: u32,
    bytes: Vec<u8>,
}
impl Download {
    fn accept(&mut self, part: Fragment<'_>) -> bool {
        if part.segment == 0 {
            self.next = 0;
            self.bytes.clear();
        }
        let Some(end) = self.bytes.len().checked_add(part.data.len()) else {
            return false;
        };
        if part.segment != self.next
            || end > part.total as usize
            || (end == part.total as usize) != part.last
        {
            return false;
        }
        self.bytes.extend_from_slice(part.data);
        self.next += 1;
        true
    }
}

/// State of an emulated firmware endpoint.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    operations: usize,
    blocked: usize,
    latency: usize,
    oversize: bool,
    faults: Vec<(u16, Fault)>,
    incoming: VecDeque<(Address, Vec<u8>)>,
    sent: Vec<(Address, Vec<u8>)>,
    board: Download,
    calibrations: [Download; 5],
    updates: [Vec<u8>; 5],
    registered: Option<Registration>,
    /// Requested MSA range.
    pub shared: Option<(u64, u32)>,
    /// Host declared assignment complete.
    pub shared_ready: bool,
    /// Firmware allows WLAN startup.
    pub operational: bool,
    /// Last submitted calibration metadata.
    pub report: Option<Calibration>,
    /// Latest host MAC.
    pub mac: Option<[u8; 6]>,
    /// Active WLAN mode.
    pub mode: Mode,
    /// Firmware wake vote.
    pub awake: bool,
    /// Low power mode.
    pub asleep: bool,
    /// Accepted target configuration.
    pub pipes: Vec<Pipe>,
    /// Service route table.
    pub routes: Vec<ServicePipe>,
    /// First generation shadow register mappings.
    pub shadow: Vec<Shadow>,
    /// Reported voltage samples.
    pub voltages: Vec<u64>,
    /// Selected feature mask.
    pub features: u64,
    /// Restart acknowledgement received.
    pub restart_ack: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Empty indication queue and no registered client.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0),
            operations: 0,
            blocked: cfg.blocked,
            latency: 0,
            oversize: false,
            faults: Vec::new(),
            incoming: VecDeque::new(),
            sent: Vec::new(),
            board: Download::default(),
            calibrations: core::array::from_fn(|_| Download::default()),
            updates: core::array::from_fn(|_| Vec::new()),
            registered: None,
            shared: None,
            shared_ready: false,
            operational: cfg.status & wlfw::status::FW_READY != 0,
            report: None,
            mac: None,
            mode: Mode::Off,
            awake: false,
            asleep: false,
            pipes: Vec::new(),
            routes: Vec::new(),
            shadow: Vec::new(),
            voltages: Vec::new(),
            features: 0,
            restart_ack: false,
        }
    }
    /// Initial settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Apply a fault to the next command with the given message number.
    pub fn inject(&mut self, message: u16, fault: Fault) {
        self.faults.push((message, fault));
    }
    /// Close the QRTR endpoint.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Withhold the next count transmit attempts.
    pub fn block(&mut self, count: usize) {
        self.blocked = count;
    }
    /// Number of transmit and receive calls.
    pub const fn operations(&self) -> usize {
        self.operations
    }
    /// Accepted host commands with their destination.
    pub fn sent(&self) -> &[(Address, Vec<u8>)] {
        &self.sent
    }
    /// Accepted message IDs, excluding unsolicited events.
    pub fn ids(&self) -> impl Iterator<Item = u16> + '_ {
        self.sent
            .iter()
            .map(|(_, b)| Header::parse(b).unwrap().0.id)
    }
    /// Most recent board file.
    pub fn board(&self) -> &[u8] {
        &self.board.bytes
    }
    /// Downloaded calibration bytes for the given index.
    pub fn calibration(&self, index: usize) -> Option<&[u8]> {
        self.calibrations.get(index).map(|v| v.bytes.as_slice())
    }
    /// Install firmware calibration data and queue a transfer request.
    pub fn update(&mut self, file: u32, bytes: &[u8]) {
        self.updates[file as usize] = bytes.to_vec();
        self.notify(Indication::Update {
            file,
            size: u32::try_from(bytes.len()).unwrap(),
            location: Some(1),
        });
    }
    /// Queue a spontaneous event.
    pub fn notify(&mut self, event: Indication<'_>) {
        if matches!(event, Indication::Ready) {
            self.operational = true;
        }
        let mut bytes = [0; 256];
        let n = event.write(&mut bytes, 0).unwrap();
        self.post(WLAN.address, &bytes[..n]);
    }
    /// Queue an arbitrary datagram for the driver.
    pub fn post(&mut self, from: Address, b: &[u8]) {
        self.incoming.push_back((from, b.to_vec()));
    }
    /// Take a datagram for forwarding through a simulated router.
    pub fn take(&mut self) -> Option<(Address, Vec<u8>)> {
        self.incoming.pop_front()
    }
    /// Turn one service into a responder for a connected QRTR fixture.
    /// Forward all replies and indications generated by each request.
    /// Use [`Self::take`] instead for scripted backpressure, multiple
    /// senders or service removal.
    pub fn responder(mut self, peer: Address) -> impl FnMut(&[u8]) -> Vec<Vec<u8>> {
        move |bytes| {
            assert_eq!(self.try_send_to(peer, bytes), Ok(true));
            let mut out = Vec::new();
            while let Some((sender, payload)) = self.take() {
                assert_eq!(sender, peer);
                out.push(payload);
            }
            out
        }
    }
    fn touch(&mut self) -> Result<(), Kind> {
        if self.cfg.remove_at == Some(self.operations) {
            self.vanish();
        }
        self.operations += 1;
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(Kind::Gone)
        }
    }
    fn fail(id: u16, error: u16) -> Response<'static> {
        Response::failure(id, error)
    }
    fn wlan(&mut self, msg: Message<'_>, fault: Option<Fault>) -> Response<'_> {
        let id = msg.header.id;
        let wrong_state = Self::fail(id, code::INCOMPATIBLE_STATE);
        if self.registered.is_none() && id != id::IND_REGISTER {
            return wrong_state;
        }
        if id == id::WLAN_CFG {
            if !self.operational {
                return wrong_state;
            }
            let Ok(view) = ConfigView::parse(msg) else {
                return Self::fail(id, code::MALFORMED_MSG);
            };
            self.pipes = view.engines().collect();
            self.routes = view.routes().collect();
            self.shadow = view.shadow().into_iter().flatten().collect();
            return Response::ok(Reply::Ack(id));
        }
        let Ok(req) = Request::parse(msg) else {
            return Self::fail(id, code::MALFORMED_MSG);
        };
        let ack = Reply::Ack(id);
        let reply = match req {
            Request::Register(registration) => {
                self.registered = Some(registration);
                Reply::Registered(Some(self.cfg.status))
            }
            Request::MsaInfo { address, size } => {
                self.shared = Some((address, size));
                let half = size / 2;
                let regions = self.cfg.regions.unwrap_or_else(|| {
                    Regions::new(&[
                        Region {
                            address,
                            size: half,
                            secure: true,
                        },
                        Region {
                            address: address.saturating_add(u64::from(half)),
                            size: size - half,
                            secure: false,
                        },
                    ])
                    .unwrap()
                });
                Reply::Regions(regions)
            }
            Request::MsaReady => {
                if self.shared.is_none() {
                    return wrong_state;
                }
                self.shared_ready = true;
                if self.registered.is_some_and(|r| r.xo == Some(true))
                    && let Some(xo) = self.cfg.xo
                {
                    self.notify(Indication::Xo(xo));
                }
                self.notify(Indication::MsaReady(self.cfg.diagnostic));
                ack
            }
            Request::Capabilities => {
                if !self.shared_ready {
                    return wrong_state;
                }
                if self.cfg.ready && !self.cfg.host_board {
                    self.notify(Indication::Ready);
                }
                Reply::Capabilities(Capabilities {
                    chip: Some(Chip { id: 7, family: 3 }),
                    board: Some(11),
                    soc: Some(21),
                    firmware: Some(Firmware {
                        version: 0x0102_0304,
                        timestamp: b"sim",
                    }),
                    build: Some(b"wl-test"),
                    macs: Some(1),
                    chain_capability: self.cfg.chains,
                    ..Capabilities::default()
                })
            }
            Request::Features(mask) => {
                let previous = self.features;
                if let Some(mask) = mask {
                    self.features = mask;
                }
                Reply::Features(Features {
                    previous: Some(previous),
                    current: Some(self.features),
                })
            }
            Request::Board { fragment, .. } => {
                if !self.shared_ready || !self.board.accept(fragment) {
                    return wrong_state;
                }
                if fragment.last && fault == Some(Fault::LastMalformed) {
                    return Self::fail(id, code::MALFORMED_MSG);
                }
                Reply::Board(None)
            }
            Request::Report(report) => {
                if self.cfg.host_board && self.board.bytes.is_empty() {
                    return wrong_state;
                }
                self.report = Some(report);
                if self.cfg.ready && self.cfg.host_board {
                    self.notify(Indication::Ready);
                }
                ack
            }
            Request::Download { fragment, .. } => {
                if !self.calibrations[fragment.file as usize].accept(fragment) {
                    return wrong_state;
                }
                ack
            }
            Request::Update { file, segment } => {
                let bytes = &self.updates[file as usize];
                let Some(start) = (segment as usize).checked_mul(wlfw::MAX_DATA) else {
                    return wrong_state;
                };
                let Some(tail) = bytes.get(start..) else {
                    return wrong_state;
                };
                if tail.is_empty() {
                    return wrong_state;
                }
                let data = &tail[..tail.len().min(wlfw::MAX_DATA)];
                let fragment = Fragment {
                    file,
                    total: u32::try_from(bytes.len()).unwrap(),
                    segment: if fault == Some(Fault::BadSegment) {
                        segment.wrapping_add(1)
                    } else {
                        segment
                    },
                    data,
                    last: data.len() == tail.len(),
                };
                Reply::Update {
                    fragment,
                    location: Some(1),
                }
            }
            Request::Mode { mode, .. } => {
                if mode != Mode::Off && !self.operational {
                    return wrong_state;
                }
                self.mode = mode;
                ack
            }
            Request::Mac(mac) => {
                self.mac = Some(mac);
                ack
            }
            Request::Battery(v) => {
                self.voltages.push(v);
                ack
            }
            Request::PowerSave(sleep) => {
                self.asleep = sleep;
                ack
            }
            Request::Wake(wake) => {
                self.awake = wake;
                ack
            }
            Request::RestartAck => {
                self.restart_ack = true;
                ack
            }
            Request::Antenna => Reply::Antenna(Some(1)),
            _ => ack,
        };
        Response::ok(reply)
    }

    fn process(&mut self, dest: Address, bytes: &[u8]) -> Result<(), Kind> {
        let msg = Message::parse(bytes).map_err(|_| Kind::Invalid)?;
        let (tx, id) = (msg.header.transaction, msg.header.id);
        let fault = self
            .faults
            .iter()
            .position(|(n, _)| *n == id)
            .map(|i| self.faults.remove(i).1);
        let mut reply = [0; wlfw::MAX_MESSAGE];
        let n = if dest == MODEM.address {
            if dms::Device::parse(msg) != Ok(dms::Device::Wlan) {
                return Err(Kind::Invalid);
            }
            let status = match fault {
                Some(Fault::Reject(error)) => Status::failure(error),
                _ if self.cfg.mac.is_none() => Status::failure(dms::NOT_PROVISIONED),
                _ => Status::OK,
            };
            dms::MacAddress {
                status,
                address: self.cfg.mac.as_ref().map(<[u8; 6]>::as_slice),
            }
            .write(&mut reply, tx)
        } else if dest == WLAN.address {
            let response = if let Some(Fault::Reject(error)) = fault {
                Self::fail(id, error)
            } else {
                self.wlan(msg, fault)
            };
            response.write(&mut reply, tx)
        } else {
            return Err(Kind::Invalid);
        }
        .map_err(|_| Kind::Device)?;
        let reply = &mut reply[..n];
        match fault {
            Some(Fault::Silence) => return Ok(()),
            Some(Fault::Truncate) => {
                self.post(dest, &reply[..n - 1]);
                return Ok(());
            }
            Some(Fault::Stale) => {
                reply[1] ^= 1;
                self.post(dest, reply);
                reply[1] ^= 1;
            }
            Some(Fault::OtherPeer) => self.post(Address::new(dest.node + 1, dest.port), reply),
            Some(Fault::Restart) => self.notify(Indication::Restart(wlfw::Restart {
                cause: Some(3),
                function: Some(b"restart"),
                ..wlfw::Restart::default()
            })),
            Some(Fault::Oversize) => {
                self.oversize = true;
                return Ok(());
            }
            _ => {}
        }
        self.post(dest, reply);
        Ok(())
    }
}
impl Datagram for Model {
    type Address = Address;
    type Error = Kind;
    fn try_send_to(&mut self, dest: Address, bytes: &[u8]) -> Result<bool, Kind> {
        self.touch()?;
        if self.blocked > 0 {
            self.blocked -= 1;
            return Ok(false);
        }
        self.process(dest, bytes)?;
        self.latency = self.cfg.latency;
        self.sent.push((dest, bytes.to_vec()));
        Ok(true)
    }
    fn try_recv_from(&mut self, dst: &mut [u8]) -> Result<Option<(Address, usize)>, Kind> {
        self.touch()?;
        if self.latency > 0 {
            self.latency -= 1;
            return Ok(None);
        }
        if core::mem::take(&mut self.oversize) {
            return Ok(Some((WLAN.address, dst.len() + 1)));
        }
        let Some((from, data)) = self.incoming.front() else {
            return Ok(None);
        };
        let value = (*from, data.len());
        dst.get_mut(..data.len())
            .ok_or(Kind::Invalid)?
            .copy_from_slice(data);
        self.incoming.pop_front();
        Ok(Some(value))
    }
}

/// Platform callback model. Detects double acquisition and release.
#[derive(Debug, Default)]
pub struct Platform {
    /// Committed resource transitions.
    pub actions: Vec<(Resource, bool)>,
    /// Currently held resources.
    pub held: Vec<Resource>,
    /// Fail the next matching transition once.
    pub fail: Option<(Resource, bool)>,
}
impl Platform {
    /// Reconcile an interrupted callback without taking a second
    /// reference or releasing one that was never acquired.
    pub fn reconcile(&mut self, resource: Resource, on: bool) -> bool {
        self.held.contains(&resource) == on || self.change(resource, on)
    }
    /// Use as `async |key,on| platform.change(key,on)`.
    pub fn change(&mut self, resource: Resource, on: bool) -> bool {
        if self.fail == Some((resource, on)) {
            self.fail = None;
            return false;
        }
        self.actions.push((resource, on));
        if on {
            assert!(
                !self.held.contains(&resource),
                "double acquire {resource:?}"
            );
            self.held.push(resource);
        } else {
            let i = self
                .held
                .iter()
                .position(|r| *r == resource)
                .expect("double release");
            self.held.remove(i);
        }
        true
    }
}
