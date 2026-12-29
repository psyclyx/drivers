//! A Bluetooth controller as the host sees it through HCI: it takes
//! command and ACL packets and produces events and ACL packets at virtual
//! times. Written from the Core specification (Vol 4 Part E §7): every
//! event and return parameter block is laid out here byte by byte; only
//! the command and ACL headers are decoded with `halos-bt-hci`'s `wire`.
//!
//! The controller knows nothing about its transport: the direct transport
//! ([`crate::ModelTransport`]) and `halos-btusb-model`'s USB function both
//! wrap it.

use std::collections::VecDeque;
use std::time::Duration;

use bt_hci::wire::{AclHeader, BdAddr, CommandHeader, Opcode, PacketType};

/// A remote BR/EDR device within inquiry/page range.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Peer {
    /// Its address.
    pub bdaddr: BdAddr,
    /// Class of device.
    pub dev_class: [u8; 3],
    /// RSSI of its inquiry responses.
    pub rssi: i8,
    /// Accepts pages.
    pub connectable: bool,
}

/// A remote LE device advertising.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LePeer {
    /// Address type (0 public, 1 random).
    pub addr_type: u8,
    /// Address.
    pub addr: BdAddr,
    /// Advertising data (at most 31 bytes).
    pub data: Vec<u8>,
    /// RSSI.
    pub rssi: i8,
    /// Advertises connectably (`ADV_IND`) rather than `ADV_NONCONN_IND`.
    pub connectable: bool,
}

/// How the modelled controller is built.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Public address.
    pub bdaddr: BdAddr,
    /// HCI version.
    pub hci_ver: u8,
    /// HCI revision.
    pub hci_rev: u16,
    /// LMP version.
    pub lmp_ver: u8,
    /// Company identifier.
    pub manufacturer: u16,
    /// LMP subversion.
    pub lmp_subver: u16,
    /// LMP feature pages 0 and 2 (page 1 is the host's, built from what
    /// the host writes).
    pub features: [u8; 8],
    /// Page 2.
    pub features2: [u8; 8],
    /// Highest feature page.
    pub max_page: u8,
    /// Supported commands; `None` makes Read Local Supported Commands an
    /// unknown command (a Bluetooth 1.1 controller).
    pub commands: Option<[u8; 64]>,
    /// LE features.
    pub le_features: [u8; 8],
    /// LE supported states.
    pub le_states: [u8; 8],
    /// ACL MTU.
    pub acl_mtu: u16,
    /// ACL buffers.
    pub acl_pkts: u16,
    /// SCO MTU.
    pub sco_mtu: u8,
    /// SCO buffers.
    pub sco_pkts: u16,
    /// LE MTU (0 = shared).
    pub le_mtu: u16,
    /// LE buffers.
    pub le_pkts: u8,
    /// Local name.
    pub name: String,
    /// Class of device.
    pub dev_class: [u8; 3],
    /// `Num_HCI_Command_Packets` the controller reports.
    pub ncmd: u8,
    /// Time from a command to its Command Complete/Status.
    pub cmd_latency: Duration,
    /// Time from Number Of Completed Packets' cause to the event.
    pub nocp_latency: Duration,
    /// Remote BR/EDR devices.
    pub peers: Vec<Peer>,
    /// Remote LE advertisers.
    pub le_peers: Vec<LePeer>,
    /// Time from inquiry start to each response.
    pub inquiry_response_gap: Duration,
    /// Time to page a device (Connection Complete after Create
    /// Connection); a page that fails takes the same time.
    pub page_time: Duration,
    /// Advertising interval of the LE peers.
    pub adv_interval: Duration,
    /// Echo every ACL packet the host sends back to it (a loopback peer).
    pub acl_echo: bool,
}

impl ModelConfig {
    /// A dual-mode Bluetooth 5.0 controller (BR/EDR with SSP, EIR, RSSI
    /// inquiry; LE with encryption and data length extension).
    #[must_use]
    pub fn dual_mode() -> Self {
        let mut c = [0u8; 64];
        for (o, m) in [
            (0, 0x20),  // Disconnect
            (5, 0x10),  // Write Default Link Policy Settings
            (6, 0xa0),  // Read/Delete Stored Link Key
            (8, 0x01),  // Read Page Scan Activity
            (9, 0x04),  // Read Voice Setting
            (13, 0x01), // Read Page Scan Type
            (22, 0x04), // Set Event Mask Page 2
            (25, 0x40), // LE Read Advertising Channel Tx Power
            (26, 0xd8), // LE Set Scan Enable, Create Connection, Accept List
            (34, 0x60), // LE Resolving List
            (35, 0x24), // LE Set RPA Timeout, Set Default PHY
            (38, 0x80), // LE Read Transmit Power
            (41, 0x08), // Read Local Simple Pairing Options
        ] {
            c[o] |= m;
        }
        Self {
            bdaddr: BdAddr::from_msb([0x00, 0x1a, 0x7d, 0xda, 0x71, 0x13]),
            hci_ver: 9,
            hci_rev: 0x0100,
            lmp_ver: 9,
            manufacturer: 2,
            lmp_subver: 0x0100,
            features: [0xff, 0xfe, 0x8f, 0xfe, 0xd8, 0x3f, 0x5b, 0x87],
            features2: [0x00, 0x03, 0, 0, 0, 0, 0, 0],
            max_page: 2,
            commands: Some(c),
            le_features: [0x21, 0x01, 0, 0, 0, 0, 0, 0],
            le_states: [0xff, 0xff, 0xff, 0xff, 0xff, 0x03, 0, 0],
            acl_mtu: 1021,
            acl_pkts: 8,
            sco_mtu: 64,
            sco_pkts: 8,
            le_mtu: 251,
            le_pkts: 4,
            name: "halos-bt-hci-model".to_string(),
            dev_class: [0x0c, 0x01, 0x1c],
            ncmd: 1,
            cmd_latency: Duration::from_micros(200),
            nocp_latency: Duration::from_millis(1),
            peers: vec![Peer {
                bdaddr: BdAddr::from_msb([0x00, 0x11, 0x22, 0x33, 0x44, 0x55]),
                dev_class: [0x04, 0x04, 0x24],
                rssi: -60,
                connectable: true,
            }],
            le_peers: vec![LePeer {
                addr_type: 1,
                addr: BdAddr::from_msb([0xc0, 0xde, 0x00, 0x00, 0xbe, 0xef]),
                data: vec![0x02, 0x01, 0x06, 0x05, 0x09, b'p', b'u', b'r', b'e'],
                rssi: -70,
                connectable: true,
            }],
            inquiry_response_gap: Duration::from_millis(300),
            page_time: Duration::from_millis(50),
            adv_interval: Duration::from_millis(100),
            acl_echo: false,
        }
    }

    /// An LE-only Bluetooth 5.2 controller.
    #[must_use]
    pub fn le_only() -> Self {
        let mut d = Self::dual_mode();
        d.hci_ver = 11;
        d.lmp_ver = 11;
        d.features = [0, 0, 0, 0, 0x60, 0, 0, 0];
        d.features2 = [0; 8];
        d.max_page = 0;
        d.acl_mtu = 0;
        d.acl_pkts = 0;
        d.sco_pkts = 0;
        d.peers.clear();
        d
    }

    /// A Bluetooth 1.1 dongle (CSR BlueCore2-ROM: manufacturer 10, LMP
    /// subversion equal to the HCI revision).
    #[must_use]
    pub fn bt11() -> Self {
        let mut d = Self::dual_mode();
        d.hci_ver = 1;
        d.lmp_ver = 1;
        d.manufacturer = 10;
        d.hci_rev = 0x020d;
        d.lmp_subver = 0x020d;
        d.features = [0xff, 0xff, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00];
        d.features2 = [0; 8];
        d.max_page = 0;
        d.commands = None;
        d.le_features = [0; 8];
        d.acl_mtu = 310;
        d.acl_pkts = 10;
        d.le_peers.clear();
        d
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::dual_mode()
    }
}

/// Faults to inject.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Fault {
    /// Never answer the next command with this opcode.
    DropResponse(Opcode),
    /// Answer the next command with this opcode with this status.
    Status(Opcode, u8),
    /// From now on report `Num_HCI_Command_Packets` 0 and never recover.
    NcmdStuck,
    /// Answer the next command with ncmd 0, then send a credits-only
    /// Command Complete (opcode 0, ncmd 1) this much later.
    NcmdZeroFor(Duration),
    /// Send a Hardware Error event with this code now.
    HardwareError(u8),
    /// The next event's header announces one byte more than it carries.
    CorruptNextEvent,
    /// Report more completed packets than were sent on this handle.
    BogusNocp(u16, u16),
}

/// One packet the controller has scheduled for the host.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Outbound {
    /// Virtual time (ns) it becomes available.
    pub at: u64,
    /// Its type.
    pub kind: PacketType,
    /// Its bytes.
    pub bytes: Vec<u8>,
}

/// A live connection.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConn {
    /// Handle.
    pub handle: u16,
    /// Remote address.
    pub peer: BdAddr,
    /// LE?
    pub le: bool,
    /// ACL packets received from the host.
    pub acl_rx: Vec<Vec<u8>>,
}

/// The controller.
#[derive(Debug, Clone)]
pub struct HciController {
    cfg: ModelConfig,
    out: VecDeque<Outbound>,
    faults: Vec<Fault>,
    /// Every command received, in order.
    pub commands: Vec<Opcode>,
    /// Every command packet received, in order.
    pub command_packets: Vec<Vec<u8>>,
    /// The page-1 event mask written.
    pub event_mask: Option<[u8; 8]>,
    /// The LE event mask written.
    pub le_event_mask: Option<[u8; 8]>,
    /// Host feature bits (features page 1).
    pub host_features: [u8; 8],
    /// Inquiry mode written.
    pub inquiry_mode: u8,
    /// Connections.
    pub conns: Vec<ModelConn>,
    next_handle: u16,
    inquiry_until: Option<u64>,
    le_scan: Option<(bool, u64)>,
    le_seen: Vec<BdAddr>,
    extended: Option<bool>,
    pending_le_conn: Option<(u8, BdAddr)>,
    pending_conn: Option<BdAddr>,
    ncmd_stuck: bool,
    corrupt_next: bool,
    /// Resets received.
    pub resets: u32,
    /// ACL packets in the controller's buffers not yet reported complete.
    pub acl_in_flight: u32,
    /// The most ACL packets ever in flight (must never exceed the pool).
    pub acl_in_flight_max: u32,
}

const EV_CMD_COMPLETE: u8 = 0x0e;
const EV_CMD_STATUS: u8 = 0x0f;

impl HciController {
    /// A powered controller.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            out: VecDeque::new(),
            faults: Vec::new(),
            commands: Vec::new(),
            command_packets: Vec::new(),
            event_mask: None,
            le_event_mask: None,
            host_features: [0; 8],
            inquiry_mode: 0,
            conns: Vec::new(),
            next_handle: 1,
            inquiry_until: None,
            le_scan: None,
            le_seen: Vec::new(),
            extended: None,
            pending_le_conn: None,
            pending_conn: None,
            ncmd_stuck: false,
            corrupt_next: false,
            resets: 0,
            acl_in_flight: 0,
            acl_in_flight_max: 0,
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Mutable configuration (add peers between scenarios).
    pub fn config_mut(&mut self) -> &mut ModelConfig {
        &mut self.cfg
    }

    /// Queue a fault. `HardwareError` and `BogusNocp` are emitted at `now_ns`.
    pub fn inject(&mut self, fault: Fault, now_ns: u64) {
        match fault {
            Fault::HardwareError(code) => self.event(now_ns, 0x10, &[code]),
            Fault::NcmdStuck => self.ncmd_stuck = true,
            Fault::CorruptNextEvent => self.corrupt_next = true,
            Fault::BogusNocp(h, n) => {
                let mut p = vec![1];
                p.extend_from_slice(&h.to_le_bytes());
                p.extend_from_slice(&n.to_le_bytes());
                self.event(now_ns, 0x13, &p);
            }
            f => self.faults.push(f),
        }
    }

    fn take_fault(&mut self, f: impl Fn(&Fault) -> bool) -> Option<Fault> {
        let i = self.faults.iter().position(f)?;
        Some(self.faults.remove(i))
    }

    fn ns(d: Duration) -> u64 {
        d.as_nanos() as u64
    }

    /// Schedule an event.
    fn event(&mut self, at: u64, code: u8, params: &[u8]) {
        let mut b = vec![code, params.len() as u8];
        b.extend_from_slice(params);
        if std::mem::take(&mut self.corrupt_next) {
            b[1] = b[1].wrapping_add(1);
        }
        self.push(at, PacketType::Event, b);
    }

    fn push(&mut self, at: u64, kind: PacketType, bytes: Vec<u8>) {
        // Keep the queue ordered by time; equal times stay FIFO.
        let i = self
            .out
            .iter()
            .rposition(|o| o.at <= at)
            .map_or(0, |i| i + 1);
        self.out.insert(i, Outbound { at, kind, bytes });
    }

    fn ncmd(&self) -> u8 {
        if self.ncmd_stuck { 0 } else { self.cfg.ncmd }
    }

    fn complete(&mut self, at: u64, op: Opcode, rp: &[u8]) {
        let o = op.0.to_le_bytes();
        let mut p = vec![self.ncmd(), o[0], o[1]];
        p.extend_from_slice(rp);
        self.event(at, EV_CMD_COMPLETE, &p);
    }

    fn status(&mut self, at: u64, op: Opcode, status: u8) {
        let o = op.0.to_le_bytes();
        let ncmd = self.ncmd();
        self.event(at, EV_CMD_STATUS, &[status, ncmd, o[0], o[1]]);
    }

    /// The next packet due at or before `now_ns`.
    pub fn pop_due(&mut self, now_ns: u64) -> Option<Outbound> {
        self.advance(now_ns);
        if self.out.front().is_none_or(|o| o.at > now_ns) {
            return None;
        }
        let o = self.out.pop_front()?;
        if o.kind == PacketType::Event && o.bytes.first() == Some(&0x13) {
            for c in o.bytes.get(3..).unwrap_or(&[]).as_chunks::<4>().0 {
                let n = u32::from(u16::from_le_bytes([c[2], c[3]]));
                self.acl_in_flight = self.acl_in_flight.saturating_sub(n);
            }
        }
        Some(o)
    }

    /// When the next packet is due.
    #[must_use]
    pub fn next_due(&self) -> Option<u64> {
        self.out.front().map(|o| o.at)
    }

    /// Packets scheduled and not yet taken.
    #[must_use]
    pub fn queued(&self) -> usize {
        self.out.len()
    }

    /// Generate time-driven traffic up to `now` (advertising reports).
    fn advance(&mut self, now: u64) {
        if let Some((active, mut next)) = self.le_scan {
            let step = Self::ns(self.cfg.adv_interval).max(1);
            while next <= now {
                for p in self.cfg.le_peers.clone() {
                    if self.le_seen.contains(&p.addr) {
                        continue;
                    }
                    self.le_seen.push(p.addr);
                    if self.extended == Some(true) {
                        self.extended_reports(next, &p, active);
                        continue;
                    }
                    let mut r = vec![
                        0x02,
                        1,
                        if p.connectable { 0x00 } else { 0x03 },
                        p.addr_type,
                    ];
                    r.extend_from_slice(&p.addr.0);
                    r.push(p.data.len() as u8);
                    r.extend_from_slice(&p.data);
                    r.push(p.rssi as u8);
                    self.event(next, 0x3e, &r);
                    if active {
                        // A scan response with no data.
                        let mut s = vec![0x02, 1, 0x04, p.addr_type];
                        s.extend_from_slice(&p.addr.0);
                        s.push(0);
                        s.push(p.rssi as u8);
                        self.event(next, 0x3e, &s);
                    }
                }
                next += step;
            }
            self.le_scan = Some((active, next));
        }
    }

    fn extended_reports(&mut self, at: u64, p: &LePeer, active: bool) {
        let kind = if p.connectable { 0x13 } else { 0x10 };
        let mut all = vec![(kind, &p.data[..])];
        if active {
            all.push((if p.connectable { 0x1b } else { 0x1a }, &[]));
        }
        for (kind, data) in all {
            let mut r = vec![0x0d, 1, kind, 0, p.addr_type];
            r.extend_from_slice(&p.addr.0);
            // PHYs, set, power, RSSI, interval and direct address.
            r.extend_from_slice(&[1, 0, 0xff, 127, p.rssi as u8]);
            r.extend_from_slice(&[0; 9]);
            r.push(data.len() as u8);
            r.extend_from_slice(data);
            self.event(at, 0x3e, &r);
        }
    }

    /// Core 5.x Vol 4 Part E 3.1.1: the first legacy or extended
    /// advertising, scanning or connecting command decides which kind is
    /// allowed until the next reset.
    fn mixes(&mut self, op: Opcode) -> bool {
        let extended = match op.0 {
            0x2006..=0x200d => false,
            0x2035..=0x2045 => true,
            _ => return false,
        };
        *self.extended.get_or_insert(extended) != extended
    }

    /// One command packet from the host at `now_ns`.
    pub fn command(&mut self, pkt: &[u8], now_ns: u64) {
        self.command_packets.push(pkt.to_vec());
        let Some(h) = CommandHeader::parse(pkt) else {
            return;
        };
        let p = pkt.get(3..3 + usize::from(h.plen)).unwrap_or(&[]).to_vec();
        let op = h.opcode;
        self.commands.push(op);
        let at = now_ns + Self::ns(self.cfg.cmd_latency);
        if self.take_fault(|f| *f == Fault::DropResponse(op)).is_some() {
            return;
        }
        if let Some(Fault::Status(_, s)) =
            self.take_fault(|f| matches!(f, Fault::Status(o, _) if *o == op))
        {
            if is_status_command(op) {
                self.status(at, op, s);
            } else {
                self.complete(at, op, &[s]);
            }
            return;
        }
        if let Some(Fault::NcmdZeroFor(d)) = self.take_fault(|f| matches!(f, Fault::NcmdZeroFor(_)))
        {
            let saved = self.ncmd_stuck;
            self.ncmd_stuck = true;
            self.execute(op, &p, at);
            self.ncmd_stuck = saved;
            let back = at + Self::ns(d);
            let n = self.cfg.ncmd;
            self.event(back, EV_CMD_COMPLETE, &[n, 0, 0]);
            return;
        }
        self.execute(op, &p, at);
    }

    #[allow(clippy::too_many_lines, clippy::many_single_char_names)]
    fn execute(&mut self, op: Opcode, p: &[u8], at: u64) {
        let c = self.cfg.clone();
        let ok = |v: &[u8]| {
            let mut r = vec![0u8];
            r.extend_from_slice(v);
            r
        };
        let supported = |o: usize, m: u8| c.commands.is_some_and(|t| t[o] & m != 0);
        let rp: Vec<u8> = match op {
            _ if self.mixes(op) => vec![0x0c], // Command Disallowed
            Opcode::RESET => {
                self.resets += 1;
                self.event_mask = None;
                self.le_event_mask = None;
                self.extended = None;
                self.inquiry_until = None;
                self.le_scan = None;
                self.conns.clear();
                self.host_features = [0; 8];
                self.acl_in_flight = 0;
                // Drop whatever was scheduled before the reset.
                self.out.retain(|o| o.at > at);
                ok(&[])
            }
            Opcode::READ_LOCAL_VERSION => {
                let r = c.hci_rev.to_le_bytes();
                let m = c.manufacturer.to_le_bytes();
                let s = c.lmp_subver.to_le_bytes();
                ok(&[c.hci_ver, r[0], r[1], c.lmp_ver, m[0], m[1], s[0], s[1]])
            }
            Opcode::READ_LOCAL_FEATURES => ok(&c.features),
            Opcode::READ_LOCAL_EXT_FEATURES if c.features[7] & 0x80 != 0 => {
                let page = p.first().copied().unwrap_or(0);
                let f = match page {
                    0 => c.features,
                    1 => self.host_features,
                    2 => c.features2,
                    _ => [0; 8],
                };
                let mut v = vec![page, c.max_page];
                v.extend_from_slice(&f);
                ok(&v)
            }
            Opcode::READ_LOCAL_COMMANDS if c.commands.is_some() => {
                ok(&c.commands.unwrap_or([0; 64]))
            }
            Opcode::READ_BD_ADDR => ok(&c.bdaddr.0),
            Opcode::READ_BUFFER_SIZE => {
                let a = c.acl_mtu.to_le_bytes();
                let n = c.acl_pkts.to_le_bytes();
                let s = c.sco_pkts.to_le_bytes();
                ok(&[a[0], a[1], c.sco_mtu, n[0], n[1], s[0], s[1]])
            }
            Opcode::READ_CLASS_OF_DEV => ok(&c.dev_class),
            Opcode::READ_LOCAL_NAME => {
                let mut n = [0u8; 248];
                let b = c.name.as_bytes();
                n[..b.len().min(247)].copy_from_slice(&b[..b.len().min(247)]);
                ok(&n)
            }
            Opcode::READ_VOICE_SETTING if supported(9, 0x04) => ok(&[0x60, 0x00]),
            Opcode::READ_NUM_SUPPORTED_IAC => ok(&[1]),
            Opcode::READ_CURRENT_IAC_LAP => ok(&[1, 0x33, 0x8b, 0x9e]),
            Opcode::SET_EVENT_MASK if p.len() == 8 && c.hci_ver >= 2 => {
                self.event_mask = p.try_into().ok();
                ok(&[])
            }
            Opcode::READ_STORED_LINK_KEY if supported(6, 0x20) => ok(&[0x10, 0, 0, 0]),
            Opcode::DELETE_STORED_LINK_KEY if supported(6, 0x80) => ok(&[0, 0]),
            Opcode::WRITE_DEF_LINK_POLICY if supported(5, 0x10) => ok(&[]),
            Opcode::READ_PAGE_SCAN_ACTIVITY if supported(8, 0x01) => ok(&[0x00, 0x08, 0x12, 0x00]),
            Opcode::READ_PAGE_SCAN_TYPE if supported(13, 0x01) => ok(&[0]),
            Opcode::SET_EVENT_MASK_PAGE_2 if supported(22, 0x04) => ok(&[]),
            Opcode::READ_LOCAL_PAIRING_OPTS if supported(41, 0x08) => ok(&[0, 0x10]),
            Opcode::WRITE_CA_TIMEOUT
            | Opcode::WRITE_AUTH_ENABLE
            | Opcode::WRITE_EIR
            | Opcode::WRITE_SCAN_ENABLE
            | Opcode::WRITE_LOCAL_NAME => ok(&[]),
            Opcode::WRITE_INQUIRY_MODE => {
                self.inquiry_mode = p.first().copied().unwrap_or(0);
                ok(&[])
            }
            Opcode::WRITE_SSP_MODE if c.features[6] & 0x08 != 0 => {
                if p.first() == Some(&1) {
                    self.host_features[0] |= 0x01;
                }
                ok(&[])
            }
            Opcode::WRITE_SC_SUPPORT if c.features2[1] & 0x01 != 0 => {
                self.host_features[0] |= 0x08;
                ok(&[])
            }
            Opcode::READ_INQ_RSP_TX_POWER if c.features[7] & 0x02 != 0 => ok(&[0x04]),
            Opcode::WRITE_LE_HOST_SUPPORTED if c.features[4] & 0x40 != 0 => {
                if p.first() == Some(&1) {
                    self.host_features[0] |= 0x02;
                } else {
                    self.host_features[0] &= !0x02;
                }
                ok(&[])
            }
            // LE.
            Opcode::LE_SET_EVENT_MASK if self.le() => {
                self.le_event_mask = p.try_into().ok();
                ok(&[])
            }
            Opcode::LE_READ_BUFFER_SIZE if self.le() => {
                let m = c.le_mtu.to_le_bytes();
                ok(&[m[0], m[1], c.le_pkts])
            }
            Opcode::LE_READ_LOCAL_FEATURES if self.le() => ok(&c.le_features),
            Opcode::LE_READ_SUPPORTED_STATES if self.le() => ok(&c.le_states),
            Opcode::LE_READ_ADV_TX_POWER if supported(25, 0x40) => ok(&[0x00]),
            Opcode::LE_READ_ACCEPT_LIST_SIZE if supported(26, 0x40) => ok(&[0x10]),
            Opcode::LE_CLEAR_ACCEPT_LIST if supported(26, 0x80) => ok(&[]),
            Opcode::LE_READ_RESOLV_LIST_SIZE if supported(34, 0x40) => ok(&[0x08]),
            Opcode::LE_CLEAR_RESOLV_LIST if supported(34, 0x20) => ok(&[]),
            Opcode::LE_SET_RPA_TIMEOUT if supported(35, 0x04) => ok(&[]),
            Opcode::LE_SET_DEFAULT_PHY if supported(35, 0x20) => ok(&[]),
            Opcode::LE_READ_TRANSMIT_POWER if supported(38, 0x80) => ok(&[0xec, 0x0c]),
            Opcode::LE_READ_MAX_DATA_LEN if c.le_features[0] & 0x20 != 0 => {
                ok(&[0xfb, 0x00, 0x48, 0x08, 0xfb, 0x00, 0x48, 0x08])
            }
            Opcode::LE_READ_DEF_DATA_LEN if c.le_features[0] & 0x20 != 0 => {
                ok(&[0x1b, 0x00, 0x48, 0x01])
            }
            Opcode::LE_WRITE_DEF_DATA_LEN if c.le_features[0] & 0x20 != 0 => ok(&[]),
            Opcode::LE_READ_NUM_SUPPORTED_ADV_SETS if c.le_features[1] & 0x10 != 0 => ok(&[4]),
            Opcode::LE_SET_SCAN_PARAM if self.le() => ok(&[]),
            Opcode::LE_SET_EXT_SCAN_PARAMS if supported(37, 0x20) && p.len() == 8 => ok(&[]),
            Opcode::LE_SET_SCAN_ENABLE | Opcode::LE_SET_EXT_SCAN_ENABLE if self.le() => {
                if p.first() == Some(&1) {
                    self.le_seen.clear();
                    let gap = Self::ns(c.adv_interval);
                    self.le_scan = Some((self.last_scan_active(), at + gap));
                } else {
                    self.le_scan = None;
                }
                ok(&[])
            }
            // Commands answered by Command Status.
            Opcode::INQUIRY if self.bredr() => {
                self.status(at, op, 0);
                self.start_inquiry(p, at);
                return;
            }
            Opcode::INQUIRY_CANCEL if self.bredr() => {
                self.inquiry_until = None;
                // Results already scheduled stay; Inquiry Complete does not come.
                self.out
                    .retain(|o| !(o.kind == PacketType::Event && o.bytes[0] == 0x01));
                ok(&[])
            }
            Opcode::CREATE_CONN if self.bredr() && p.len() >= 13 => {
                self.status(at, op, 0);
                let addr = BdAddr::from_wire(p).unwrap_or(BdAddr::ANY);
                self.pending_conn = Some(addr);
                let when = at + Self::ns(c.page_time);
                let peer = c.peers.iter().find(|x| x.bdaddr == addr && x.connectable);
                let mut e = vec![];
                if peer.is_some() {
                    let h = self.alloc_handle();
                    self.conns.push(ModelConn {
                        handle: h,
                        peer: addr,
                        le: false,
                        acl_rx: Vec::new(),
                    });
                    e.push(0);
                    e.extend_from_slice(&h.to_le_bytes());
                } else {
                    e.extend_from_slice(&[0x04, 0, 0]); // Page Timeout
                }
                e.extend_from_slice(&addr.0);
                e.extend_from_slice(&[0x01, 0x00]);
                self.event(when, 0x03, &e);
                return;
            }
            Opcode::CREATE_CONN_CANCEL if self.bredr() => {
                let mut v = vec![if self.pending_conn.take().is_some() {
                    0
                } else {
                    0x02
                }];
                v.extend_from_slice(p.get(..6).unwrap_or(&[0; 6]));
                v
            }
            Opcode::DISCONNECT if p.len() >= 3 => {
                let h = u16::from_le_bytes([p[0], p[1]]);
                if let Some(i) = self.conns.iter().position(|x| x.handle == h) {
                    self.status(at, op, 0);
                    self.conns.remove(i);
                    let hb = h.to_le_bytes();
                    // Connection Terminated By Local Host.
                    self.event(at + Self::ns(c.cmd_latency), 0x05, &[0, hb[0], hb[1], 0x16]);
                } else {
                    self.status(at, op, 0x02);
                }
                return;
            }
            Opcode::LE_CREATE_CONN if self.le() && p.len() >= 25 => {
                self.status(at, op, 0);
                let addr = BdAddr([p[6], p[7], p[8], p[9], p[10], p[11]]);
                let kind = p[5];
                let peer = c
                    .le_peers
                    .iter()
                    .find(|x| x.addr == addr && x.addr_type == kind && x.connectable);
                if peer.is_some() {
                    let h = self.alloc_handle();
                    self.conns.push(ModelConn {
                        handle: h,
                        peer: addr,
                        le: true,
                        acl_rx: Vec::new(),
                    });
                    let ev = self.le_conn_complete(0, h, kind, addr);
                    self.event(at + Self::ns(c.page_time), 0x3e, &ev);
                } else {
                    self.pending_le_conn = Some((kind, addr));
                }
                return;
            }
            Opcode::LE_CREATE_CONN_CANCEL if self.le() => {
                if let Some((kind, addr)) = self.pending_le_conn.take() {
                    let ev = self.le_conn_complete(0x02, 0, kind, addr);
                    self.complete(at, op, &[0]);
                    self.event(at + 1, 0x3e, &ev);
                    return;
                }
                vec![0x0c] // Command Disallowed
            }
            _ => vec![0x01], // Unknown HCI Command
        };
        self.complete(at, op, &rp);
    }

    fn last_scan_active(&self) -> bool {
        let (op, at) = if self.extended == Some(true) {
            (Opcode::LE_SET_EXT_SCAN_PARAMS, 6)
        } else {
            (Opcode::LE_SET_SCAN_PARAM, 3)
        };
        self.command_packets
            .iter()
            .rev()
            .find(|p| p.get(..2) == Some(&op.0.to_le_bytes()[..]))
            .and_then(|p| p.get(at))
            .is_some_and(|&t| t == 1)
    }

    fn le_conn_complete(&self, status: u8, h: u16, kind: u8, addr: BdAddr) -> Vec<u8> {
        let enhanced = self.le_event_mask.is_some_and(|m| m[1] & 0x02 != 0);
        let hb = h.to_le_bytes();
        let mut e = vec![
            if enhanced { 0x0a } else { 0x01 },
            status,
            hb[0],
            hb[1],
            0x00,
            kind,
        ];
        e.extend_from_slice(&addr.0);
        if enhanced {
            e.extend_from_slice(&[0; 12]);
        }
        e.extend_from_slice(&[0x28, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00]);
        e
    }

    fn alloc_handle(&mut self) -> u16 {
        let h = self.next_handle;
        self.next_handle = if h >= 0x0eff { 1 } else { h + 1 };
        h
    }

    fn le(&self) -> bool {
        self.cfg.features[4] & 0x40 != 0
    }

    fn bredr(&self) -> bool {
        self.cfg.features[4] & 0x20 == 0
    }

    fn start_inquiry(&mut self, p: &[u8], at: u64) {
        let length = u64::from(p.get(3).copied().unwrap_or(1));
        let num_rsp = usize::from(p.get(4).copied().unwrap_or(0));
        let end = at + length * 1_280_000_000;
        self.inquiry_until = Some(end);
        let gap = Self::ns(self.cfg.inquiry_response_gap);
        let mut t = at + gap;
        let mut sent = 0;
        for peer in self.cfg.peers.clone() {
            if t >= end || (num_rsp != 0 && sent >= num_rsp) {
                break;
            }
            let (code, body) = match self.inquiry_mode {
                0 => {
                    let mut b = vec![1];
                    b.extend_from_slice(&peer.bdaddr.0);
                    b.extend_from_slice(&[0x01, 0x00, 0x00]);
                    b.extend_from_slice(&peer.dev_class);
                    b.extend_from_slice(&[0x34, 0x12]);
                    (0x02, b)
                }
                1 => {
                    let mut b = vec![1];
                    b.extend_from_slice(&peer.bdaddr.0);
                    b.extend_from_slice(&[0x01, 0x00]);
                    b.extend_from_slice(&peer.dev_class);
                    b.extend_from_slice(&[0x34, 0x12, peer.rssi as u8]);
                    (0x22, b)
                }
                _ => {
                    let mut b = vec![1];
                    b.extend_from_slice(&peer.bdaddr.0);
                    b.extend_from_slice(&[0x01, 0x00]);
                    b.extend_from_slice(&peer.dev_class);
                    b.extend_from_slice(&[0x34, 0x12, peer.rssi as u8]);
                    let mut eir = [0u8; 240];
                    eir[..6].copy_from_slice(&[0x05, 0x09, b'p', b'e', b'e', b'r']);
                    b.extend_from_slice(&eir);
                    (0x2f, b)
                }
            };
            self.event(t, code, &body);
            sent += 1;
            t += gap;
        }
        let done = if num_rsp != 0 && sent >= num_rsp {
            t
        } else {
            end
        };
        self.event(done, 0x01, &[0]);
    }

    /// One ACL packet from the host at `now_ns`.
    pub fn acl(&mut self, pkt: &[u8], now_ns: u64) {
        let Some(h) = AclHeader::parse(pkt) else {
            return;
        };
        let Some(c) = self.conns.iter_mut().find(|c| c.handle == h.handle) else {
            return;
        };
        let le = c.le;
        c.acl_rx.push(pkt[4..].to_vec());
        self.acl_in_flight += 1;
        self.acl_in_flight_max = self.acl_in_flight_max.max(self.acl_in_flight);
        let at = now_ns + Self::ns(self.cfg.nocp_latency);
        let hb = h.handle.to_le_bytes();
        self.event(at, 0x13, &[1, hb[0], hb[1], 1, 0]);
        if self.cfg.acl_echo {
            let mut b = pkt.to_vec();
            // Controller to host: a complete first fragment.
            let _ = le;
            b[1] = (b[1] & 0x0f) | 0x20;
            self.push(at, PacketType::Acl, b);
        }
    }

    /// The controller sends an ACL packet to the host at `at_ns`
    /// (a remote device talking).
    pub fn remote_acl(&mut self, handle: u16, payload: &[u8], at_ns: u64) {
        let mut b = Vec::with_capacity(4 + payload.len());
        let hf = (handle & 0x0fff) | (0x02 << 12);
        b.extend_from_slice(&hf.to_le_bytes());
        b.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        b.extend_from_slice(payload);
        self.push(at_ns, PacketType::Acl, b);
    }

    /// The remote end drops connection `handle` (reason 0x13).
    pub fn remote_disconnect(&mut self, handle: u16, at_ns: u64) {
        self.conns.retain(|c| c.handle != handle);
        let hb = handle.to_le_bytes();
        self.event(at_ns, 0x05, &[0, hb[0], hb[1], 0x13]);
    }
}

/// Commands a controller answers with Command Status.
fn is_status_command(op: Opcode) -> bool {
    matches!(
        op,
        Opcode::INQUIRY | Opcode::CREATE_CONN | Opcode::DISCONNECT | Opcode::LE_CREATE_CONN
    )
}
