//! Stateful USB control peer with finite delays, command validation,
//! response corruption, stale messages and deterministic removal.
#![forbid(unsafe_code)]
use aoc_command::{Kind, Packet};
use aoc_usb::{Device, Ring};
use hw::BusAddr;
use sim::Presence;
use std::collections::VecDeque;

/// Delays measured in failed poll attempts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ModelConfig {
    /// Initial transmit attempts returning back pressure.
    pub tx_full: u32,
    /// Receive attempts before each reply is ready.
    pub latency: u32,
    /// Remove the service before this zero-based queue operation.
    pub remove_at: Option<usize>,
}

/// Alter one accepted request at a chosen index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Apply command but withhold response.
    Silence,
    /// Reject command without execution.
    Reject(i16),
    /// Drop last payload byte.
    Truncate,
    /// Return a shorter, self-consistent packet.
    WrongSize,
    /// Report a length exceeding the supplied receive buffer.
    Oversize,
    /// Deliver another command's response first.
    LateReply,
}

/// Peer for one host.
pub struct Model {
    config: ModelConfig,
    presence: Presence,
    ops: usize,
    sent: Vec<Vec<u8>>,
    faults: Vec<(usize, Fault)>,
    incoming: VecDeque<Vec<u8>>,
    full: u32,
    latency: u32,
    oversize: bool,
    /// Host has connected.
    pub host: bool,
    /// End of setup received.
    pub configured: bool,
    /// Optional address supplied by the host.
    pub dcbaa: Option<BusAddr>,
    /// Reported audio devices.
    pub devices: Vec<Device>,
    /// Latest rings for capture and playback.
    pub rings: [Option<Ring>; 2],
    /// Audio enabled.
    pub offloading: bool,
}

fn word(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}
fn dword(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}

impl Model {
    /// Empty and disconnected.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            presence: Presence::new(0),
            ops: 0,
            sent: Vec::new(),
            faults: Vec::new(),
            incoming: VecDeque::new(),
            full: config.tx_full,
            latency: 0,
            oversize: false,
            host: false,
            configured: false,
            dcbaa: None,
            devices: Vec::new(),
            rings: [None; 2],
            offloading: false,
        }
    }
    /// Original settings.
    #[must_use]
    pub fn config(&self) -> ModelConfig {
        self.config
    }
    /// Total send and receive attempts.
    #[must_use]
    pub fn operations(&self) -> usize {
        self.ops
    }
    /// Accepted frames in service order.
    #[must_use]
    pub fn requests(&self) -> &[Vec<u8>] {
        &self.sent
    }
    /// Permanently disconnect.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject on the zero-based request index.
    pub fn inject(&mut self, request: usize, fault: Fault) {
        self.faults.push((request, fault));
    }
    /// Queue an unsolicited response ahead of any real reply.
    pub fn stale(&mut self, bytes: &[u8]) {
        self.incoming.push_back(bytes.to_vec());
    }

    fn access(&mut self) -> Result<(), hw::Kind> {
        if self.config.remove_at == Some(self.ops) {
            self.vanish();
        }
        self.ops += 1;
        if self.presence.is_present() {
            Ok(())
        } else {
            Err(hw::Kind::Gone)
        }
    }
    fn connection(&mut self, b: &[u8]) -> bool {
        let (bus, number, slot, state) = (word(b, 0), word(b, 2), word(b, 4), dword(b, 6));
        if state > 1 {
            return false;
        }
        if bus == 0 && number == 0 && slot == 0 {
            if state == 0 {
                self.devices.clear();
                self.rings = [None; 2];
                self.dcbaa = None;
                self.configured = false;
                self.offloading = false;
            }
            self.host = state != 0;
            return true;
        }
        if !self.configured
            || bus == 0
            || !(1..=127).contains(&number)
            || !(1..=255).contains(&slot)
        {
            return false;
        }
        let device = Device {
            bus,
            number: number as u8,
            slot: slot as u8,
        };
        if state == 1 {
            if self.devices.iter().any(|d| d.slot == device.slot) {
                return false;
            }
            self.devices.push(device);
        } else if let Some(i) = self.devices.iter().position(|d| *d == device) {
            self.devices.remove(i);
        } else {
            return false;
        }
        true
    }
    fn ring(&mut self, b: &[u8]) -> bool {
        let dir = word(b, 2);
        let segments = dword(b, 8);
        let addr = dword(b, 12);
        let mps = dword(b, 16);
        let cycle = dword(b, 28);
        let free = dword(b, 32);
        if self.devices.is_empty()
            || word(b, 0) != 0
            || dir > 1
            || dword(b, 4) != 1
            || addr == 0
            || addr & 63 != 0
            || u64::from(addr) + u64::from(segments) * 4096 > 1u64 << 32
            || !(1..=1024).contains(&mps)
            || b[20..28] != [0; 8]
            || cycle > 1
            || u64::from(free) + 1 != u64::from(segments) * 255
        {
            return false;
        }
        self.rings[usize::from(dir)] = Some(Ring {
            first: BusAddr(u64::from(addr)),
            segments,
            per_segment: 256,
            max_packet: mps as u16,
            cycle: cycle != 0,
            free,
        });
        true
    }
    fn execute(&mut self, id: u16, b: &[u8]) -> bool {
        match (id, b.len()) {
            (275, 10) => return self.connection(b),
            (272, 8) if self.host && !self.configured => {
                let addr = u64::from_le_bytes(b.try_into().unwrap());
                if addr == 0 || addr & 63 != 0 {
                    return false;
                }
                self.dcbaa = Some(BusAddr(addr));
            }
            (235, 2063) if self.host => {
                if !b
                    .iter()
                    .enumerate()
                    .all(|(i, &v)| v == if i == 4 { 2 } else { 0 })
                {
                    return false;
                }
                self.configured = true;
            }
            (273, 36) if self.configured => return self.ring(b),
            (280, 1) if self.configured && b[0] <= 1 => self.offloading = b[0] != 0,
            _ => return false,
        }
        true
    }
}
impl ipc::Packet for Model {
    type Error = hw::Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, hw::Kind> {
        self.access()?;
        if self.full != 0 {
            self.full -= 1;
            return Ok(false);
        }
        let packet = Packet::parse(bytes).map_err(|_| hw::Kind::Invalid)?;
        if packet.header.kind != Kind::Command || packet.header.reply != 0 {
            return Err(hw::Kind::Invalid);
        }
        let fault = self
            .faults
            .iter()
            .find(|(i, _)| *i == self.sent.len())
            .map(|(_, f)| *f);
        self.sent.push(bytes.to_vec());
        let status = if let Some(Fault::Reject(status)) = fault {
            status
        } else if self.execute(packet.header.id, packet.payload) {
            0i16
        } else {
            -22
        };
        let mut response = bytes.to_vec();
        response[6..8].copy_from_slice(&status.to_le_bytes());
        match fault {
            Some(Fault::Silence) => return Ok(true),
            Some(Fault::LateReply) => {
                let mut other = response.clone();
                other[1] = other[1].wrapping_sub(1);
                self.incoming.push_back(other);
            }
            Some(Fault::Truncate) => response.truncate(response.len() - 1),
            Some(Fault::WrongSize) => {
                response.truncate(8);
                response[2..4].copy_from_slice(&8_u16.to_le_bytes());
            }
            Some(Fault::Oversize) => self.oversize = true,
            _ => {}
        }
        self.latency = self.config.latency;
        self.incoming.push_back(response);
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, hw::Kind> {
        self.access()?;
        if self.latency != 0 {
            self.latency -= 1;
            return Ok(None);
        }
        if self.oversize {
            self.oversize = false;
            return Ok(Some(bytes.len() + 1));
        }
        let Some(next) = self.incoming.front() else {
            return Ok(None);
        };
        let n = next.len();
        bytes
            .get_mut(..n)
            .ok_or(hw::Kind::Invalid)?
            .copy_from_slice(next);
        self.incoming.pop_front();
        Ok(Some(n))
    }
}
