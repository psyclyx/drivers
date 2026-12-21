//! Synthetic GTO SPI peer. Queue only artificial APDU responses. The
//! model retains complete application commands for transport assertions.
//! Processes host blocks on rising CS, independent of read segmentation.
use iso7816::t1::{Address, Block, Checksum};
use spi_model::Target;
use std::collections::VecDeque;

/// Single outgoing card block perturbations. Each consumes one scripted
/// entry, including on retransmission.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Output {
    /// Deliver unchanged.
    Good,
    /// Lose this block.
    Lost,
    /// Damage the checksum.
    Corrupt,
    /// Return the previous card block.
    Duplicate,
    /// Substitute a crafted response, with a correct length and trailer.
    Substitute(u8, Vec<u8>),
    /// Insert idle clocks before the NAD.
    Delay(usize),
}

/// Interventions in processing the next host I-block. A wait or size
/// change may be followed by another before data or acknowledgment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// Request WTX.
    Wait(u8),
    /// Request a new card field size.
    Size(u8),
    /// Return R(EDC error) before accepting data.
    Reject,
    /// Request resynchronization without accepting data.
    Resync,
    /// Terminate the exchange.
    Abort,
    /// Explicitly acknowledge a final I-block before responding.
    Acknowledge,
}

/// T=1 protocol state at the other end of SPI.
pub struct Peer {
    address: Address,
    checksum: Checksum,
    initial: u8,
    ifsc: u8,
    ifsd: u8,
    expecting: bool,
    sequence: bool,
    chained: bool,
    input: Vec<u8>,
    pending: VecDeque<u8>,
    last: Vec<u8>,
    command: Vec<u8>,
    response: VecDeque<u8>,
    replies: VecDeque<Vec<u8>>,
    output: VecDeque<Output>,
    requests: VecDeque<Request>,
    /// Complete, accepted synthetic APDUs in arrival order.
    pub commands: Vec<Vec<u8>>,
    /// Host PCBs, in order, excluding damaged messages.
    pub controls: Vec<u8>,
    /// Host replies to waiting-time requests.
    pub waits: Vec<u8>,
    /// Invalid host blocks, sizes or sequences.
    pub invalid: usize,
}

impl Default for Peer {
    fn default() -> Self {
        Self::new(Address::GTO, Checksum::Lrc, 32)
    }
}
impl Peer {
    /// Set the host NAD, trailer and ATR field limit.
    pub fn new(address: Address, checksum: Checksum, ifsc: u8) -> Self {
        assert!((1..=254).contains(&ifsc));
        Self {
            address,
            checksum,
            initial: ifsc,
            ifsc,
            ifsd: 32,
            expecting: false,
            sequence: false,
            chained: false,
            input: vec![],
            pending: VecDeque::new(),
            last: vec![],
            command: vec![],
            response: VecDeque::new(),
            replies: VecDeque::new(),
            output: VecDeque::new(),
            requests: VecDeque::new(),
            commands: vec![],
            controls: vec![],
            waits: vec![],
            invalid: 0,
        }
    }
    /// Queue one APDU including the two status bytes. A missing
    /// application response leaves the card silent.
    pub fn reply(&mut self, bytes: &[u8]) {
        self.replies.push_back(bytes.to_vec());
    }
    /// Schedule a card-initiated exchange.
    pub fn request(&mut self, request: Request) {
        self.requests.push_back(request);
    }
    /// Perturb a subsequent card transmission.
    pub fn inject(&mut self, output: Output) {
        self.output.push_back(output);
    }
    fn frame(&self, pcb: u8, bytes: &[u8]) -> Vec<u8> {
        let mut block = vec![self.address.bits().rotate_left(4), pcb, bytes.len() as u8];
        block.extend(bytes);
        match self.checksum {
            Checksum::Lrc => block.push(block.iter().fold(0, |a, b| a ^ b)),
            Checksum::Crc => {
                let mut crc = 0xffffu16;
                for b in &block {
                    crc ^= u16::from(*b);
                    for _ in 0..8 {
                        crc = if crc & 1 != 0 {
                            crc >> 1 ^ 0x8408
                        } else {
                            crc >> 1
                        };
                    }
                }
                block.extend(crc.to_be_bytes());
            }
        }
        block
    }
    fn output(&mut self, mut block: Vec<u8>) {
        self.pending.clear();
        let old = core::mem::replace(&mut self.last, block.clone());
        match self.output.pop_front().unwrap_or(Output::Good) {
            Output::Good => {}
            Output::Lost => return,
            Output::Corrupt => {
                if let Some(byte) = block.last_mut() {
                    *byte ^= 1;
                }
            }
            Output::Duplicate => block = old,
            Output::Substitute(pcb, info) => block = self.frame(pcb, &info),
            Output::Delay(n) => self.pending.resize(n, 0xff),
        }
        self.pending.extend(block);
    }
    fn send(&mut self, pcb: u8, bytes: &[u8]) {
        self.output(self.frame(pcb, bytes));
    }
    fn respond(&mut self) {
        let count = self.response.len().min(usize::from(self.ifsd));
        if count == 0 {
            self.last.clear();
            return;
        }
        let bytes: Vec<_> = self.response.drain(..count).collect();
        let pcb = (u8::from(self.sequence) << 6) | (u8::from(!self.response.is_empty()) << 5);
        self.sequence = !self.sequence;
        self.send(pcb, &bytes);
    }
    fn ack(&mut self, code: u8) {
        self.send(0x80 | (u8::from(self.expecting) << 4) | code, &[]);
    }
    fn process(&mut self) {
        match self.requests.front().copied() {
            Some(Request::Wait(value)) => {
                self.requests.pop_front();
                self.send(0xc3, &[value]);
                return;
            }
            Some(Request::Size(n)) => {
                self.requests.pop_front();
                self.ifsc = n;
                self.send(0xc1, &[n]);
                return;
            }
            Some(Request::Abort) => {
                self.requests.pop_front();
                self.send(0xc2, &[]);
                return;
            }
            _ => {}
        }
        if self.chained {
            self.ack(0);
            return;
        }
        self.commands.push(core::mem::take(&mut self.command));
        self.response = self.replies.pop_front().unwrap_or_default().into();
        if self.requests.front() == Some(&Request::Acknowledge) {
            self.requests.pop_front();
            self.ack(0);
        } else {
            self.respond();
        }
    }
    fn accept(&mut self, pcb: u8, data: &[u8]) {
        if (pcb & 0x40 != 0) != self.expecting || data.len() > usize::from(self.ifsc) {
            self.invalid += 1;
            self.ack(2);
            return;
        }
        if matches!(
            self.requests.front(),
            Some(Request::Reject | Request::Resync)
        ) {
            let request = self.requests.pop_front();
            self.ack(if request == Some(Request::Reject) {
                1
            } else {
                3
            });
        } else {
            self.expecting = !self.expecting;
            self.chained = pcb & 0x20 != 0;
            self.command.extend(data);
            self.process();
        }
    }
    fn handle(&mut self, data: &[u8]) {
        let Ok(b) = Block::parse(data, self.checksum) else {
            self.invalid += 1;
            return;
        };
        if b.address != self.address {
            self.invalid += 1;
            return;
        }
        let pcb = data[1];
        self.controls.push(pcb);
        match pcb {
            0x00 | 0x20 | 0x40 | 0x60 => self.accept(pcb, b.info),
            0x80..=0x81 | 0x90..=0x91 => {
                if !self.response.is_empty() && pcb & 1 == 0 && (pcb & 0x10 != 0) == self.sequence {
                    self.respond();
                } else if !self.last.is_empty() {
                    self.output(self.last.clone());
                }
            }
            0xc0 | 0xc5 => {
                self.expecting = false;
                self.sequence = false;
                self.command.clear();
                self.response.clear();
                if pcb == 0xc0 {
                    self.send(0xe0, &[]);
                } else {
                    self.ifsc = self.initial;
                    self.ifsd = 32;
                    self.send(0xe5, &[0x80, 0x81, 0x11, self.ifsc, 0x10 ^ self.ifsc]);
                }
            }
            0xc1 => {
                self.ifsd = b.info[0];
                self.send(0xe1, b.info);
            }
            0xe3 => {
                self.waits.push(b.info[0]);
                self.process();
            }
            0xe1 if b.info == [self.ifsc] => self.process(),
            0xe2 => {
                self.command.clear();
                self.response.clear();
            }
            _ => self.invalid += 1,
        }
    }
}
impl Target for Peer {
    fn select(&mut self) {
        self.input.clear();
    }
    fn exchange(&mut self, b: u8) -> u8 {
        if self.input.is_empty() && b == 0 {
            return self.pending.pop_front().unwrap_or(0xff);
        }
        self.input.push(b);
        0xff
    }
    fn deselect(&mut self) {
        if !self.input.is_empty() {
            let input = core::mem::take(&mut self.input);
            self.handle(&input);
        }
    }
}
