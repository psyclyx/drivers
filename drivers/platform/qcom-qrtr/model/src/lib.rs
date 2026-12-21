//! A remote router with a directory, capture queue and flow control.
#![forbid(unsafe_code)]
pub mod fixture;
use ipc::Packet;
use qrtr::{Address, Command, Frame, Header, Kind, Server, Service, Version};
use std::collections::VecDeque;
/// Peer of one link. `control` and `post` inject unsolicited packets.
pub struct Model {
    /// Local node as seen by the host.
    pub local: u32,
    /// Remote identity.
    pub node: u32,
    /// Wire format used to send to the host.
    pub version: Version,
    /// Advertise these services upon HELLO.
    pub directory: Vec<Server>,
    /// Host-originated packets in order.
    pub received: Vec<Vec<u8>>,
    /// Frames awaiting host receive.
    pub outgoing: VecDeque<Vec<u8>>,
    /// Automatic HELLO response.
    pub respond: bool,
    /// Automatic receive confirmations.
    pub resume: bool,
    /// Automatic payload loopback.
    pub echo: bool,
    /// Withhold transmit capacity.
    pub blocked: bool,
    /// Inject a transport error on either operation.
    pub fault: Option<hw::Kind>,
}
impl Model {
    /// Empty name service on a v1 peer.
    pub fn new(local: u32, node: u32) -> Self {
        Self {
            local,
            node,
            version: Version::V1,
            directory: vec![],
            received: vec![],
            outgoing: VecDeque::new(),
            respond: true,
            resume: true,
            echo: false,
            blocked: false,
            fault: None,
        }
    }
    /// Stage a server for discovery.
    pub fn register(&mut self, service: Service, port: u32) -> Server {
        let s = Server {
            service,
            address: Address::new(self.node, port),
        };
        self.directory.push(s);
        s
    }
    /// Post one datagram with any source and destination.
    pub fn post(&mut self, mut hdr: Header, b: &[u8]) {
        hdr.version = self.version;
        let mut data = vec![0; b.len() + 36];
        let n = hdr.encode(&mut data, b).unwrap();
        data.truncate(n);
        self.outgoing.push_back(data);
    }
    /// Post a name service message from the peer.
    pub fn control(&mut self, cmd: Command) {
        self.post(
            Header::new(
                cmd.kind(),
                Address::control(self.node),
                Address::control(self.local),
            ),
            &cmd.bytes(),
        );
    }
    /// Data from a remote peer.
    pub fn data(&mut self, from: Address, local: u32, confirm: bool, b: &[u8]) {
        let mut hdr = Header::new(Kind::Data, from, Address::new(self.local, local));
        hdr.confirm = confirm;
        self.post(hdr, b);
    }
    /// Respond to a host request without reading driver state.
    fn process(&mut self, h: Header, b: &[u8]) {
        if h.kind == Kind::Hello && self.respond {
            self.control(Command::Hello);
            for s in self.directory.clone() {
                self.control(Command::NewServer(s));
            }
        }
        if h.kind == Kind::Data {
            if h.confirm && self.resume {
                self.post(
                    Header::new(Kind::ResumeTx, h.destination, h.source),
                    &Command::ResumeTx(h.destination).bytes(),
                );
            }
            if self.echo {
                self.post(Header::new(Kind::Data, h.destination, h.source), b);
            }
        }
    }
    /// Decode one host control packet.
    pub fn received_control(&self, index: usize) -> Command {
        let f = Frame::parse(&self.received[index]).unwrap();
        Command::parse(f.header.kind, f.payload).unwrap()
    }
}
impl Packet for Model {
    type Error = hw::Kind;
    fn try_send(&mut self, b: &[u8]) -> Result<bool, hw::Kind> {
        if let Some(k) = self.fault {
            return Err(k);
        }
        if self.blocked {
            return Ok(false);
        }
        let frame = Frame::parse(b).map_err(|_| hw::Kind::Invalid)?;
        self.received.push(b.to_vec());
        self.process(frame.header, frame.payload);
        Ok(true)
    }
    fn try_recv(&mut self, b: &mut [u8]) -> Result<Option<usize>, hw::Kind> {
        if let Some(k) = self.fault {
            return Err(k);
        }
        let Some(data) = self.outgoing.front() else {
            return Ok(None);
        };
        let n = data.len();
        b.get_mut(..n)
            .ok_or(hw::Kind::Invalid)?
            .copy_from_slice(data);
        self.outgoing.pop_front();
        Ok(Some(n))
    }
}
