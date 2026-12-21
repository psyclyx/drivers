//! Name service, lifecycle and flow-control messages.
use crate::{Address, Error, Kind, Result, Server, Service, word, write};
/// Size of a complete `struct qrtr_ctrl_pkt`.
pub const CONTROL_SIZE: usize = 20;
/// Checksum seed for DEL_PROC.
const MAGIC: u32 = 0xe111;
fn checksum(node: u32) -> u32 {
    let sum = Kind::DelProc as u32 + MAGIC + (node >> 16) + (node & 0xffff);
    let once = (sum >> 16) + (sum & 0xffff);
    !((once >> 16) + (once & 0xffff)) & 0xffff
}
/// Control message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command {
    /// Initial router handshake.
    Hello,
    /// Processor stopped.
    Bye,
    /// Service announced.
    NewServer(Server),
    /// Service withdrawn.
    DelServer(Server),
    /// Socket closed.
    DelClient(Address),
    /// Confirmation by the receiver at this address.
    ResumeTx(Address),
    /// Peer leaving.
    Exit,
    /// Peer keepalive.
    Ping,
    /// Subscribe to a local name service.
    NewLookup(Service),
    /// Unsubscribe.
    DelLookup(Service),
    /// Forwarded shutdown for another node.
    DelProc(u32),
}

impl Command {
    /// Corresponding header type.
    pub const fn kind(self) -> Kind {
        match self {
            Self::Hello => Kind::Hello,
            Self::Bye => Kind::Bye,
            Self::NewServer(_) => Kind::NewServer,
            Self::DelServer(_) => Kind::DelServer,
            Self::DelClient(_) => Kind::DelClient,
            Self::ResumeTx(_) => Kind::ResumeTx,
            Self::Exit => Kind::Exit,
            Self::Ping => Kind::Ping,
            Self::NewLookup(_) => Kind::NewLookup,
            Self::DelLookup(_) => Kind::DelLookup,
            Self::DelProc(_) => Kind::DelProc,
        }
    }
    /// Encode and clear unused words.
    pub fn bytes(self) -> [u8; CONTROL_SIZE] {
        let mut b = [0; CONTROL_SIZE];
        write(&mut b, 0, self.kind() as u32);
        match self {
            Self::NewServer(s) | Self::DelServer(s) => {
                write(&mut b, 4, s.service.id);
                write(&mut b, 8, s.service.instance);
                write(&mut b, 12, s.address.node);
                write(&mut b, 16, s.address.port);
            }
            Self::DelClient(a) | Self::ResumeTx(a) => {
                write(&mut b, 4, a.node);
                write(&mut b, 8, a.port);
            }
            Self::NewLookup(s) | Self::DelLookup(s) => {
                write(&mut b, 4, s.id);
                write(&mut b, 8, s.instance);
            }
            Self::DelProc(n) => {
                write(&mut b, 4, checksum(n));
                write(&mut b, 8, n);
            }
            Self::Hello | Self::Bye | Self::Exit | Self::Ping => {}
        }
        b
    }
    /// Check the command against its outer header and decode only the
    /// meaningful words. Older peers may omit trailing reserved words.
    pub fn parse(kind: Kind, b: &[u8]) -> Result<Self> {
        if b.len() < 4 {
            return Err(Error::Short);
        }
        if b.len() & 3 != 0 || b.len() > CONTROL_SIZE {
            return Err(Error::Length);
        }
        if word(b, 0) != kind as u32 {
            return Err(Error::Command);
        }
        match kind {
            Kind::Hello => return Ok(Self::Hello),
            Kind::Bye => return Ok(Self::Bye),
            Kind::Exit => return Ok(Self::Exit),
            Kind::Ping => return Ok(Self::Ping),
            Kind::Data => return Err(Error::Command),
            _ => {}
        }
        if b.len() < 12 {
            return Err(Error::Short);
        }
        let [a, c] = [word(b, 4), word(b, 8)];
        let service = Service { id: a, instance: c };
        Ok(match kind {
            Kind::DelClient => Self::DelClient(Address::new(a, c)),
            Kind::ResumeTx => Self::ResumeTx(Address::new(a, c)),
            Kind::DelProc => {
                if checksum(c) != a {
                    return Err(Error::Checksum);
                }
                Self::DelProc(c)
            }
            Kind::NewLookup => Self::NewLookup(service),
            Kind::DelLookup => Self::DelLookup(service),
            Kind::NewServer | Kind::DelServer => {
                if b.len() < CONTROL_SIZE {
                    return Err(Error::Short);
                }
                let s = Server {
                    service,
                    address: Address::new(word(b, 12), word(b, 16)),
                };
                if kind == Kind::NewServer {
                    Self::NewServer(s)
                } else {
                    Self::DelServer(s)
                }
            }
            _ => return Err(Error::Command),
        })
    }
}
