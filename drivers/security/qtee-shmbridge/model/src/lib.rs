//! Independent firmware side of QTEE shared-memory registration.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{BusAddr, Hal, Kind};
use scm::{
    Command, Reply, Request, Scm,
    bridge::Access,
    memory::{READ, Region, WRITE},
    service::{BRIDGE_CREATE, BRIDGE_DELETE, BRIDGE_ENABLE},
};
use sim::Bus;
/// Registration as decoded from the four SCM words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Record {
    /// Physical range.
    pub region: Region,
    /// Non-secure VM list in API order.
    pub access: Vec<Access>,
    /// Secure-world permissions.
    pub secure: u8,
    /// Hypervisor self-owner.
    pub hypervisor: bool,
    /// Issued handle.
    pub handle: u64,
}
impl Record {
    fn decode(r: &Request, handle: u64) -> Self {
        assert_eq!(r.arginfo(), 4);
        let [physical, intermediate, size, mut ids, ..] = *r.words();
        let region = Region {
            base: physical & !0xfff,
            size: size & !0xfff,
        };
        assert!(region.size > 0 && region.base.checked_add(region.size).is_some());
        assert_eq!(intermediate & !7, region.base);
        let secure = (intermediate & 7) as u8;
        assert_ne!(secure, 0);
        let count = (size >> 9) & 7;
        let hypervisor = (size & 0x1ff) == 26;
        assert!(count <= 4 && (count != 0 || hypervisor));
        assert!(hypervisor || size.is_multiple_of(512));
        let mut perms = physical & 0xfff;
        let mut access = Vec::new();
        for _ in 0..count {
            let a = Access {
                vmid: ids as u16,
                permissions: (perms & 7) as u8,
            };
            assert_ne!(a.permissions, 0);
            assert!(access.iter().all(|b: &Access| b.vmid != a.vmid));
            access.push(a);
            ids >>= 16;
            perms >>= 3;
        }
        assert_eq!((ids, perms), (0, 0));
        access.reverse();
        Self {
            region,
            access,
            secure,
            hypervisor,
            handle,
        }
    }
}
/// One-shot fault at a selected service call.
#[derive(Debug, Clone, Copy)]
pub enum Failure {
    /// Reject before changing any registrations.
    Status(u64),
    /// Transport error before accepting a command.
    Rejected(Kind),
    /// Apply the command, then lose its result.
    Lost(Kind),
}
/// Firmware endpoint. Handles may be reused after a successful delete.
pub struct Model {
    /// Global enable state.
    pub enabled: bool,
    /// Next firmware handle.
    pub next: u64,
    /// All active registrations.
    pub records: Vec<Record>,
    /// Recognized commands in order.
    pub calls: Vec<Request>,
    /// Last accepted result, including a lost reply.
    pub last: Option<Reply>,
    /// Simulate a transport wait before accepting the next call.
    pub delay: Duration,
    failure: Option<(Command, Failure)>,
}
impl Default for Model {
    fn default() -> Self {
        Self {
            enabled: false,
            next: 1 << 36,
            records: Vec::new(),
            calls: Vec::new(),
            last: None,
            delay: Duration::ZERO,
            failure: None,
        }
    }
}
impl Model {
    /// Fail the next matching call through the [`Scm`] interface.
    pub fn fail(&mut self, cmd: Command, failure: Failure) {
        self.failure = Some((cmd, failure));
    }
    /// Check that an entire access fits within one authorized registration.
    pub fn permits(&self, region: Region, bits: u8) -> bool {
        region.end().is_some_and(|end| {
            self.records.iter().any(|r| {
                bits != 0
                    && r.secure & bits == bits
                    && r.region.base <= region.base
                    && end <= r.region.end().unwrap()
            })
        })
    }
    /// Simulate a secure read of a registered range.
    pub fn read(&self, bus: &Bus, addr: BusAddr, data: &mut [u8]) {
        assert!(self.permits(
            Region {
                base: addr.0,
                size: data.len() as u64
            },
            READ
        ));
        bus.read(addr, data);
    }
    /// Simulate a secure write to a registered range.
    pub fn write(&self, bus: &mut Bus, addr: BusAddr, data: &[u8]) {
        assert!(self.permits(
            Region {
                base: addr.0,
                size: data.len() as u64
            },
            WRITE
        ));
        bus.write(addr, data);
    }
    /// Execute a decoded request from the monitor model. Return `None`
    /// for commands belonging to a different service.
    pub fn reply(&mut self, r: &Request) -> Option<Reply> {
        self.last = None;
        let reply = match r.command {
            BRIDGE_ENABLE => {
                assert_eq!(r.arginfo(), 0);
                self.enabled = true;
                Reply::default()
            }
            BRIDGE_CREATE => {
                assert!(self.enabled);
                let rec = Record::decode(r, self.next);
                assert!(
                    !self
                        .records
                        .iter()
                        .any(|prev| prev.region.intersects(rec.region))
                );
                self.records.push(rec);
                let handle = self.next;
                self.next = self.next.wrapping_add(1);
                Reply([0, handle, 0])
            }
            BRIDGE_DELETE => {
                assert_eq!(r.arginfo(), 1);
                let i = self
                    .records
                    .iter()
                    .position(|m| m.handle == r.words()[0])
                    .expect("unknown handle");
                self.records.remove(i);
                // The MP interface does not define service words on delete.
                Reply([u64::MAX; 3])
            }
            _ => return None,
        };
        self.calls.push(*r);
        self.last = Some(reply);
        Some(reply)
    }
}
impl Scm for Model {
    type Error = Kind;
    async fn call<H: Hal + ?Sized>(&mut self, h: &H, r: &Request) -> Result<Reply, Kind> {
        let delay = core::mem::take(&mut self.delay);
        if !delay.is_zero() {
            hw::wait::delay(h, delay).await;
        }
        let failure = self
            .failure
            .take_if(|(cmd, _)| *cmd == r.command)
            .map(|(_, f)| f);
        self.last = None;
        match failure {
            Some(Failure::Status(n)) => {
                assert_ne!(r.command, BRIDGE_DELETE);
                assert_ne!(n, 0);
                self.calls.push(*r);
                Ok(Reply([n, 0, 0]))
            }
            Some(Failure::Rejected(k)) => Err(k),
            _ => {
                let reply = self.reply(r).expect("unexpected service");
                if let Some(Failure::Lost(k)) = failure {
                    Err(k)
                } else {
                    Ok(reply)
                }
            }
        }
    }
}
