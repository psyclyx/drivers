//! Independent SCM selector and DMA decoder.
use crate::{Active, Answer, Area, Command, Firmware};
use hw::BusAddr;
use scm::Request;
use sim::Bus;
fn value(word: u64) -> u32 {
    u32::try_from(word).unwrap()
}
fn area(words: &[u64]) -> Area {
    assert!(words[0] != 0 && words[0].is_multiple_of(64));
    assert_ne!(words[1], 0);
    Area {
        base: BusAddr(words[0]),
        bytes: value(words[1]),
    }
}
fn empty(bus: &Bus, a: Area) {
    assert!(a.read(bus).iter().all(|&b| b == 0));
}
fn table(bus: &Bus, words: &[u64]) -> BusAddr {
    let t = area(words);
    assert_eq!(t.bytes, 32);
    empty(bus, t);
    t.base
}
impl Firmware {
    pub(super) fn decode(&mut self, bus: &Bus, r: &Request) -> Active {
        let a = r.words();
        let info = r.arginfo();
        let cmd = r.command.id();
        if self.waiting.is_some() {
            assert!(matches!(cmd, 0x3200_0203..=0x3200_0205 | 0x3200_0207));
        }
        match cmd {
            0x3200_0101 => {
                assert_eq!(info, 3);
                assert!(a[0] != 0 && a[0] < a[1] && a[2] != 0);
                Active::Authenticate(value(a[0]), value(a[1]), a[2])
            }
            0x3200_0102 => {
                assert_eq!(info, 1);
                Active::Shutdown(value(a[0]))
            }
            0x3200_0103 => {
                assert_eq!(info, 0x22);
                let n = usize::try_from(a[1]).unwrap();
                assert!((1..64).contains(&n));
                let mut name = [0; 64];
                bus.read(BusAddr(a[0]), &mut name);
                assert!(!name[..n].contains(&0));
                assert!(name[n..].iter().all(|&v| v == 0));
                self.lookups.push(name[..n].to_vec());
                Active::Lookup(name[..n].to_vec())
            }
            0x3200_0201 | 0x3200_0206 => {
                if cmd == 0x3200_0206 {
                    assert!(self.sessions);
                }
                assert_eq!(info, 0x83);
                let a1 = area(&a[1..]);
                empty(bus, a1);
                Active::Register(value(a[0]), a1)
            }
            0x3200_0202 => {
                assert_eq!(info, 1);
                Active::Deregister(value(a[0]))
            }
            0x3200_0203 | 0x3200_0205 => {
                let (l, active) = self.waiting.take().unwrap();
                assert!(!l.blocked);
                assert_eq!(value(a[0]), l.id);
                assert!(matches!(a[1], 0 | 0xffff_ffff));
                let grant = if cmd == 0x3200_0205 {
                    assert_eq!(info, 0x204);
                    Some(table(bus, &a[2..]))
                } else {
                    assert_eq!(info, 2);
                    None
                };
                let svc = self.listeners.get(&l.id);
                assert_eq!(
                    grant.is_some(),
                    self.features.allowlist >= 0x0040_0000 && svc.is_some()
                );
                let bytes = if a[1] == 0 {
                    Some(svc.unwrap().read(bus))
                } else {
                    if let Some(region) = svc {
                        empty(bus, *region);
                    }
                    None
                };
                self.answers.push(Answer {
                    id: l.id,
                    bytes,
                    table: grant,
                });
                active
            }
            0x3200_0204 | 0x3200_0207 => {
                assert_eq!(info, 1);
                let (l, active) = self.waiting.take().unwrap();
                assert!(l.blocked);
                let id = if cmd == 0x3200_0207 {
                    assert!(self.sessions);
                    l.context
                } else {
                    match active {
                        Active::Send(index, ..) => self.commands[index].id,
                        Active::Shutdown(id) => id,
                        _ => panic!("application context unavailable"),
                    }
                };
                assert_eq!(value(a[0]), id);
                active
            }
            0x3000_0001 | 0x3000_0006 => {
                let id = value(a[0]);
                assert!(self.apps.values().any(|&v| v == id));
                let send = area(&a[1..]);
                let out = area(&a[3..]);
                assert_eq!(a[3], a[1] + a[2].next_multiple_of(64));
                empty(bus, out);
                let grant = if cmd == 0x3000_0006 {
                    assert_eq!(info, 0x8887);
                    let t = table(bus, &a[5..]);
                    assert!(t.0 >= a[3] + a[4]);
                    Some(t)
                } else {
                    assert_eq!(info, 0x885);
                    None
                };
                assert_eq!(grant.is_some(), self.features.allowlist >= 0x0040_0000);
                let index = self.commands.len();
                self.commands.push(Command {
                    id,
                    request: send.read(bus),
                    capacity: out.bytes,
                    table: grant,
                });
                Active::Send(index, out)
            }
            _ => unreachable!(),
        }
    }
}
