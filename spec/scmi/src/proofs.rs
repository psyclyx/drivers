//! Every word is accepted or refused without a panic.
use crate::{Doorbell, FastChannel, Header, Kind, Refusal, Version, perf, shmem};

#[kani::proof]
fn header_round_trip() {
    let word: u32 = kani::any();
    if let Some(h) = Header::unpack(word) {
        assert_eq!(h.pack(), word & 0x0fff_ffff);
        assert!(h.token < Header::TOKENS);
    } else {
        assert_eq!((word >> 8) & 3, 1);
    }
}
#[kani::proof]
fn command_header() {
    let (protocol, message, token) = (kani::any(), kani::any(), kani::any());
    let h = Header::command(protocol, message, token);
    assert_eq!(h.kind, Kind::Command);
    assert_eq!(Header::unpack(h.pack()), Some(h));
}
#[kani::proof]
fn only_zero_is_success() {
    let status: u32 = kani::any();
    assert_eq!(Refusal::check(status).is_ok(), status == 0);
}
/// A length from the platform never gives more words than it says bytes.
#[kani::proof]
fn lengths() {
    let length: u32 = kani::any();
    assert!(shmem::words(length) * 4 <= length as usize);
    let n: usize = kani::any();
    kani::assume(n < 0x1000);
    assert_eq!(shmem::words(shmem::length(n)), n);
}
#[kani::proof]
#[kani::unwind(6)]
fn levels_fit_the_reply() {
    let reply: [u32; 11] = kani::any();
    let version = Version(kani::any());
    let len: usize = kani::any();
    kani::assume(len <= reply.len());
    if let Some(l) = perf::Levels::parse(&reply[..len], version) {
        assert_eq!(l.iter().len(), reply[0] as u16 as usize);
        assert!(l.iter().count() <= 3);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn no_frequency_overflow() {
    let reply: [u32; 8] = kani::any();
    let d = perf::Domain::parse(&reply, Version(kani::any())).unwrap();
    let level = perf::Level {
        perf: kani::any(),
        khz: kani::any(),
        ..perf::Level::default()
    };
    let _ = d.hz(&level);
}
#[kani::proof]
fn doorbell_keeps_only_preserved_bits() {
    let r: [u32; 11] = kani::any();
    let old: u64 = kani::any();
    let c = FastChannel::parse(&r).unwrap();
    if let Some(d) = c.doorbell {
        assert!(d.width.is_power_of_two() && d.width <= 8);
        let Doorbell { set, preserve, .. } = d;
        assert_eq!(d.value(old) & !(set | preserve), 0);
        assert_eq!(d.value(old) & set, set);
    }
}
