//! Link, channel, requests and their failures.
mod common;
use common::{Channel, boot, off};
use hw::{
    BusAddr, Kind, NopHal,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use proptest::prelude::*;
use qcom_ipcc::{Config, Controller as Ipcc};
use qcom_tme::{
    Controller, Error, Fault, Invalid, State, Timeouts, Wait,
    wire::{DESC, MAX, UP, desc},
};
use qcom_tme_model::{Fault as Injection, LEN, Model, ModelConfig, ROUTE};
use sim::{DMA_BASE, Sim};

type Outcome<T> = Result<T, Error>;

fn start(s: &Sim<Model>, c: &mut Channel) -> Outcome<()> {
    s.run_within(ms(20_000), c.start(s)).expect("driver hung")
}
fn stop(s: &Sim<Model>, c: &mut Channel) -> Outcome<()> {
    s.run_within(ms(20_000), c.stop(s)).expect("driver hung")
}
fn ask(s: &Sim<Model>, c: &mut Channel, req: &[u8], reply: &mut [u8]) -> Outcome<usize> {
    s.run_within(ms(20_000), c.request(s, req, reply))
        .expect("driver hung")
}
fn open() -> (Sim<Model>, Channel) {
    let (s, mut c) = off(ModelConfig::default());
    boot(&s);
    start(&s, &mut c).unwrap();
    (s, c)
}
fn inject(s: &Sim<Model>, f: Option<Injection>) {
    s.with_device(|d, _| d.fault = f);
}
fn word(s: &Sim<Model>, at: usize) -> u32 {
    s.with_bus(|b| b.read_u32_le(BusAddr(DMA_BASE.0 + at as u64)))
}
fn poke(s: &Sim<Model>, at: usize, v: u32) {
    s.with_bus(|b| b.write_u32_le(BusAddr(DMA_BASE.0 + at as u64), v));
}

#[test]
fn opens_exchanges_and_closes() {
    let (s, mut c) = open();
    assert_eq!((c.state(), c.version()), (State::Open, 1));
    let mut reply = [0; 16];
    assert_eq!(ask(&s, &mut c, b"hello", &mut reply), Ok(8));
    // The engine sees whole words.
    assert_eq!(&reply[..8], b"hello\0\0\0");
    s.with_device(|d, _| assert_eq!(d.requests, [b"hello\0\0\0"]));
    stop(&s, &mut c).unwrap();
    assert_eq!(c.state(), State::Linked);
    assert_eq!(
        ask(&s, &mut c, b"x", &mut reply),
        Err(Invalid::State.into())
    );
    // The link outlives the channel.
    start(&s, &mut c).unwrap();
    assert_eq!(ask(&s, &mut c, b"more", &mut reply), Ok(4));
    stop(&s, &mut c).unwrap();
    assert!(c.into_memory().is_ok());
}
#[test]
fn waits_for_a_late_engine() {
    let (s, mut c) = off(ModelConfig::default());
    assert_eq!(c.service(&s), Ok(State::Down));
    assert!(matches!(
        start(&s, &mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Link,
            ..
        })
    ));
    boot(&s);
    // One call per interrupt does the same as start.
    assert_eq!(c.service(&s), Ok(State::Negotiating));
    assert_eq!(c.service(&s), Ok(State::Linked));
    assert_eq!(word(&s, desc::LOCAL + desc::LINK), UP);
    assert_eq!(word(&s, desc::REMOTE + desc::LINK_ACK), UP);
    start(&s, &mut c).unwrap();
}
#[test]
fn a_half_open_channel_carries_nothing() {
    let (s, mut c) = off(ModelConfig::default());
    boot(&s);
    inject(&s, Some(Injection::Shy));
    assert!(matches!(
        start(&s, &mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Open,
            ..
        })
    ));
    assert_eq!(c.state(), State::HalfOpen);
    assert_eq!(
        ask(&s, &mut c, b"x", &mut [0; 8]),
        Err(Invalid::State.into())
    );
    let Err(c2) = c.into_memory() else {
        panic!("the channel is ours")
    };
    c = c2;
    inject(&s, None);
    stop(&s, &mut c).unwrap();
    start(&s, &mut c).unwrap();
}
#[test]
fn a_late_reply_never_answers_the_next_request() {
    let (s, mut c) = open();
    inject(&s, Some(Injection::Slow));
    let mut reply = [0; 8];
    assert!(matches!(
        ask(&s, &mut c, b"old!", &mut reply),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert!(c.owed());
    assert_eq!(
        ask(&s, &mut c, b"new!", &mut reply),
        Err(Invalid::State.into())
    );
    s.with_device(|d, cx| d.release(cx.bus()));
    assert_eq!(c.service(&s), Ok(State::Open));
    assert!(!c.owed());
    inject(&s, None);
    assert_eq!(ask(&s, &mut c, b"new!", &mut reply), Ok(4));
    assert_eq!(&reply[..4], b"new!");
}
#[test]
fn a_cancelled_request_leaves_the_reply_owed() {
    let (s, mut c) = open();
    inject(&s, Some(Injection::Slow));
    assert!(
        s.run_within(ms(3), c.request(&s, b"gone", &mut [0; 8]))
            .is_none()
    );
    assert!(c.owed());
    s.with_device(|d, cx| d.release(cx.bus()));
    c.service(&s).unwrap();
    assert!(!c.owed());
}
#[test]
fn a_message_nobody_takes_is_withdrawn() {
    let (s, mut c) = open();
    inject(&s, Some(Injection::Full));
    let t = s.now();
    assert!(matches!(
        ask(&s, &mut c, b"stay", &mut [0; 8]),
        Err(Error::Timeout {
            waiting_for: Wait::Taken,
            ..
        })
    ));
    assert!(s.now() - t < ms(502));
    assert_eq!(word(&s, ModelConfig::default().ours.0 as usize), 0);
}
#[test]
fn bad_replies_free_the_mailbox() {
    let (s, mut c) = open();
    let theirs = ModelConfig::default().theirs.0 as usize;
    for n in [1, 12, 1041, u32::MAX] {
        inject(&s, Some(Injection::Length(n)));
        assert_eq!(
            ask(&s, &mut c, b"abcd", &mut [0; 8]),
            Err(Fault::Reply(n).into())
        );
        assert_eq!(word(&s, theirs), 0);
        assert!(!c.owed());
    }
    assert_eq!(
        ask(&s, &mut c, b"four", &mut [0; 3]),
        Err(Invalid::Buffer.into())
    );
    assert_eq!(ask(&s, &mut c, b"four", &mut [0; 4]), Ok(4));
}
#[test]
fn request_limits() {
    let (s, mut c) = open();
    let mut reply = [0; 1024];
    for (req, len) in [(&b""[..], 8), (&[0; MAX + 1][..], 8), (&b"x"[..], 0)] {
        assert_eq!(
            ask(&s, &mut c, req, &mut reply[..len]),
            Err(Invalid::Length.into())
        );
    }
    assert_eq!(ask(&s, &mut c, &[7; MAX], &mut reply), Ok(MAX));
    assert_eq!(reply, [7; MAX]);
    // A mailbox smaller than the largest message.
    let (s, mut c) = off(ModelConfig {
        theirs: (64, 32),
        ours: (96, 32),
    });
    boot(&s);
    start(&s, &mut c).unwrap();
    assert_eq!(
        ask(&s, &mut c, &[1; 21], &mut reply),
        Err(Invalid::Length.into())
    );
    assert_eq!(ask(&s, &mut c, &[1; 16], &mut reply), Ok(16));
}
#[test]
fn the_engine_hangs_up() {
    let (s, mut c) = open();
    inject(&s, Some(Injection::Deaf));
    s.with_device(|d, cx| d.hang_up(cx.bus()));
    assert_eq!(c.service(&s), Ok(State::HalfOpen));
    assert_ne!(word(&s, desc::REMOTE + desc::CHANNEL_ACK), UP);
    inject(&s, None);
    // It opens again by itself on the next doorbell.
    stop(&s, &mut c).unwrap();
    start(&s, &mut c).unwrap();
    assert_eq!(ask(&s, &mut c, b"back", &mut [0; 4]), Ok(4));
}
#[test]
fn deaf_engine_times_out_every_step() {
    let (s, mut c) = off(ModelConfig::default());
    boot(&s);
    inject(&s, Some(Injection::Deaf));
    assert!(matches!(
        start(&s, &mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Link,
            ..
        })
    ));
    inject(&s, None);
    // The first doorbell went unheard, the engine looks at the next one.
    s.with_device(|_, cx| {
        let at = BusAddr(DMA_BASE.0 + (desc::LOCAL + desc::LINK_ACK) as u64);
        cx.bus().write_u32_le(at, UP);
    });
    start(&s, &mut c).unwrap();
    inject(&s, Some(Injection::Deaf));
    assert!(matches!(
        stop(&s, &mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Close,
            ..
        })
    ));
    assert_eq!(c.state(), State::Closing);
}
#[test]
fn log_into_a_buffer() {
    fn engine(r: &[u8]) -> Vec<u8> {
        let w = |i: usize| u32::from_le_bytes(r[i..i + 4].try_into().unwrap());
        assert_eq!(w(0), 0x4818_01d9);
        let (status, len) = match w(4) {
            1 => (5, 0),
            2 => (0, 3),
            n => (0, n / 2),
        };
        [status, len, w(8)]
            .iter()
            .flat_map(|v: &u32| v.to_le_bytes())
            .collect()
    }
    let (s, mut c) = open();
    s.with_device(|d, _| d.handler = engine);
    let mut log = |at, n| {
        s.run_within(ms(5000), c.log(&s, BusAddr(at), n))
            .expect("driver hung")
    };
    assert_eq!(log(0x8000_0000, 4096), Ok(2048));
    assert_eq!(log(0x8000_0000, 1), Err(Fault::Status(5).into()));
    assert_eq!(log(0x8000_0000, 2), Err(Fault::Log(3).into()));
    assert_eq!(log(0xffff_f000, 4096), Ok(2048));
    for (at, n) in [
        (0xffff_f000, 4097),
        (1 << 32, 1),
        (0, 1),
        (4096, 0),
        (u64::MAX, 2),
    ] {
        assert_eq!(log(at, n), Err(Invalid::Address.into()));
    }
}
#[test]
fn removal_ends_a_wait() {
    let (s, mut c) = open();
    s.with_device(|d, _| d.vanish());
    assert_eq!(ask(&s, &mut c, b"x", &mut [0; 8]), Err(Error::Gone));
    assert_eq!(stop(&s, &mut c), Err(Error::Gone));
}
#[test]
fn unusable_memory() {
    let bell = || {
        let mut p = Ipcc::new(ZeroMmio, Config::MPROC).unwrap();
        p.start(&NopHal).unwrap();
        p.doorbell(ROUTE).unwrap()
    };
    let r = Controller::new(
        bell(),
        HostDma::new(vec![0; DESC - 4], DMA_BASE),
        Timeouts::LINUX,
    );
    assert_eq!(r.err(), Some(Invalid::Memory.into()));
    assert_eq!(Error::from(Invalid::Memory).kind(), Kind::Invalid);
}
#[test]
fn futures_are_send() {
    let (s, mut c) = open();
    let mut reply = [0; 8];
    let f = c.request(&s, b"x", &mut reply);
    println!("request {} bytes", size_of_val(&f));
    drop(f);
    let f = c.start(&s);
    println!("start {} bytes", size_of_val(&f));
    drop(f);
    let f = c.log(&s, BusAddr(4096), 4096);
    println!("log {} bytes", size_of_val(&f));
    drop(f);
    let f = c.stop(&s);
    println!("stop {} bytes", size_of_val(&f));
    drop(f);

    let mut p = Ipcc::new(ZeroMmio, Config::MPROC).unwrap();
    p.start(&NopHal).unwrap();
    let mut c = Controller::new(
        p.doorbell(ROUTE).unwrap(),
        HostDma::new(vec![0; LEN], DMA_BASE),
        Timeouts::LINUX,
    )
    .unwrap();
    assert_send(&c.start(&NopHal));
    assert_send(&c.request(&NopHal, b"x", &mut reply));
    assert_send(&c.log(&NopHal, BusAddr(4096), 4096));
    assert_send(&c.stop(&NopHal));
}
proptest! {
    #[test]
    fn any_geometry_is_checked(
        theirs in (0..0xa00u32, 0..0xa00u32), ours in (0..0xa00u32, 0..0xa00u32),
    ) {
        let (s, mut c) = off(ModelConfig { theirs, ours });
        boot(&s);
        match c.service(&s) {
            Ok(state) => {
                prop_assert_eq!(state, State::Negotiating);
                prop_assert!(theirs.0 + theirs.1 <= ours.0 || ours.0 + ours.1 <= theirs.0);
                prop_assert!((ours.0 + ours.1).max(theirs.0 + theirs.1) as usize <= LEN);
            }
            Err(e) => {
                prop_assert_eq!(e, Fault::Mailbox.into());
                // Nothing was announced.
                prop_assert_eq!(word(&s, desc::LOCAL + desc::LINK), 0);
            }
        }
    }
    #[test]
    fn a_wild_descriptor_never_panics(
        words in prop::collection::vec((0..16usize, prop_oneof![Just(UP), Just(!UP), any::<u32>()]), 0..40),
    ) {
        let (s, mut c) = open();
        for (i, v) in words {
            poke(&s, i * 4, v);
            let _ = c.service(&s);
        }
        let _ = ask(&s, &mut c, b"abcd", &mut [0; 8]);
        let _ = stop(&s, &mut c);
    }
}
