//! Hardware-manager wire fields and interrupted exchanges.
use gsa::{
    Command, Error, Fault, Image, Invalid, Phase, Reply, Request, Result, Session, Status, Wait,
};
use hw::{Bound, Kind, NopHal, exec::step, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const FAST: Bound = Bound::new(ms(4), ms(1));
const GET: Request = Request::State(Command::Get);
const BUSY: Error = Error::Invalid(Invalid::State);
const BAD: Error = Error::Device(Fault::Reply);
const ALL: [Image; 3] = [Image::Dsp, Image::Tpu, Image::Aoc];
const OPS: [Command; 7] = [
    Command::Get,
    Command::Start,
    Command::Suspend,
    Command::Resume,
    Command::Shutdown,
    Command::ReleaseReset,
    Command::Reset,
];
fn setup(image: Image) -> Session {
    Session::new(image, FAST).unwrap()
}
fn answer(tag: u32, error: u32, state: Option<u32>) -> Vec<u8> {
    [tag, error]
        .into_iter()
        .chain(state)
        .flat_map(u32::to_le_bytes)
        .collect()
}
fn state(image: Image, raw: u32) -> Result<Reply> {
    GET.decode(image, &answer(0x8000_0001, 0, Some(raw)))
}
#[test]
fn endpoints_and_command_tables() {
    assert_eq!(Image::Tpu as u32, 50);
    assert_eq!(Image::Dsp as u32, 240);
    assert_eq!(Image::Aoc as u32, 90);
    for (image, suffix) in ALL.into_iter().zip(["dsp", "tpu", "aoc"]) {
        assert_eq!(
            image.port(),
            format!("com.android.trusty.gsa.hwmgr.{suffix}")
        );
        assert_eq!(Request::Unload.encode(image).unwrap().bytes(), [2, 0, 0, 0]);
        for (id, cmd) in OPS.into_iter().enumerate() {
            let r = Request::State(cmd);
            if (image == Image::Aoc && matches!(id, 2 | 3)) || (image != Image::Aoc && id >= 5) {
                assert_eq!(r.encode(image), Err(Invalid::Command.into()));
                assert_eq!(r.decode(image, &[]), Err(Invalid::Command.into()));
            } else {
                assert_eq!(
                    r.encode(image).unwrap().bytes(),
                    [1, 0, 0, 0, id as u8, 0, 0, 0]
                );
            }
        }
    }
}
#[test]
fn states_have_service_specific_numbers() {
    for (idx, image) in ALL.into_iter().enumerate() {
        let statuses = match image {
            Image::Dsp => &[
                Status::Inactive,
                Status::Loading,
                Status::Loaded,
                Status::Running,
                Status::Suspended,
            ][..],
            Image::Tpu => &[
                Status::Inactive,
                Status::Loaded,
                Status::Running,
                Status::Suspended,
            ],
            Image::Aoc => &[Status::Inactive, Status::Loaded, Status::Running],
        };
        for (n, &value) in statuses.iter().enumerate() {
            assert_eq!(state(image, n as u32), Ok(Reply::State(value)));
        }
        assert_eq!(state(image, 5 - idx as u32), Err(BAD));
        assert_eq!(state(image, u32::MAX), Err(BAD));
    }
}
#[test]
fn exact_response_size_and_command() {
    for n in 0..=15 {
        let mut b = answer(0x8000_0001, 0, Some(2));
        b.resize(n, 0);
        let expected = if n == 12 {
            Ok(Reply::State(Status::Loaded))
        } else {
            Err(BAD)
        };
        assert_eq!(GET.decode(Image::Dsp, &b), expected);
        assert_eq!(Request::Unload.decode(Image::Dsp, &b), Err(BAD));
        let mut b = answer(0x8000_0002, 0, None);
        b.resize(n, 0);
        assert_eq!(GET.decode(Image::Dsp, &b), Err(BAD));
        let expected = if n == 8 {
            Ok(Reply::Unloaded)
        } else {
            Err(BAD)
        };
        assert_eq!(Request::Unload.decode(Image::Dsp, &b), expected);
    }
    for tag in [0, 1, 2, 0x8000_0000, 0x8000_0003, u32::MAX] {
        assert_eq!(GET.decode(Image::Dsp, &answer(tag, 0, Some(0))), Err(BAD));
    }
}
#[test]
fn remote_error_requires_intact_framing() {
    for len in [8, 9, 10, 11, 12, 13] {
        let mut b = answer(0x8000_0001, 123, None);
        b.resize(len, 0);
        let e = if len == 8 || len == 12 {
            Fault::Status(123).into()
        } else {
            BAD
        };
        assert_eq!(GET.decode(Image::Tpu, &b), Err(e));
    }
}
#[test]
fn no_operation_touches_an_endpoint_in_the_wrong_phase() {
    let h = NopHal::new();
    let mut s = setup(Image::Tpu);
    assert_eq!(s.image(), Image::Tpu);
    assert_eq!(s.bound(), FAST);
    assert!(matches!(
        Session::new(Image::Tpu, Bound::new(ms(1), ms(0))),
        Err(Error::Invalid(Invalid::Timing))
    ));
    assert_eq!(s.cancel_unsent(&h), Err(BUSY));
    assert_eq!(s.try_send::<Kind>(&h, |_| panic!()), Err(BUSY));
    assert_eq!(s.try_recv::<Kind>(&h, |_| panic!()), Err(BUSY));
    assert_eq!(
        s.begin(&h, Request::State(Command::Reset)),
        Err(Invalid::Command.into())
    );
    s.begin(&h, GET).unwrap();
    assert_eq!(s.begin(&h, GET), Err(BUSY));
    assert_eq!(s.try_recv::<Kind>(&h, |_| panic!()), Err(BUSY));
    assert!(!s.try_send::<Kind>(&h, |_| Ok(false)).unwrap());
    assert_eq!(s.cancel_unsent(&h), Ok(GET));
    assert_eq!(s.pending(), None);
    s.begin(&h, GET).unwrap();
    assert!(
        s.try_send::<Kind>(&h, |msg| {
            assert_eq!(msg, [1, 0, 0, 0, 0, 0, 0, 0]);
            Ok(true)
        })
        .unwrap()
    );
    assert_eq!(s.try_send::<Kind>(&h, |_| panic!()), Err(BUSY));
    assert_eq!(s.cancel_unsent(&h), Err(BUSY));
    assert_eq!(s.pending(), Some(GET));
    assert_eq!(s.try_recv::<Kind>(&h, |_| Ok(None)), Ok(None));
    assert_eq!(
        s.try_recv::<Kind>(&h, |bytes| {
            bytes.copy_from_slice(&answer(0x8000_0001, 0, Some(2)));
            Ok(Some(12))
        }),
        Ok(Some(Reply::State(Status::Running)))
    );
    assert_eq!(s.phase(), Phase::Ready);
    assert_eq!(s.pending(), None);
}
#[test]
fn nonzero_remote_status_releases_transaction() {
    let h = NopHal::new();
    let mut s = setup(Image::Aoc);
    for _ in 0..2 {
        s.begin(&h, GET).unwrap();
        assert!(s.try_send::<Kind>(&h, |_| Ok(true)).unwrap());
        assert_eq!(
            s.try_recv::<Kind>(&h, |b| {
                b[..8].copy_from_slice(&answer(0x8000_0001, u32::MAX, None));
                Ok(Some(8))
            }),
            Err(Fault::Status(u32::MAX).into())
        );
        assert_eq!(s.phase(), Phase::Ready);
        assert_eq!(s.pending(), None);
    }
}
#[test]
fn malformed_reply_or_transport_failure_requires_fresh_connection() {
    let h = NopHal::new();
    for kind in [
        Kind::Gone,
        Kind::Invalid,
        Kind::Device,
        Kind::Unsupported,
        Kind::Timeout,
    ] {
        let e = if kind == Kind::Gone {
            Error::Gone
        } else {
            Fault::Transport(kind).into()
        };
        for n in 0..4 {
            let mut s = setup(Image::Dsp);
            s.begin(&h, GET).unwrap();
            if n == 0 {
                assert_eq!(s.try_send(&h, |_| Err(kind)), Err(e));
            } else {
                assert!(s.try_send::<Kind>(&h, |_| Ok(true)).unwrap());
                let response = s.try_recv(&h, |_| match n {
                    1 => Err(kind),
                    2 => Ok(Some(usize::MAX)),
                    _ => Ok(Some(12)),
                });
                assert_eq!(response, Err(if n == 1 { e } else { BAD }));
            }
            assert_eq!(s.phase(), Phase::Failed);
            assert_eq!(s.pending(), Some(GET));
            assert_eq!(s.begin(&h, GET), Err(BUSY));
            assert_eq!(s.try_recv::<Kind>(&h, |_| panic!()), Err(BUSY));
        }
    }
}
#[test]
fn timeout_and_cancel_preserve_publication() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut s = setup(Image::Dsp);
    s.begin(&h, Request::Unload).unwrap();
    {
        let mut fut = core::pin::pin!(s.send::<_, Kind>(&h, |_| Ok(false)));
        assert!(step(fut.as_mut()).is_pending());
    }
    assert!(matches!(
        h.run(s.send::<_, Kind>(&h, |_| Ok(false))),
        Err(Error::Timeout {
            waiting_for: Wait::Send,
            ..
        })
    ));
    assert_eq!(s.phase(), Phase::Queued);
    h.run(s.send::<_, Kind>(&h, |m| {
        assert_eq!(m, [2, 0, 0, 0]);
        Ok(true)
    }))
    .unwrap();
    {
        let mut fut = core::pin::pin!(s.recv::<_, Kind>(&h, |_| Ok(None)));
        assert!(step(fut.as_mut()).is_pending());
    }
    assert!(matches!(
        h.run(s.recv::<_, Kind>(&h, |_| Ok(None))),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert_eq!(s.phase(), Phase::Waiting);
    assert_eq!(s.pending(), Some(Request::Unload));
    assert_eq!(h.run(s.send::<_, Kind>(&h, |_| panic!())), Err(BUSY));
    assert_eq!(
        h.run(s.recv::<_, Kind>(&h, |m| {
            m[..8].copy_from_slice(&answer(0x8000_0002, 0, None));
            Ok(Some(8))
        })),
        Ok(Reply::Unloaded)
    );
}
#[test]
fn futures_are_small_and_send() {
    fn size(f: impl Future + Send) -> usize {
        hw::testing::assert_send(&f);
        let n = core::mem::size_of_val(&f);
        drop(f);
        n
    }
    let h = NopHal::new();
    let mut s = setup(Image::Aoc);
    let sizes = [
        size(s.send::<_, Kind>(&h, |_| Ok(false))),
        size(s.recv::<_, Kind>(&h, |_| Ok(None))),
    ];
    eprintln!("GSA session future sizes {sizes:?}");
    assert!(sizes.iter().all(|&n| n < 2048));
}
proptest! {
    #[test]
    fn reject_nonresponses(data in proptest::collection::vec(any::<u8>(),0..=40),i in 0usize..3){
        if data!=[2,0,0,128,0,0,0,0]{
            prop_assert_ne!(Request::Unload.decode(ALL[i],&data),Ok(Reply::Unloaded));
        }
        if data.len()!=12 || data[..8]!=[1,0,0,128,0,0,0,0]{
            prop_assert!(GET.decode(ALL[i],&data).is_err());
        }
    }

    #[test]
    fn response_word_not_a_valid_state_unless_defined(i in 0usize..3,n in any::<u32>()){
        prop_assert_eq!(state(ALL[i],n).is_ok(),n<5-i as u32);
    }
    #[test]
    fn ack_and_backpressure_are_independent(transitions in proptest::collection::vec(any::<bool>(),0..32)){
        let h=NopHal::new();
        let mut s=setup(Image::Dsp);
        s.begin(&h,GET).unwrap();
        let mut published=false;
        let mut sent=0;
        for can_send in transitions{
            let out=s.try_send::<Kind>(&h,|_|{sent+=usize::from(can_send);Ok(can_send)});
            if published{prop_assert_eq!(out,Err(BUSY));}
            else{prop_assert_eq!(out,Ok(can_send));}
            published|=can_send;
            prop_assert_eq!(sent,usize::from(published));
        }
    }
}
