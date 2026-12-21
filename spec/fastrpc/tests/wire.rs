//! Packed packet vectors and peer-supplied data.
use fastrpc::{
    Class, Context, Domain, Error, Invocation, MAX_SEQUENCE, NOTIFY, Page, Protocol, Reply,
    Scalars, Signal,
};
use proptest::prelude::*;
const DOWN: Protocol = Protocol::Downstream;
#[test]
fn scalar_order() {
    let s = Scalars::new(5, 29, 2, 1, 1, 2).unwrap();
    assert_eq!(s.0, 0xbd02_0112);
    for (i, kind) in [
        Class::Input,
        Class::Input,
        Class::Output,
        Class::InputHandle,
        Class::OutputHandle,
        Class::OutputHandle,
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(s.class(i), Some(kind));
    }
    assert_eq!(s.class(6), None);
    assert_eq!(Scalars(u32::MAX).count(), 540);
    for s in [
        Scalars::new(8, 1, 0, 0, 0, 0),
        Scalars::new(0, 32, 0, 0, 0, 0),
        Scalars::new(0, 0, 0, 0, 16, 0),
        Scalars::new(0, 0, 0, 0, 0, 16),
    ] {
        assert_eq!(s, Err(Error::Field));
    }
}
#[test]
fn packet_words() {
    let message = Invocation {
        client: 3,
        thread: 4,
        context: Context::new(DOWN, 7, 2, Domain::Sensors, true).unwrap(),
        handle: 25,
        scalars: Scalars::new(0, 6, 4, 0, 0, 0).unwrap(),
        payload: Page::new(0x0004_0102_0000, 4096).unwrap(),
    };
    let bytes = message.bytes();
    assert_eq!(
        bytes,
        [
            3, 0, 0, 0, 4, 0, 0, 0, 0x92, 0, 7, 0, 0, 0, 0, 0, 25, 0, 0, 0, 0, 0, 4, 6, 0, 0, 2, 1,
            4, 0, 0, 0, 0, 16, 0, 0, 0, 0, 0, 0
        ]
    );
    assert_eq!(Invocation::parse(DOWN, &bytes), Ok(message));
    assert!(Invocation::parse(Protocol::Mainline, &bytes).is_err());
    for n in 0..bytes.len() {
        assert_eq!(Invocation::parse(DOWN, &bytes[..n]), Err(Error::Length));
    }
    let mut corrupted = bytes;
    corrupted[20..24].fill(255);
    assert_eq!(Invocation::parse(DOWN, &corrupted), Err(Error::Length));
}
#[test]
fn context_matching() {
    for p in [DOWN, Protocol::Mainline] {
        let ctx = Context::new(p, MAX_SEQUENCE, p.slots() - 1, Domain::Sensors, false).unwrap();
        assert_eq!(ctx.slot(p), p.slots() - 1);
        assert!(ctx.matches(Context::from_raw(ctx.raw() & !3)));
        assert!(!ctx.matches(Context::from_raw(ctx.raw() ^ (1 << 16))));
        assert!(Context::new(p, 0, 1, Domain::Root, false).is_err());
        assert!(Context::new(p, 1, p.slots(), Domain::Root, false).is_err());
        assert!(Context::new(p, MAX_SEQUENCE + 1, 0, Domain::User, false).is_err());
        assert!(Context::from_raw(ctx.raw() | 8).validate(p).is_err());
    }
    assert!(!Context::from_raw(NOTIFY).matches(Context::from_raw(NOTIFY)));
}
#[test]
fn reply_formats() {
    let ctx = Context::new(DOWN, 1, 4, Domain::Root, false).unwrap();
    let mut bytes = [0xff; 24];
    let legacy = Reply::normal(ctx, -4);
    assert_eq!(legacy.write(&mut bytes), Ok(16));
    assert_eq!(
        &bytes[..16],
        &[0, 1, 1, 0, 0, 0, 0, 0, 252, 255, 255, 255, 0, 0, 0, 0]
    );
    assert_eq!(Reply::parse(&bytes[..16]), Ok(legacy));
    for signal in [
        Signal::Normal,
        Signal::Early,
        Signal::Wake,
        Signal::Complete,
    ] {
        let response = Reply {
            signal: Some(signal),
            early_us: 200,
            ..legacy
        };
        let n = response.write(&mut bytes).unwrap();
        assert_eq!(n, 24);
        assert_eq!(Reply::parse(&bytes), Ok(response));
        assert_eq!(
            response.finished(),
            matches!(signal, Signal::Normal | Signal::Complete)
        );
    }
    bytes[12] = 9;
    assert_eq!(Reply::parse(&bytes), Err(Error::Field));
    bytes[20] = 3;
    assert_eq!(Reply::parse(&bytes), Err(Error::Version));
    assert_eq!(Reply::parse(&bytes[..17]), Err(Error::Length));
    let notice = Reply::normal(Context::from_raw(NOTIFY), -2);
    assert!(notice.notification() && !notice.finished());
}
proptest! {
 #[test]
 fn arbitrary_invocation(client in any::<u32>(),thread in any::<u32>(),scalars in any::<u32>(),slot in 0..1024u16,seq in 1..=MAX_SEQUENCE){
 let message=Invocation{client,thread,context:Context::new(DOWN,seq,slot,Domain::User,false).unwrap(),handle:29,scalars:Scalars(scalars),payload:Page::new(0x1000,0x6000).unwrap()};
 prop_assert_eq!(Invocation::parse(DOWN,&message.bytes()),Ok(message));
 }
 #[test]
 fn untrusted_replies(bytes in prop::collection::vec(any::<u8>(),0..26)){
 if let Ok(reply)=Reply::parse(&bytes){
 let mut out=[0;24];
 let n=reply.write(&mut out).unwrap();
 prop_assert_eq!(n,bytes.len());
 prop_assert_eq!(Reply::parse(&out[..n]),Ok(reply));
 }
 }
}
