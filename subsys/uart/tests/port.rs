//! FIFO traffic, backpressure, fault and deadline contracts.
use hw::{
    Bound, Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use uart::{Error, Fault, Flow, Line, Transfer, Uart, Wait, drain};
use uart_model::{Fault as Inject, Loopback, Model, ModelConfig};
const LIMIT: Bound = Bound::new(ms(1), us(100));

#[test]
fn lines_manual_and_automatic() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Model::default();
    assert_eq!(
        s.run(p.set_line(&s, Line::new(0, Flow::Ready))),
        Err(Kind::Invalid)
    );
    p.cts_blocked = true;
    assert_eq!(p.write(&[4]), Ok(0));
    s.run(p.set_line(&s, Line::new(2400, Flow::Hold))).unwrap();
    assert_eq!(p.write(&[0xc0]), Ok(1));
    assert_eq!(p.read(&mut [0]), Ok(0));
    s.run(p.set_line(&s, Line::new(115_200, Flow::Ready)))
        .unwrap();
    let mut dst = [8, 9];
    assert_eq!(p.read(&mut dst), Ok(1));
    assert_eq!(dst, [0xc0, 9]);
    assert_eq!(p.changes.len(), 2);
    assert_eq!(
        p.line().duration(1),
        Some(core::time::Duration::from_nanos(86_806))
    );
    assert!(p.line().accepts(114_000, 20_000));
    assert!(!p.line().accepts(114_000, 10_000));
}
#[test]
fn partial_timeout_resumes_at_prefix() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Model::default();
    let data = [9; 37];
    let mut tx = Transfer::write(&data);
    assert!(!tx.poll(&mut p).unwrap());
    p.cts_blocked = true;
    let r = s.run_within(ms(3), tx.finish(&mut p, &s, LIMIT)).unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Write,
            ..
        })
    ));
    assert_eq!(tx.transferred(), 16);
    p.cts_blocked = false;
    s.run(tx.finish(&mut p, &s, LIMIT)).unwrap();
    assert_eq!(tx.remaining(), 0);
    assert_eq!(p.tx, data);
    let mut dst = [0; 38];
    let mut rx = Transfer::read(&mut dst);
    assert!(matches!(
        s.run(rx.finish(&mut p, &s, LIMIT)),
        Err(Error::Timeout {
            waiting_for: Wait::Read,
            ..
        })
    ));
    assert_eq!(rx.transferred(), 37);
    p.rx.push_back(1);
    s.run(rx.finish(&mut p, &s, LIMIT)).unwrap();
    assert_eq!(&dst[..37], &data);
    assert_eq!(dst[37], 1);
}
#[test]
fn drain_and_disconnect() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Model::default();
    p.busy = true;
    assert!(matches!(
        s.run(drain(&mut p, &s, LIMIT)),
        Err(Error::Timeout {
            waiting_for: Wait::Drain,
            ..
        })
    ));
    p.busy = false;
    s.run(drain(&mut p, &s, LIMIT)).unwrap();
    p.vanish();
    assert_eq!(s.run(drain(&mut p, &s, LIMIT)), Err(Error::Gone));
    assert_eq!(Transfer::write(&[1]).poll(&mut p), Err(Error::Gone));
    assert_eq!(Transfer::read(&mut []).poll(&mut p), Ok(true));
}
#[test]
fn adapter_overreports() {
    let mut p = Model::default();
    let mut t = Transfer::write(&[1]);
    p.inject(Inject::Count);
    assert_eq!(t.poll(&mut p), Err(Error::Device(Fault::Count)));
    p.inject(Inject::Io);
    assert_eq!(
        t.poll(&mut p),
        Err(Error::Device(Fault::Port(Kind::Device)))
    );
    assert_eq!(t.transferred(), 0);
    assert!(t.poll(&mut p).unwrap());
    assert!(t.poll(&mut p).unwrap());
    assert_eq!(p.tx, [1]);
}
proptest! {
    #[test]
    fn roundtrip(data in prop::collection::vec(any::<u8>(),0..260),width in 1..33usize){
        let mut p=Model::new(ModelConfig{width,..ModelConfig::default()},Loopback);
        let mut dst=vec![0;data.len()];
        let mut tx=Transfer::write(&data);
        let mut rx=Transfer::read(&mut dst);
        for _ in 0..=data.len()/width {
            let a=tx.poll(&mut p).unwrap();
            let b=rx.poll(&mut p).unwrap();
            prop_assert_eq!(a,b);
            prop_assert_eq!(tx.transferred(),rx.transferred());
        }
        prop_assert_eq!(tx.remaining(),0);
        prop_assert_eq!(dst,data);
    }
    #[test]
    fn wire_time(baud in any::<u32>(),bytes in any::<u32>()){
        let line=Line::new(baud,Flow::Ready);
        let got=line.duration(bytes).map(|d|d.as_nanos());
        let expected=(baud!=0).then(||(u128::from(bytes)*10_000_000_000).div_ceil(u128::from(baud)));
        prop_assert_eq!(got,expected);
    }
}
