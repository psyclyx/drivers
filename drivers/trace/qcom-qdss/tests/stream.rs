//! Reference USB bytes and a stream model with monotonic byte counts.
use coresight::Position;
use proptest::prelude::*;
use qcom_qdss::{
    Block, Controller, Fault, Invalid, State, Unsupported, Usb,
    function::{Control, Function, MAX_BYTES},
    regs::CSR_BYTECNTVAL,
    stream::{Config, Reader, Wake},
};
use qcom_qdss_model::{Fault as Event, Model, ModelConfig};
use sim::{DMA_BASE, Sim};
use usb::Speed;

fn config(period: usize) -> Config {
    Config {
        period: period as u32,
        ..Config::LINUX
    }
}

proptest! {
    #[test]
    fn read_and_overrun(
        size in 1usize..40, periods in 2usize..15, origin in 0usize..2048,
        schedule in prop::collection::vec((0usize..300,any::<bool>(),1usize..128,any::<bool>()),1..100)
    ) {
        let period = size * 8;
        let capacity = period * periods;
        let pos = |n:usize| Position {offset: (origin * 4 + n) % capacity,capacity};
        let mut r = Reader::new(pos(0),config(period)).unwrap();
        let (mut made,mut taken) = (0usize,0usize);
        for (words,timeout,budget,success) in schedule {
            let prev = made / period;
            made += 4 * words;
            let edges = made / period - prev;
            let earliest = (made / period).saturating_sub(periods-1) * period;
            prop_assert_eq!(r.on_irq(edges as u32),earliest.saturating_sub(taken) as u64);
            taken = taken.max(earliest);
            let (wake,available) = if timeout {
                (Wake::Timeout(pos(made)),made)
            } else {
                (Wake::Ready,made / period * period)
            };
            let expected = available.saturating_sub(taken).min(period - taken%period).min(4*budget);
            let packet = r.packet(wake,budget*4).unwrap();
            prop_assert_eq!(packet.is_none(),expected==0);
            if let Some(p) = packet {
                prop_assert_eq!(p.start(),pos(taken));
                prop_assert_eq!(p.bytes(),expected);
                if success {
                    p.commit();
                    taken += expected;
                }
            }
        }
    }

    #[test]
    fn descriptors(
        ep in 1u8..=15, index: u8, string: u8, ctrl: bool, speed in 0..4usize
    ) {
        let i = index.wrapping_add(1);
        let second = ep%15+1;
        let f = Function { interface:index, string, endpoint:ep,
            control:ctrl.then_some(Control{interface:i,string:0,input:second,output:ep}) };
        let (speed,mps) = [(Speed::Full,64u16),(Speed::High,512),(Speed::Super,1024),(Speed::SuperPlus,1024)][speed];
        let [lo,hi] = mps.to_le_bytes();
        let mut expected = vec![9,4,index,0,1,255,255,0x70,string];
        let add = |out:&mut Vec<u8>,address| {
            out.extend_from_slice(&[7,5,address,2,lo,hi,0]);
            if mps==1024 {out.extend_from_slice(&[6,48,0,0,0,0]);}
        };
        add(&mut expected, 128+ep);
        if ctrl {
            expected.extend_from_slice(&[9,4,i,0,2,255,255,0x70,0]);
            add(&mut expected,128+second);
            add(&mut expected,ep);
        }
        let mut out = [0xa5;MAX_BYTES];
        let n=expected.len();
        prop_assert_eq!(f.descriptors(speed,&mut out[..n-1]),Err(Invalid::Output.into()));
        prop_assert_eq!(out,[0xa5;MAX_BYTES]);
        prop_assert_eq!(f.descriptors(speed,&mut out),Ok(n));
        prop_assert_eq!(&out[..n],expected);
        prop_assert!(out[n..].iter().all(|&b|b==0xa5));
    }
}

#[test]
fn late_irq_after_timeout() {
    let pos = |offset| Position {
        offset,
        capacity: 96,
    };
    let mut reader = Reader::new(pos(84), config(32)).unwrap();
    for end in [0, 20] {
        let p = reader.packet(Wake::Timeout(pos(end)), 64).unwrap().unwrap();
        assert_eq!(p.bytes(), if end == 0 { 12 } else { 20 });
        p.commit();
    }
    assert!(reader.packet(Wake::Timeout(pos(36)), 64).unwrap().is_none());
    assert_eq!(reader.on_irq(1), 0);
    assert!(reader.packet(Wake::Ready, 64).unwrap().is_none());
    let p = reader.packet(Wake::Timeout(pos(36)), 64).unwrap().unwrap();
    assert_eq!(p.bytes(), 16);
    p.commit();
    let lost = u64::from(u32::MAX - 2) * 32 - 16;
    assert_eq!(reader.on_irq(u32::MAX), lost);
    let p = reader.packet(Wake::Ready, 64).unwrap().unwrap();
    assert_eq!(p.start().offset, ((36 + lost) % 96) as usize);
    assert_eq!(p.bytes(), 32);
}

#[test]
fn geometry_and_usb_assignments() {
    let pos = |offset, capacity| Position { offset, capacity };
    for (p, cfg) in [
        (pos(0, 0), config(16)),
        (pos(1, 48), config(16)),
        (pos(48, 48), config(16)),
        (pos(0, 16), config(16)),
        (pos(0, 48), config(32)),
        (pos(0, 48), config(12)),
        (pos(0, 48), config(0)),
        (
            pos(0, 48),
            Config {
                timeout: core::time::Duration::ZERO,
                ..config(16)
            },
        ),
    ] {
        assert_eq!(Reader::new(p, cfg).unwrap_err(), Invalid::Stream.into());
    }
    let mut reader = Reader::new(pos(0, 48), config(16)).unwrap();
    for (wake, n) in [
        (Wake::Ready, 0),
        (Wake::Ready, 3),
        (Wake::Timeout(pos(0, 64)), 8),
        (Wake::Timeout(pos(1, 48)), 8),
        (Wake::Timeout(pos(48, 48)), 4),
    ] {
        assert_eq!(reader.packet(wake, n).unwrap_err(), Invalid::Stream.into());
    }
    let f = Function {
        interface: 1,
        string: 0,
        endpoint: 1,
        control: None,
    };
    assert_eq!(f.data(Speed::Low), Err(Unsupported::LowSpeed.into()));
    for (iface, input, output) in [(1, 2, 2), (2, 1, 2), (2, 0, 1), (2, 16, 1), (2, 2, 128)] {
        let bad = Function {
            control: Some(Control {
                interface: iface,
                string: 0,
                input,
                output,
            }),
            ..f
        };
        assert_eq!(bad.data(Speed::High), Err(Invalid::Function.into()));
    }
}

#[test]
fn counter_exclusion_and_failure_recovery() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), ModelConfig::default().features).unwrap();
    let initial = Position {
        offset: 4,
        capacity: 256,
    };
    let cfg = config(32);
    c.start(&s).unwrap();
    c.counter(&s, 16).unwrap();
    assert_eq!(c.connect(&s, initial, cfg), Err(Fault::Busy.into()));
    c.counter(&s, 0).unwrap();
    let bam = Some(Usb::new(Block::B512));
    c.usb(&s, bam).unwrap();
    assert_eq!(c.connect(&s, initial, cfg), Err(Fault::Busy.into()));
    c.usb(&s, None).unwrap();
    c.connect(&s, initial, cfg).unwrap();
    assert_eq!(c.connect(&s, initial, cfg), Err(Fault::Busy.into()));
    assert_eq!(c.usb(&s, bam), Err(Fault::Busy.into()));
    assert_eq!(c.counter(&s, 0), Err(Fault::Busy.into()));
    assert_eq!(c.suspend(&s), Err(Fault::Busy.into()));
    s.with_device(|m, _| m.inject(Event::Ignore(CSR_BYTECNTVAL.offset)));
    assert_eq!(
        c.disconnect(&s),
        Err(Fault::Write(CSR_BYTECNTVAL.offset).into())
    );
    assert_eq!(c.state(), State::Failed);
    assert!(c.reader().is_err());
    c.stop(&s).unwrap();
    c.start(&s).unwrap();
    assert!(c.reader().is_err());
    c.connect(&s, initial, cfg).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(s.with_device(|m, _| m.produce(256)), 0);
}

/// The page containing the initial RWP can contribute both a prefix
/// and a suffix in one block. Rounding the remaining byte count up to
/// pages misses the suffix in the first case and overshoots it in
/// the second (linux: usb_read_work_fn).
#[test]
fn end_on_counter_boundary_from_partial_page() {
    let period = Config::LINUX.period as usize;
    for sent in [4096 + 16, 4096 - 16] {
        let pos = |n: usize| Position {
            offset: 48 + n,
            capacity: 2 * period,
        };
        let mut r = Reader::new(pos(0), Config::LINUX).unwrap();
        let p = r.packet(Wake::Timeout(pos(sent)), period).unwrap().unwrap();
        assert_eq!(p.bytes(), sent);
        p.commit();
        assert_eq!(r.on_irq(1), 0);
        let p = r.packet(Wake::Ready, period).unwrap().unwrap();
        assert_eq!(p.start(), pos(sent));
        assert_eq!(p.bytes(), period - sent);
        p.commit();
        assert_eq!(r.on_irq(1), 0);
        let next = r.packet(Wake::Ready, period).unwrap().unwrap();
        assert_eq!(next.start(), pos(period));
    }
}
