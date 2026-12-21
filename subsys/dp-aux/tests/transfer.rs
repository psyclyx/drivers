//! Native transactions, FIFO semantics, cancellation and surprise removal.
use dp::aux::Command;
use dp_aux::{Data, Error, Message, Window};
use dp_aux_model::{Fault, Memory, Model, ModelConfig};
use hw::{Kind, NopHal, error::BusError, testing::assert_send, time::us};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}

#[test]
fn validate_before_io() {
    let s = world();
    let mut a = Model::default();
    let mut buf = [0; 33];
    for w in [
        Window::linear(0xf_ffe0),
        Window::linear(0x10_0000),
        Window::fifo(0, 0),
        Window::fifo(0, 17),
        Window::fifo(0xf_fff2, 15),
    ] {
        let e = s.run(w.read(&mut a, &s, &mut buf)).unwrap_err();
        assert_eq!(e.confirmed(), 0);
        assert_eq!(e.bus_kind(), Kind::Invalid);
        assert!(s.run(w.write(&mut a, &s, &buf)).is_err());
    }
    assert!(s.run(Window::linear(0).read(&mut a, &s, &mut [])).is_err());
    assert_eq!(a.events.len(), 0);
    assert!(Window::linear(0).validate(usize::MAX).is_err());
    assert!(Window::fifo(0xf_ffff, 1).validate(usize::MAX).is_ok());
}
#[test]
fn one_command_checks_direction_and_extent() {
    let mut buf = [0; 16];
    let msg = Message::new(0xf_fff0, Data::Read(&mut buf)).unwrap();
    assert_eq!(msg.request().command(), Command::NativeRead);
    assert_eq!(msg.request().count(), 16);
    assert!(matches!(msg.into_data(), Data::Read(_)));
    assert_eq!(
        Message::new(1, Data::Write(&buf))
            .unwrap()
            .request()
            .command(),
        Command::NativeWrite
    );
    assert!(Message::new(0xf_fff1, Data::Write(&buf)).is_err());
    assert!(Message::new(0, Data::Write(&[])).is_err());
    assert!(Message::new(0, Data::Write(&[0; 17])).is_err());
}
#[test]
fn fifo_address_repeats_and_tail_is_exact() {
    let s = world();
    let mut a = Model::default();
    let base = 0xf_fff1;
    let f = Window::fifo(base, 15);
    let b = core::array::from_fn::<_, 35, _>(|i| i as u8);
    s.run(f.write(&mut a, &s, &b)).unwrap();
    let mut dst = [0; 35];
    s.run(f.read(&mut a, &s, &mut dst)).unwrap();
    assert_eq!(dst[..5], b[30..]);
    assert_eq!(dst[5..15], b[20..30]);
    assert_eq!(dst[..20], dst[15..]);
    assert_eq!(a.events.len(), 6);
    for (i, e) in a.events.iter().enumerate() {
        assert_eq!(e.request.address(), base);
        assert_eq!(e.request.count(), if i % 3 == 2 { 5 } else { 15 });
        assert_eq!(e.request.command().read(), i >= 3);
    }
}
#[test]
fn lost_completion_is_never_replayed() {
    let s = world();
    for delivered in [false, true] {
        let mut a = Model::default();
        a.inject(if delivered {
            Fault::After(1, Kind::Timeout)
        } else {
            Fault::Before(1, Kind::Timeout)
        });
        let e = s
            .run(Window::linear(64).write(&mut a, &s, &[1; 65]))
            .unwrap_err();
        assert_eq!(
            e,
            Error::Transport {
                confirmed: 16,
                cause: Kind::Timeout
            }
        );
        assert_eq!(a.events.len(), 2);
        assert_eq!(a.events[1].delivered.is_some(), delivered);
        assert_eq!(a.receiver.get(79), 1);
        assert_eq!(a.receiver.get(80), u8::from(delivered));
        assert_eq!(a.receiver.get(96), 0);
    }
}
#[test]
fn cancellation_during_second_command() {
    let s = world();
    let mut a = Model::new(Memory::default(), ModelConfig { latency: us(5) });
    let w = Window::linear(0x80);
    assert_eq!(s.run_within(us(7), w.write(&mut a, &s, &[0x55; 45])), None);
    assert_eq!(a.events.len(), 2);
    assert_eq!(a.events[1].returned, None);
    let mut dst = [0; 45];
    s.run(w.read(&mut a, &s, &mut dst)).unwrap();
    assert_eq!(dst[..16], [0x55; 16]);
    assert_eq!(dst[16..], [0; 29]);
}
#[test]
fn surprise_removal_at_every_command() {
    let s = world();
    for index in 0..33 {
        let mut a = Model::default();
        a.inject(Fault::Gone(index));
        let mut dst = [0xff; 522];
        let w = Window::linear(0x6900b);
        let e = s
            .run_within(us(1), w.read(&mut a, &s, &mut dst))
            .unwrap()
            .unwrap_err();
        assert_eq!(e.bus_kind(), Kind::Gone);
        assert_eq!(e.confirmed(), index * 16);
        assert_eq!(a.events.len(), index + 1);
        assert!(dst[..index * 16].iter().all(|&b| b == 0));
        assert!(dst[index * 16..].iter().all(|&b| b == 0xff));
        assert_eq!(
            s.run(w.write(&mut a, &s, &[1])).unwrap_err().bus_kind(),
            Kind::Gone
        );
    }
}
#[test]
fn transfer_is_send() {
    let mut bus = Model::default();
    let mut dst = [0; 128];
    let f = Window::linear(0).read(&mut bus, &NopHal, &mut dst);
    assert_send(&f);
    println!("Read {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn linear_round_trip(base in 0u32..0xf_ff00,bytes in prop::collection::vec(any::<u8>(),1..=256)){
        let s=world();
        let mut bus=Model::default();
        let w=Window::linear(base);
        s.run(w.write(&mut bus,&s,&bytes)).unwrap();
        let mut dst=vec![0;bytes.len()];
        s.run(w.read(&mut bus,&s,&mut dst)).unwrap();
        let n=bytes.len().div_ceil(16);
        prop_assert_eq!(bus.events.len(),2*n);
        for(i,e) in bus.events.iter().enumerate(){
            prop_assert_eq!(e.request.address(),base+((i%n)*16)as u32);
            prop_assert_eq!(e.returned,Some(Ok(())));
        }
        prop_assert_eq!(dst,bytes);
    }
    #[test]
    fn fifo_span(base in 0xf_ffd0u32..=0x10_0010,width in 0u8..=24,n in 0usize..1000){
        prop_assert_eq!(Window::fifo(base,width).validate(n).is_ok(),
            n>0 && (1..=16).contains(&width) && (base as usize)+n.min(width as usize)<=0x10_0000);
    }
}
