//! Page addressing and one-command limits.
use hw::{NopHal, error::Kind};
use proptest::prelude::*;
use spmi::{Peripheral, fits};
use spmi_model::{Ram, TargetBus};
proptest! {
    #[test]
    fn span(sid in any::<u8>(),page in any::<u8>(),offset in any::<u8>(),length in 0usize..20){
        let id=Peripheral::new(sid,page);
        prop_assert_eq!(id.is_some(),sid<16);
        if let Some(p)=id{
            prop_assert_eq!(p.id(),u16::from_be_bytes([sid,page]));
            prop_assert_eq!(p.address(offset),u16::from_be_bytes([page,offset]));
        }
        prop_assert_eq!(fits(offset,length), (1..=8).contains(&length)&&offset as usize+length<=256);
    }
}
#[test]
fn commands() {
    let p = Peripheral::new(2, 0xd).unwrap();
    let mut bus = TargetBus::default().with(p, Ram::default());
    let sim = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    sim.run(async {
        p.write(&mut bus, &NopHal, 254, &[0x71, 0xff])
            .await
            .unwrap();
        p.update(&mut bus, &NopHal, 254, 0x3f, 0x82).await.unwrap();
        assert_eq!(p.byte(&mut bus, &NopHal, 254).await, Ok(0x42));
        assert_eq!(p.byte(&mut bus, &NopHal, 255).await, Ok(255));
        assert_eq!(
            p.write(&mut bus, &NopHal, 255, &[1, 2]).await,
            Err(Kind::Invalid)
        );
        bus.inject(Kind::Gone);
        assert_eq!(p.byte(&mut bus, &NopHal, 0).await, Err(Kind::Gone));
    });
}

proptest::proptest! {
#[test]
fn line_modes(old in proptest::array::uniform3(proptest::prelude::any::<u8>()),bit in 0..8u8){
for (flags,mode) in [(1,[true,true,false]),(2,[true,false,true]),(3,[true,true,true]),(4,[false,true,false]),(8,[false,false,true])]{
let out=spmi::irq::sense(old,bit,hw::irq::Trigger::from_flags(flags).unwrap());
for i in 0..3{
let mask=1<<bit;
assert_eq!(out[i],(old[i]&!mask) | if mode[i] {mask} else {0});
}
}
}
}

#[test]
fn revision() {
    let p = Peripheral::new(3, 1).unwrap();
    let mut page = Ram::default();
    page.0[..6].copy_from_slice(&[0, 1, 2, 3, 0x51, 0x31]);
    let mut b = TargetBus::default().with(p, page);
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let revision = s.run(spmi::Revision::read(&mut b, &s, p)).unwrap();
    assert_eq!(revision.rev, [0, 1, 2, 3]);
    assert_eq!((revision.kind, revision.subtype), (0x51, 0x31));
}

#[test]
fn verified_fields() {
    let p = Peripheral::new(3, 2).unwrap();
    let mut b = TargetBus::default().with(p, Ram::default());
    let h = NopHal::new();
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    assert_eq!(
        s.run(p.update_checked(&mut b, &h, 42, 0x7e, 0xff)),
        Ok(true)
    );
    assert_eq!(b.log.len(), 3);
    assert_eq!(b.log[2].3, [0x7e]);
    assert_eq!(
        s.run(p.update_checked(&mut b, &h, 42, 0x02, 0x02)),
        Ok(true)
    );
    assert_eq!(b.log.len(), 4);
}

#[test]
fn readback_and_disappearance() {
    use spmi_model::{Injection, Page};
    let p = Peripheral::new(3, 13).unwrap();
    let mut page = Page::default();
    page[4] = 0x81;
    page.inject(Injection::Ignore(4));
    let mut b = TargetBus::default().with(p, page);
    let h = NopHal::new();
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    assert_eq!(s.run(p.update_checked(&mut b, &h, 4, 0x01, 0)), Ok(false));
    assert_eq!(b.target::<Page>(p).unwrap()[4], 0x81);
    b.target::<Page>(p)
        .unwrap()
        .inject(Injection::Read(4, Kind::Device));
    assert_eq!(
        s.run(p.update_checked(&mut b, &h, 4, 0x01, 0)),
        Err(Kind::Device)
    );
    assert_eq!(s.run(p.update_checked(&mut b, &h, 4, 0x01, 0)), Ok(true));
    b.target::<Page>(p).unwrap().vanish();
    assert_eq!(s.run(p.byte(&mut b, &h, 4)), Err(Kind::Gone));
}

#[test]
fn interrupted_completion() {
    use core::{pin::pin, task::Poll};
    use hw::exec::step;
    let page = Peripheral::new(1, 2).unwrap();
    let mut bus = TargetBus::default().with(page, Ram::default());
    bus.inject(Kind::Timeout);
    let mut paused = spmi_model::PauseAfter::new(bus, 2);
    assert_eq!(
        step(pin!(page.byte(&mut paused, &NopHal, 0))),
        Poll::Ready(Err(Kind::Timeout))
    );
    assert_eq!(
        step(pin!(page.byte(&mut paused, &NopHal, 0))),
        Poll::Ready(Ok(0))
    );
    assert!(step(pin!(page.write(&mut paused, &NopHal, 0, &[123]))).is_pending());
    assert_eq!(
        step(pin!(page.byte(&mut paused, &NopHal, 0))),
        Poll::Ready(Ok(123))
    );
    assert_eq!(paused.into_inner().log.len(), 3);
}
