//! Transport replacement between short-lived GLINK leases.
use ipc_model::Boot;
use qcom_rpm::{Config, Controller, Error, SleepSlot};
use qcom_rpm_model::{CONFIG, Firmware};
use rpm::{Resource, Set, Vote, sleep::Votes};
use sim::{DMA_BASE, FlatRegs, Sim};

const DEFER: Config = Config {
    defer_sleep: true,
    ..CONFIG
};
const BUS: Resource = Resource::new(*b"busa", 1);
const RATE: Vote = Vote::word(u32::from_le_bytes(*b"KHz\0"), 19200);

#[test]
fn no_forwarding_after_restart() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut scratch = [0; 128];
    let mut table = [SleepSlot::<1>::EMPTY; 1];
    let mut c = Controller::new(DEFER, &mut scratch, &mut table).unwrap();
    let mut fw = Boot::new(Firmware::default(), 7);
    c.start(&s).unwrap();
    s.run(c.write(&mut fw, &s, Set::Sleep, BUS, &[RATE]))
        .unwrap();
    fw.generation = Some(8);
    assert_eq!(c.try_flush(&mut fw, 1), Err(Error::Gone));
    assert_eq!(fw.port.votes.sent.len(), 0);
    assert_eq!(c.deferred(), 1);
    assert!(!c.bus(&mut fw).available());
    assert_eq!(s.run(c.flush(&mut fw, &s)), Err(Error::Gone));
    c.after_reset(&s);
    c.start(&s).unwrap();
    assert!(c.bus(&mut fw).available());
    assert_eq!(c.deferred(), 0);
    s.run(c.write(&mut fw, &s, Set::Active, BUS, &[RATE]))
        .unwrap();
    assert_eq!(fw.port.votes.sent.len(), 1);
}
#[test]
fn late_ack_stays_with_the_original_boot() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut scratch = [0; 128];
    let mut c = Controller::<1>::new(CONFIG, &mut scratch, &mut []).unwrap();
    let mut fw = Boot::new(Firmware::default(), 19);
    c.start(&s).unwrap();
    let id = c.begin(Set::Active, BUS, &[RATE]).unwrap();
    assert!(c.submit(&mut fw).unwrap());
    assert_eq!(fw.port.replies.len(), 1);
    fw.generation = Some(20);
    assert_eq!(c.poll(&mut fw), Err(Error::Gone));
    assert_eq!(c.outstanding(), Some(id));
    assert_eq!(fw.port.replies.len(), 1);
}

#[test]
fn glink_restart_between_idle_vote_and_sleep() {
    use ipc::Packet;
    use probe::Removal;
    use qcom_rpm_model::link;
    let mut scratch = [0; 128];
    let mut table = [SleepSlot::<1>::EMPTY; 1];
    let mut ctl = Controller::new(DEFER, &mut scratch, &mut table).unwrap();
    let mut leases = 0;
    let (_, result) = link::boots(&Removal::after(u64::MAX), 2, async |port, s| {
        leases += 1;
        assert_eq!(port.generation(), Some(leases));
        if leases == 1 {
            ctl.start(s).unwrap();
            ctl.write(port, s, Set::Active, BUS, &[RATE]).await.unwrap();
            ctl.write(port, s, Set::Sleep, BUS, &[RATE]).await.unwrap();
            assert!(ctl.bus(port).available());
        } else {
            let before = s.records().len();
            assert!(!ctl.bus(port).available());
            assert_eq!(ctl.try_flush(port, 1), Err(Error::Gone));
            assert!(ctl.retired());
            assert_eq!(ctl.deferred(), 1);
            assert_eq!(s.records().len(), before);
            ctl.after_reset(s);
            ctl.start(s).unwrap();
            ctl.write(port, s, Set::Active, BUS, &[RATE]).await.unwrap();
            ctl.write(port, s, Set::Sleep, BUS, &[RATE]).await.unwrap();
            ctl.flush(port, s).await.unwrap();
            ctl.stop(s).unwrap();
        }
        Ok(())
    });
    result.unwrap();
    assert_eq!(leases, 2);
}

#[test]
fn unsent_vote_and_silent_endpoint_loss() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut scratch = [0; 128];
    let mut ctl = Controller::<1>::new(CONFIG, &mut scratch, &mut []).unwrap();
    let mut fw = Boot::new(Firmware::default(), 9);
    ctl.start(&s).unwrap();
    ctl.bind(&fw).unwrap();
    ctl.begin(Set::Active, BUS, &[RATE]).unwrap();
    fw.generation = None;
    assert_eq!(ctl.submit(&mut fw), Err(Error::Gone));
    ctl.cancel_unsent().unwrap();
    fw.generation = Some(9);
    assert_eq!(ctl.drain(&mut fw), Err(Error::Gone));
    assert_eq!(ctl.begin(Set::Active, BUS, &[RATE]), Err(Error::Gone));
    assert_eq!(ctl.stop(&s), Err(Error::Gone));
    ctl.after_reset(&s);
    ctl.start(&s).unwrap();
    fw.generation = None;
    fw.port.gone = true;
    assert_eq!(ctl.drain(&mut fw), Err(Error::Gone));
    fw.port.gone = false;
    assert!(!ctl.bus(&mut fw).available());
    assert_eq!(
        s.run(ctl.write(&mut fw, &s, Set::Active, BUS, &[RATE])),
        Err(Error::Gone)
    );
    assert_eq!(fw.port.votes.sent.len(), 0);
}

proptest::proptest! {
    #[test]
    fn changing_an_idle_lease_requires_recovery(
        old in proptest::option::of(proptest::prelude::any::<u64>()),
        next in proptest::option::of(proptest::prelude::any::<u64>()),
    ) {
        let mut scratch=[0;128];
        let mut ctl = Controller::<1>::new(CONFIG,&mut scratch,&mut []).unwrap();
        let mut fw = Boot { port:Firmware::default(),generation:old };
        let h=hw::NopHal;
        ctl.start(&h).unwrap();
        proptest::prop_assert!(ctl.bus(&mut fw).available());
        fw.generation=next;
        proptest::prop_assert_eq!(ctl.bus(&mut fw).available(),old==next);
        proptest::prop_assert_eq!(ctl.retired(),old!=next);
        proptest::prop_assert_eq!(ctl.try_flush(&mut fw,0),if old==next {Ok(0)} else {Err(Error::Gone)});
        ctl.after_reset(&h);
        ctl.start(&h).unwrap();
        proptest::prop_assert!(ctl.bus(&mut fw).available());
    }
}
