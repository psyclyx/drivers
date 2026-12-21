//! Remove IPA and GSI together while connecting and cycling the bridge.
//! The base AP startup and shutdown have their own independent sweeps.
use super::{External, link, peer, pipes};
use hw::{Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_gsi::{self as gsi, QueueState, Slot};
use qcom_ipa::{Buffer, Controller, Error, Result};
use qcom_ipa_model::{GSI, SRAM, fixture as f};

fn run(plan: &Removal) -> (u64, Result<()>) {
    let pipes = pipes();
    let s = f::system(&pipes);
    let map = Faulty::new(s.mmio(), plan);
    let mut cfg = f::config(&pipes);
    cfg.delay = qcom_ipa::Delay::UsbFlow;
    let mut c = Controller::new(&map, Window::new(&map, SRAM), cfg).unwrap();
    let mut g = gsi::Controller::new(Window::new(&map, GSI), gsi::Config::LINUX);
    c.configure(&s).unwrap();
    s.run(g.handoff(&s)).unwrap();
    s.run(c.wait_uc(&s)).unwrap();
    c.handoff(&s, &g).unwrap();
    let mut slots = [Slot::new(); 16];
    let _cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let _lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let first = plan.accesses();
    let mut up = External::new(&c, f::UP, link(pipes[2]), peer(true)).unwrap();
    let mut down = External::new(&c, f::DOWN, link(pipes[3]), peer(false)).unwrap();
    let outcome = s
        .run_within(ms(100), async {
            for ext in [&mut up, &mut down] {
                ext.connect(&s, &c, &mut g).await?;
                ext.resource(&mut g, 3)?;
                ext.start(&s, &c, &mut g).await?;
            }
            up.offline(&s, &c, &mut g).await?;
            down.stop(&s, &c, &mut g).await?;
            up.release(&s, &mut g).await?;
            down.release(&s, &mut g).await
        })
        .expect("bounded USB bridge teardown");
    if outcome.is_ok() {
        let trace = s.records();
        assert_eq!(audit::fences(&trace, f::MAP).next(), None);
        assert_eq!(audit::sync(&trace, f::MAP).next(), None);
    }
    // Confirm loss of both engines before discarding any outstanding leases.
    s.with_device(|m, _| m.vanish());
    c.lost(&s);
    g.lost(&s);
    for ext in [&mut up, &mut down] {
        ext.lost(&s);
        assert_eq!(ext.state(), QueueState::Released);
        assert!(ext.pending().is_none());
    }
    (first, outcome)
}

#[test]
fn removal_across_both_register_windows_including_primary_flow_ack() {
    let full = Removal::after(u64::MAX);
    let (first, result) = run(&full);
    result.unwrap();
    let count = full.accesses() - first;
    println!("USB bridge sweep over {count} IPA + GSI accesses");
    assert!(count > 100);
    for n in 0..=count {
        let cut = Removal::after(first + n);
        let (from, outcome) = run(&cut);
        assert_eq!(from, first);
        match outcome {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "after {n}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {n}"),
        }
    }
}
