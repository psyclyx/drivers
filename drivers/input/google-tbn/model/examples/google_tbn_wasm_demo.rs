//! A coprocessor wake followed by two nested users of one interface.
use google_tbn::{Config, Controller, Demand, Gesture, Owner};
use google_tbn::{
    lptw::{Area, Timing, Watcher},
    panel::Active,
};
use google_tbn_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut fw = Model::new(Owner::Hub);
    let mut c = Controller::new(Config {
        capacity: 2,
        ..Config::LINUX
    })
    .unwrap();
    let panel = c.register().unwrap();
    let pen = c.register().unwrap();
    c.handoff(&sim, Owner::Hub).unwrap();
    fw.gesture(Gesture {
        id: 9,
        status: 0,
        x: 21,
        y: 72,
        major: 9,
        minor: 3,
        angle: -8,
    });
    let mut w = Watcher::new(
        Area {
            min_x: 10,
            max_x: 30,
            min_y: 61,
            max_y: 82,
        },
        Timing::LINUX,
    )
    .unwrap();
    let grant = sim
        .run(c.change(&mut fw, &sim, Demand::Acquire(panel), |g| {
            let notice = w.gesture(g).unwrap();
            assert!(notice.down);
            println!("wake at {}, {}", g.x, g.y);
        }))
        .unwrap();
    assert!(grant.woke);
    let now = sim.now();
    assert_eq!(
        w.arm(
            Active {
                claimed_at: now,
                grant,
                asserted: false
            },
            now
        ),
        None
    );
    let mut frame = touch::Frame::default();
    for (slot, x) in [(0, 60), (3, 22)] {
        assert!(frame.insert(
            slot,
            touch::Contact {
                x,
                y: 71,
                ..touch::Contact::default()
            }
        ));
    }
    assert_eq!(w.frame(&mut frame, now, |_| panic!()), None);
    assert_eq!(frame.active(), 1);
    println!("Tracking wake contact in slot {}", w.tracked().unwrap());
    assert!(!w.reset().unwrap().down);
    for change in [
        Demand::Acquire(pen),
        Demand::Release(panel),
        Demand::Release(pen),
    ] {
        sim.run(c.change(&mut fw, &sim, change, |_| panic!()))
            .unwrap();
    }
    c.stop(&sim).unwrap();
    assert_eq!(fw.owner, Owner::Hub);
    assert_eq!(fw.requests.len(), 2);
    println!(
        "four user changes completed in {} handshakes",
        fw.requests.len()
    );
}
