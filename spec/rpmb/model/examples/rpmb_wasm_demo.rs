//! UFS and eMMC message order with a noncryptographic test provider.
use rpmb::{Frame, Geometry, Phase, Plan};
use rpmb_model::{ModelConfig, Target, fixture_tag};

fn main() {
    for geometry in [Geometry::emmc(1, false), Geometry::ufs(0, 512, 8)] {
        let mut target = Target::new(ModelConfig {
            geometry,
            counter: 1,
        });
        target.set_provider(fixture_tag);
        let mut write = Frame::write(7, 1, 1, &[0x59; 256]);
        write.set_mac(&fixture_tag(core::slice::from_ref(&write)));
        for request in [write, Frame::read(geometry.medium, 7, 1, [19; 16])] {
            let mut response = [Frame::EMPTY];
            let plan = Plan::new(geometry, core::slice::from_ref(&request), 1).unwrap();
            for step in plan.steps() {
                match step.phase {
                    Phase::Request => assert!(target.send(&request.0, step.reliable)),
                    Phase::Result => assert!(target.send(&Frame::RESULT.0, false)),
                    Phase::Response => assert!(target.receive(&mut response[0].0)),
                }
            }
            let result = plan.verify(&response, |f, m| fixture_tag(f) == *m).unwrap();
            if result.counter.is_none() {
                assert_eq!(response[0].data(), &[0x59; 256]);
            }
        }
        println!(
            "{:?} wrote and read block 7, model counter {}",
            geometry.medium,
            target.counter()
        );
    }
}
