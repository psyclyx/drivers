//! Wired feedback and verified return to a fixed contract.
#![forbid(unsafe_code)]
use charger::Input;
use google_cpm::{Controller, State};
use google_cpm_model::{Rig, TEST, check, request};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut rig = Rig::default();
    let mut c = Controller::new(TEST).unwrap();
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    for _ in 0..3 {
        let r = request(h.now(), Input::Usb);
        let u = h.run(rig.bind().service(&mut c, &h, r)).unwrap();
        println!("{:?} {:?} {:?}", h.now(), u.state, u.point);
        if let Some(next) = u.next {
            h.advance(next.since(h.now()));
        }
    }
    assert_eq!(c.state(), State::Complete);
    h.run(rig.bind().stop(&mut c, &h)).unwrap();
    check(&rig.log.actions).unwrap();
}
