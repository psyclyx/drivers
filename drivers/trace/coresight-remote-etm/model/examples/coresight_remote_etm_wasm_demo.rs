//! Enable and stop a remote source over a dedicated QMI endpoint.
use coresight_remote_etm::{Action, Controller, LINUX, State};
use coresight_remote_etm_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let mut c = Controller::new(2, LINUX).unwrap();
    let h = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut p = Model::default();
    c.bind(
        &h,
        qrtr::Server {
            address: qrtr::Address::new(4, 0x1001),
            service: c.service(),
        },
    )
    .unwrap();
    for action in [Action::Start, Action::Stop] {
        h.run_within(hw::time::ms(100), c.execute(&mut p, &h, action))
            .unwrap()
            .unwrap();
    }
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(p.peer.service.changes, [true, false]);
    println!("Remote QMI actions {:?}", p.peer.service.changes);
}
