//! Run a complete restart with remote monitors and a surviving edge.
use hw::time::ms;
use qcom_ssr::{
    Action, CleanupClient, Controller, Demand, Node, Protocol, Request, Route, Sysmon, Timeouts,
};
use qcom_ssr_model::{Model, Service};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut nodes = [
        Node::new(b"first", None, Some(Protocol::Ssctl), true),
        Node::new(b"peer", None, Some(Protocol::Ssctl), true),
    ];
    let routes = [Route {
        source: 0,
        peer: 1,
        label: b"remote",
    }];
    let mut dispatcher = Controller::new(&mut nodes, &routes).unwrap();
    let mut clients = [0; 2].map(|_| Sysmon::new(Protocol::Ssctl, Timeouts::LINUX).unwrap());
    let mut monitors = [0; 2].map(|_| Model::new(Service::Ssctl));
    let mut cleanup = CleanupClient::new(Timeouts::LINUX.cleanup);
    let mut edge = Model::new(Service::Cleanup);
    let mut powered = true;
    sim.run_within(ms(100), async {
        dispatcher.begin(&sim, Demand::Crash(0)).unwrap();
        while let Some(task) = dispatcher.next(&sim).unwrap() {
            println!("member {} {:?}", task.subject, task.action);
            match task.action {
                Action::Event { peer, event, .. } => {
                    clients[peer]
                        .execute(&mut monitors[peer], &sim, Request::Event(event))
                        .await
                        .unwrap();
                }
                Action::Cleanup { label, .. } => {
                    cleanup.execute(&mut edge, &sim, label).await.unwrap();
                }
                Action::Stop { .. } => powered = false,
                Action::Boot => {
                    assert!(!powered);
                    powered = true;
                }
                Action::Release | Action::Dump => assert!(!powered),
                Action::Local(_) => (),
                Action::Shutdown => panic!(),
            }
            dispatcher.complete(task.ticket).unwrap();
        }
    })
    .unwrap();
    assert!(powered && dispatcher.node(0).unwrap().online());
    assert_eq!(monitors[1].requests.len(), 4);
    assert_eq!(edge.requests.len(), 1);
}
