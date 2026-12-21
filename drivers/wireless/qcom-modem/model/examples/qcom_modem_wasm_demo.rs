//! Exercise one modeled voice client without a live network.
use qcom_modem::{Controller, Step, Timeouts, accepted};
use qcom_modem_model::{Calls, Model, Order};
use qmi::voice::{self, extended::VOIP};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut client = Controller::new(
        qcom_modem::Calls::default(),
        [0; 128],
        [0; 512],
        Timeouts::LINUX,
    )
    .unwrap();
    let mut peer = Model::<Calls>::default();
    s.run(async {
        let reports = voice::Indications {
            calls: Some(true),
            ..Default::default()
        };
        let reply = client
            .execute(&mut peer, &s, voice::Register, reports, &mut |_| {})
            .await
            .unwrap();
        accepted(reply).unwrap();
        let id = peer.incoming(VOIP).unwrap();
        assert_eq!(
            client.step(&mut peer, &s, &mut |_| {}).unwrap(),
            Step::Notice
        );
        assert_eq!(
            client.device().call(id).unwrap().state,
            voice::state::INCOMING
        );
        peer.order = Order::Early;
        let reply = client
            .execute(&mut peer, &s, voice::Answer, voice::Id { id }, &mut |_| {})
            .await
            .unwrap();
        accepted(reply).unwrap();
        assert_eq!(
            client.device().call(id).unwrap().state,
            voice::state::ACTIVE
        );
        let reply = client
            .execute(&mut peer, &s, voice::End, voice::Id { id }, &mut |_| {})
            .await
            .unwrap();
        accepted(reply).unwrap();
        assert_eq!(
            client.step(&mut peer, &s, &mut |_| {}).unwrap(),
            Step::Notice
        );
        assert_eq!(client.device().ended().unwrap().id, id);
        client.stop(&s).unwrap();
        println!("Synthetic call {id} answered and released");
    });
}
