//! Activate a packet session, inspect the IP lease and release the handle.
use qcom_wds::{Binding, Config, Controller, Data, Family, Timeouts};
use qcom_wds_model::{Modem, Peer};
use qmi::wds::StartSettings;
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let data = Data::new(Config {
        binding: Binding::Implicit,
        family: Family::V6,
        subscription: None,
    })
    .unwrap();
    let mut client = Controller::new(data, [0; 128], [0; 384], Timeouts::LINUX).unwrap();
    let mut port = Peer::new(Modem::default(), 384);
    s.run(async {
        client.configure(&mut port, &s, &mut |_| {}).await.unwrap();
        let handle = client
            .activate(&mut port, &s, StartSettings::default(), &mut |_| {})
            .await
            .unwrap();
        let ip = client
            .refresh(&mut port, &s, &mut |_| {})
            .await
            .unwrap()
            .unwrap();
        println!(
            "Packet service handle {handle} uses {:?} with MTU {}",
            ip.family(),
            ip.mtu().unwrap()
        );
        client
            .deactivate(&mut port, &s, None, &mut |_| {})
            .await
            .unwrap();
        client.stop(&s).unwrap();
    });
}
