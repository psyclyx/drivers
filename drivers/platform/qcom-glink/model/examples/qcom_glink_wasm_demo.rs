//! A fragmented GLINK exchange through real IPCC and SMEM drivers.
use qcom_glink::{Channel, Config, Name, Slot};
use qcom_glink_model::{ModelConfig, Shared};
fn main() {
    let cfg = Config {
        fifo: 512,
        fragment: 32,
        ..Config::LINUX
    };
    let mut w = Shared::new(ModelConfig::default(), cfg);
    let mut storage = [0; 160];
    let mut stage = [0; 144];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [Channel::<8>::new(Name::new(b"echo").unwrap(), &mut slots)
        .unwrap()
        .with_staging(&mut stage)];
    let mut c = w.begin(&mut channels);
    w.connect(&mut c, 0);
    let mem = w.memory.memory().unwrap();
    let mut port = c.port(&w.s, mem, 0).unwrap();
    assert!(ipc::Packet::try_send(&mut port, &[3; 145]).unwrap());
    w.s.run(c.flush(&w.s, mem, 0)).unwrap();
    let mut port = c.port(&w.s, mem, 0).unwrap();
    let mut response = [0; 145];
    assert_eq!(
        w.s.run(ipc::recv(&mut port, &w.s, &mut response, cfg.timeouts.send)),
        Ok(145)
    );
    assert_eq!(response, [3; 145]);
    w.s.run(c.close(&w.s, mem, 0)).unwrap();
    c.stop(&w.s).unwrap();
    println!("GLINK SMEM handshake, fragmented echo and close passed");
}
