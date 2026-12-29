//! The secure processor finds its FIFOs through two registers.
mod common;
use common::{channel, fast};
use qcom_glink::{
    ChannelState, Error, Fault, Slot, State,
    memory::{DESCRIPTORS, SPSS_SIZE},
};
use qcom_glink_model::{ModelConfig, Shared, shared::SPSS_TARGET};
use sim::DMA_BASE;

fn cursors(w: &mut Shared) -> [u32; 6] {
    let item =
        w.s.run(w.memory.get(&w.s, SPSS_TARGET, DESCRIPTORS))
            .unwrap()
            .unwrap();
    assert_eq!(item.len(), SPSS_SIZE);
    w.s.with_bus(|b| {
        let at = &b.region(DMA_BASE)[item.offset()..];
        core::array::from_fn(|i| u32::from_le_bytes(at[i * 4..i * 4 + 4].try_into().unwrap()))
    })
}
#[test]
fn traffic_and_restart() {
    let mut w = Shared::with_spss(ModelConfig::default(), fast());
    let mut storage = [0; 256];
    let mut stage = [0; 200];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"sp_kernel", &mut slots).with_staging(&mut stage)];
    let mut c = w.begin_spss(&mut channels);
    assert_eq!(w.s.run(c.discover(&w.s, &mut w.memory)), Ok(true));
    w.connect(&mut c, 0);
    // Enough to go around both FIFOs.
    for round in 0..40u8 {
        let mut port = c.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
        let bound = fast().timeouts.send;
        let mut got = [0; 256];
        w.s.run(ipc::send(&mut port, &w.s, &[round; 200], bound))
            .unwrap();
        assert_eq!(
            w.s.run(ipc::recv(&mut port, &w.s, &mut got, bound)),
            Ok(200)
        );
        assert_eq!(got[..200], [round; 200]);
        w.drain(&mut c);
    }
    let [tx_tail, tx_head, tx_size, rx_tail, rx_head, rx_size] = cursors(&mut w);
    assert_eq!((tx_tail, rx_tail), (tx_head, rx_head));
    assert_eq!((tx_size, rx_size), (2048, 2048));
    assert!(tx_head != 0 && rx_head != 0);
    w.s.run(c.close(&w.s, w.memory.memory().unwrap(), 0))
        .unwrap();
    c.stop(&w.s).unwrap();
    assert_eq!(c.channel(0).unwrap().state(), ChannelState::Closed);
    w.s.run(c.rewind_spss(&w.s, &mut w.memory, SPSS_TARGET))
        .unwrap();
    assert_eq!(cursors(&mut w), [0, 0, 2048, 0, 0, 2048]);
}
#[test]
fn item_of_another_size() {
    let mut w = Shared::with_spss(ModelConfig::default(), fast());
    w.s.run(w.memory.allocate(&w.s, SPSS_TARGET, DESCRIPTORS, 32))
        .unwrap();
    let mut storage = [0; 64];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"sp_kernel", &mut slots)];
    let mut c = qcom_glink::Controller::new(w.bell(), fast(), &mut channels).unwrap();
    let at = hw::Window::new(w.s.mmio(), qcom_glink_model::SPSS_BASE);
    let r = w.s.run(c.start_spss(&w.s, &mut w.memory, SPSS_TARGET, &at));
    assert!(matches!(r, Err(Error::Device(Fault::Smem(_)))), "{r:?}");
    assert_eq!(c.state(), State::Attached);
    assert_eq!(
        w.s.run(c.rewind_spss(&w.s, &mut w.memory, SPSS_TARGET)),
        Err(Error::Device(Fault::Geometry))
    );
}
