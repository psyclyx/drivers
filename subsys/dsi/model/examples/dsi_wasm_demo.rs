//! Set brightness and read it back over DCS.
use dsi::dcs;
use dsi_model::{CLIENT, bus};
fn main() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let mut data = [0; 2];
    h.run(CLIENT.brightness(&mut b, &h, 400)).unwrap();
    assert_eq!(
        h.run(CLIENT.read(&mut b, &h, dcs::READ_BRIGHTNESS, &mut data)),
        Ok(2)
    );
    assert_eq!(u16::from_be_bytes(data), 400);
    println!("DCS brightness {}", u16::from_be_bytes(data));
}
