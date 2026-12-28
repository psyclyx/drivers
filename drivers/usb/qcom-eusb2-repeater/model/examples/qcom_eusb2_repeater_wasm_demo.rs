//! Set the repeater up as a device, then as a host.
use qcom_eusb2_repeater::{Controller, Role};
use qcom_eusb2_repeater_model::{DEVICE_CELLS, HOST_CELLS, PAGE, Repeater, bus, config, tunes};
fn main() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let (device, host) = (tunes(DEVICE_CELLS), tunes(HOST_CELLS));
    let mut c = Controller::new(config(&device, &host));
    for role in [Role::Device, Role::Host] {
        let got = s.run(c.start(&mut b, &s, role)).unwrap();
        let squelch = b.target::<Repeater>(PAGE).unwrap().page[0x54];
        println!(
            "{role:?}: revision {}, ready {}, squelch {squelch}",
            got.revision, got.ready
        );
    }
    s.run(c.stop(&mut b, &s)).unwrap();
}
