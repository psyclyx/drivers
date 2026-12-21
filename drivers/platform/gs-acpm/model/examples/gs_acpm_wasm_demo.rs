//! Use an ACPM service across a mailbox and shared SRAM.
use gs_acpm::framework::{Output, priority};
use gs_acpm_model::{CONFIG, Firmware, bind};
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Firmware::default(), DMA_BASE);
    let mut ipc = bind(sim.mmio(), CONFIG).unwrap();
    let mask = ipc.start(&sim).unwrap();
    let mut ch = ipc.channel::<4, _>(3, &sim).unwrap();
    let value = sim
        .run(priority(
            &mut ch,
            &sim,
            Output::Log,
            Some(0xface_cafe_1234_5678),
        ))
        .unwrap();
    assert_eq!(value, 0xface_cafe_1234_5678);
    ipc.stop(&sim).unwrap();
    println!("ACPM channels {mask:#x}, response {value:#x}");
}
