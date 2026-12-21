//! Authenticate a synthetic image in the simulator, then shut it down.
use hw::{DmaBuffer, time::ms};
use mdt::Segment;
use qcom_pas::{
    Buffers, Config, Controller, Ports, Signals, State, Stop,
    imem::{BYTES, Name, Table},
};
use qcom_pas_model::{Firmware, Model, Power, imem};
use scm::service::Pas;
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(imem::Model::new(1), DMA_BASE);
    let cfg = Config::firmware(Pas(77));
    let mem = Buffers {
        image: sim.alloc(4096, 4096),
        metadata: sim.alloc(4096, 4096),
        assignment: None,
        extra: &mut [],
    };
    let firmware = Firmware::new(0, true, b"test", 60);
    let mut slots = [Segment::EMPTY];
    let plan = firmware.plan(mem.image.bus_addr().0, &mut slots);
    let mut controller = Controller::new(mem, cfg).unwrap();
    let mut table = Table::new(sim.mmio(), BYTES).unwrap();
    table.start(&sim).unwrap();
    controller
        .publish_record(&sim, &mut table, Name::new(b"demo").unwrap(), plan)
        .unwrap();
    let mut ports = Ports {
        secure: &mut Model::new(&sim, cfg.pas, plan),
        power: &mut Power::default(),
        sideband: &mut Signals::default(),
    };
    sim.run_within(ms(100), async {
        assert!(controller.supported(ports.secure, &sim).await.unwrap());
        controller.boot(&mut ports, &sim, plan).await.unwrap();
        assert_eq!(controller.state(), State::Running);
        println!(
            "ready, {} bytes in the primary region",
            controller.region().unwrap().size
        );
        controller
            .shutdown(&mut ports, &sim, Stop::Immediate)
            .await
            .unwrap();
    })
    .unwrap();
    controller.clear_record(&sim, &mut table).unwrap();
    let memory = controller.into_buffers().ok().unwrap();
    assert_eq!(memory.image.read_u32_le(0), u32::from_le_bytes(*b"test"));
    assert_eq!(memory.image.read_u32_le(4), 0);
}
