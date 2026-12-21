//! Register a communication pool and exercise both DMA directions.
use hw::{DmaBuffer, time::ms};
use qtee_shmbridge::{Config, Controller, Entry, Slot};
use qtee_shmbridge_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut firmware = Model::default();
    let mut entries = [Entry::EMPTY];
    let mut slots = [Slot::EMPTY; 2];
    let mut c =
        Controller::new(s.alloc(8192, 4096), &mut slots, &mut entries, Config::LINUX).unwrap();
    s.run_within(ms(100), async {
        c.start(&mut firmware, &s).await.unwrap();
        let lease = c.allocate(&s, 24).unwrap();
        c.view(lease).unwrap().write_u32_le(0, 23);
        c.flush(&s, lease).unwrap();
        s.with_bus(|bus| {
            let mut data = [0; 4];
            firmware.read(bus, lease.bus_addr(), &mut data);
            assert_eq!(u32::from_le_bytes(data), 23);
            firmware.write(bus, lease.bus_addr().offset(4), &42u32.to_le_bytes());
        });
        c.invalidate(&s, lease).unwrap();
        assert_eq!(c.view(lease).unwrap().read_u32_le(4), 42);
        c.free(&s, lease).unwrap();
        c.stop(&mut firmware, &s).await.unwrap();
    })
    .unwrap();
    assert_eq!(firmware.records.len(), 0);
    println!("Bridge round trip and clean release");
}
