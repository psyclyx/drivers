//! Host registration and one simulated firmware result.
use hw::DmaBuffer;
use qcom_memdump::{Config, Controller, Record, regs, wire};
use qcom_memdump_model::{Model, provider};
use sim::{DMA_BASE, Sim};
fn main() {
    const RECORDS: [Record<'static>; 2] = [
        Record {
            id: 0x160,
            name: "sample",
            bytes: 64,
        },
        Record {
            id: wire::CPUSS,
            name: "cpu",
            bytes: 512,
        },
    ];
    const CFG: Config<'static> = Config {
        imem_bytes: regs::WINDOW,
        records: &RECORDS,
    };
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(
        s.mmio(),
        s.alloc(wire::required(&RECORDS).unwrap(), 4096),
        CFG,
    )
    .map_err(|e| e.0)
    .unwrap();
    let mut op = provider(&s);
    c.prepare(&s).unwrap();
    s.run(c.start(&s, &mut op)).unwrap();
    let slot = c.slot(0).unwrap();
    s.with_device(|d, cx| assert!(d.valid() && d.capture(cx, 0, b"sample")));
    s.run(c.stop(&s, &mut op)).unwrap();
    let mut result = [0; 6];
    c.into_buffer()
        .ok()
        .unwrap()
        .read_bytes(slot.offset, &mut result);
    assert_eq!(&result, b"sample");
    println!("Registered {} firmware records", RECORDS.len());
}
