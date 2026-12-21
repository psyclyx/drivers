//! Both CCI masters submit independently on the same register bank.

use hw::time::us;
use i2c::{Addr, Client};
use i2c_model::Eeprom;
use qcom_cci::{
    Config, Controller,
    Master::{M0, M1},
    Operation, Speed, SyncPoint, Timing, Write,
};
use qcom_cci_model::{CciModel, ModelConfig};
use sim::{DMA_BASE, Sim};

fn main() -> qcom_cci::Result<()> {
    let model = ModelConfig::default();
    let clock = model.source_hz;
    let mut device = CciModel::new(model);
    let target = Addr::new(0x32);
    device.bus_mut(M0).attach(target, Eeprom::default());
    device
        .bus_mut(M1)
        .attach(target, Eeprom::from_fn(|offset| offset ^ 0xa5));
    let sim = Sim::new(device, DMA_BASE);
    let cfg = Config::new(
        clock,
        [
            Timing::linux(clock, Speed::Standard),
            Timing::linux(clock, Speed::Fast),
        ],
    );
    let mut c = Controller::new(sim.mmio(), cfg)?;
    sim.run(c.start(&sim))?;
    let writes = [Write {
        data: &[8, 0x12, 0x34],
        delay_us: 10,
    }];
    let sync = Some(SyncPoint {
        csid: 0,
        cid: 1,
        line: 42,
    });
    c.submit(
        M0,
        target,
        Operation::Batch {
            writes: &writes,
            sync,
        },
    )?;
    let mut bytes = [0; 512];
    c.submit(
        M1,
        target,
        Operation::Read {
            prefix: &[0],
            len: bytes.len(),
        },
    )?;
    sim.tick();
    sim.with_device(|m, _| assert_eq!(m.line(0, 1, 42), 1));
    sim.advance(us(1));
    sim.run(c.wait(&sim, M1, &mut bytes))?;
    sim.run(c.wait(&sim, M0, &mut []))?;
    let mut value = [0; 2];
    sim.run(Client::new(target).write_read(&mut c.port(M0), &sim, &[8], &mut value))?;
    assert_eq!(value, [0x12, 0x34]);
    assert!(bytes.iter().enumerate().all(|(i, &v)| v == i as u8 ^ 0xa5));
    println!(
        "CCI wrote {value:02x?} at a line event and read {} bytes on the second master",
        bytes.len()
    );
    sim.run(c.stop(&sim))
}
