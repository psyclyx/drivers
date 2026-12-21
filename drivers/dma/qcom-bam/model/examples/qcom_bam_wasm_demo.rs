//! Execute command writes, register readback and stream data above 4 GiB.
use dma::bam::{Command, Descriptor, Flags, Pipe};
use hw::{BusAddr, DmaBuffer, Segment};
use qcom_bam::{Buffer, Config, Controller, Layout};
use qcom_bam_model::{BamModel, ModelConfig, Peripheral};
use sim::Sim;

fn main() {
    let s = Sim::new(
        BamModel::new(ModelConfig::default(), Peripheral::default()),
        BusAddr(1 << 32),
    );
    let mut slots = [[Descriptor::EMPTY; 8]; 2];
    let buffers = slots
        .each_mut()
        .map(|shadow| Buffer::new(s.alloc(64, 8), shadow));
    let cfg = Config {
        dma_bits: 36,
        ..Config::local(Layout::V1_7, 0, 0, 1)
    };
    let mut c = Controller::new(s.mmio(), buffers, cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut mem = s.alloc(64, 16);
    let readback = Command::read(0x80, mem.bus_addr().offset(32)).unwrap();
    mem.write_bytes(0, &Command::write(0x80, 0x42, 255).encode());
    mem.write_bytes(16, &readback.encode());
    mem.write_bytes(36, b"stream");
    mem.sync_for_device(0, 42);
    let list = [
        Descriptor::new(Segment::new(mem.bus_addr(), 32), Flags::CMD),
        Descriptor::new(
            Segment::new(mem.bus_addr().offset(36), 6),
            Flags::INT | Flags::EOT,
        ),
    ];
    c.submit(&s, Pipe::Consumer, &list).unwrap();
    s.run(c.drain(&s, Pipe::Consumer)).unwrap();
    for d in list {
        assert_eq!(c.poll(&s, Pipe::Consumer).unwrap().unwrap().descriptor, d);
    }
    mem.sync_for_cpu(32, 4);
    let reg = mem.read_u32_le(32);
    assert_eq!(reg, 0x42);
    s.with_device(|m, _| {
        assert_eq!(m.target.received[0].data, b"stream");
        println!("{} descriptors, register value {reg:#x}", m.processed);
    });
    s.run(c.stop(&s)).unwrap();
}
