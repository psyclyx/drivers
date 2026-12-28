//! Encode one buffer and scale it once.
use hw::DmaBuffer;
use qcom_jpeg::{Block, Buffers, Controller, Program, Timeouts};
use qcom_jpeg_model::{JpegModel, ModelConfig};
use sim::{DMA_BASE, Sim};

fn main() {
    for block in [Block::Encoder, Block::Dma] {
        let s = Sim::new(JpegModel::new(block, ModelConfig::default()), DMA_BASE);
        let mut source = s.alloc(256, 64);
        source.write_bytes(0, &[7; 256]);
        let target = s.alloc(256, 64);
        let writes = [
            [0x200, source.bus_addr().0 as u32],
            [0x204, target.bus_addr().0 as u32],
            [0x208, 256],
        ];
        let program = Program::new(block, &writes).unwrap();
        let mut c = Controller::new(s.mmio(), block, Timeouts::LINUX).unwrap();
        s.run(c.prepare(&s)).unwrap();
        c.load(&program).unwrap();
        assert!(c.launch(&s, Buffers { source, target }).is_ok());
        let done = s.run(c.wait(&s)).unwrap();
        println!("qcom-jpeg {block:?} finished, {:?} bytes", done.bytes);
    }
}
