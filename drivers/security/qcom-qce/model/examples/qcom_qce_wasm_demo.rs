//! Submit across BAM, check the input and read a scripted completion.
use dma::bam::Descriptor;
use hw::{DmaBuffer, Segment};
use qcom_qce::{
    Config, Job, Operation,
    request::{Cipher, Direction, Key, Mode},
};
use qcom_qce_model::{BASE, Model, ModelConfig, Response, fixture};
use sim::{DMA_BASE, Sim};
fn main() -> qcom_qce::Result<()> {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let m = s.mmio();
    let cfg = Config::bam(2, BASE);
    s.run(async {
        let mut slots = fixture::EMPTY;
        let mut c = fixture::bind(&s, &m, &mut slots, cfg, 0);
        c.start(&s).await?;
        let mut src = s.alloc(16, 64);
        let dst = s.alloc(16, 64);
        src.write_bytes(0, &[0x66; 16]);
        src.sync_for_device(0, 16);
        dst.sync_for_device(0, 16);
        s.with_device(|model, _| {
            model.respond(Response {
                data: vec![0x22; 16],
                ..Default::default()
            });
        });
        let job = Job {
            input: &[Segment::new(src.bus_addr(), 16)],
            output: &[Segment::new(dst.bus_addr(), 16)],
            operation: Operation::Cipher(Cipher {
                direction: Direction::Encrypt,
                key: Key::Aes(&[0x77; 16]),
                mode: Mode::Cbc(&[0; 16]),
            }),
        };
        c.execute(&s, job, &mut [Descriptor::EMPTY; 6]).await?;
        dst.sync_for_cpu(0, 16);
        assert_eq!(dst.read_u8(15), 0x22);
        c.stop(&s).await?;
        s.with_device(|model, _| {
            assert_eq!(model.violations(), 0);
            assert_eq!(model.frames()[0].input, [0x66; 16]);
            println!(
                "QCE processed a {} byte frame on pipe {}",
                model.frames()[0].input.len(),
                model.frames()[0].pipe
            );
        });
        Ok(())
    })
}
