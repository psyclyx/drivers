//! Register ordering and surprise removal on every access boundary.
use dma::bam::Descriptor;
use hw::{DmaBuffer, Segment};
use probe::{Faulty, Removal, audit};
use qcom_qce::Error;
use qcom_qce::{
    Config, Job, Operation,
    request::{Cipher, Direction, Key, Mode},
};
use qcom_qce_model::{BASE, Model, ModelConfig, Response, fixture};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, cfg: Config) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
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
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for cfg in [Config::bam(2, BASE), Config::direct(3)] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(&plan, cfg);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, qcom_qce_model::map()).count(), 0);
        assert_eq!(audit::sync(&trace, qcom_qce_model::map()).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(&removal, cfg).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}
