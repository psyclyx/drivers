//! Integrated QCE and BAM fixtures with deterministic transfer bounds.
use dma::bam::Descriptor;
use hw::{Bound, DmaBuffer, Mmio, Segment, time::us};
use qcom_qce::{
    Config, Job, Operation, Report, Result, Timeouts,
    request::{Hash, Sha},
};
use qcom_qce_model::{
    BASE, Model, ModelConfig, Response,
    fixture::{self, Engine, Shadow},
};
use sim::{DMA_BASE, Sim};
pub(crate) const fn fast() -> Timeouts {
    Timeouts {
        transfer: Bound::new(us(15), us(1)),
        idle: Bound::new(us(7), us(1)),
    }
}
pub(crate) const fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::bam(2, BASE)
    }
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(cfg: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(cfg), DMA_BASE)
}
pub(crate) fn bring_up<'a, M: Mmio>(
    s: &Sim<Model>,
    mmio: &'a M,
    slots: &'a mut Shadow,
) -> Engine<'a, M> {
    let mut ctrl = fixture::bind(s, mmio, slots, config(), 64);
    s.run(ctrl.start(s)).unwrap();
    ctrl
}
pub(crate) fn hash() -> Operation<'static> {
    Operation::Hash(Hash {
        sha: Sha::Sha256,
        key: None,
        prior: None,
        last: true,
    })
}
pub(crate) fn submit<M: Mmio>(
    s: &Sim<Model>,
    ctrl: &mut Engine<'_, M>,
    op: Operation<'_>,
    bytes: &[u8],
    response: Response,
) -> Result<Report> {
    let len = response.data.len();
    let mut input = s.alloc(bytes.len().max(1), 64);
    let output = s.alloc(len.max(1), 64);
    let source = [Segment::new(input.bus_addr(), bytes.len() as u32)];
    let target = [Segment::new(output.bus_addr(), len as u32)];
    input.write_bytes(0, bytes);
    input.sync_for_device(0, bytes.len());
    output.sync_for_device(0, len);
    let job = Job {
        operation: op,
        input: if bytes.is_empty() { &[] } else { &source },
        output: if len == 0 { &[] } else { &target },
    };
    let expected = response.data.clone();
    s.with_device(|d, _| d.respond(response));
    let report = s.run(ctrl.execute(s, job, &mut [Descriptor::EMPTY; 32]))?;
    if !expected.is_empty() {
        output.sync_for_cpu(0, len);
        let mut actual = vec![0; len];
        output.read_bytes(0, &mut actual);
        assert_eq!(actual, expected);
    }
    s.with_device(|d, _| {
        assert_eq!(d.violations(), 0);
        assert_eq!(d.bam.lock_owner(ctrl.config().pair), None);
    });
    Ok(report)
}
