//! Shared SLIMbus NGD, QMI service and BAM message queues.
use super::common::{FUNCTIONS, ifd, pgd};
use dma::bam::Descriptor;
use hw::{BusAddr, Mmio, mmio::Window};
use probe::{Record, audit};
use qcom_bam::{Buffer, Config as BamConfig, Controller as Bam, Layout};
use sim::{Sim, SimDma};
use slim_ngd::{Config as SatelliteConfig, Controller as Satellite, Queues, Receiver, regs};
use slim_ngd_model::{BAM, Model, ModelConfig, Stack};

pub(super) const LAYOUT: Layout = Layout::V1_7;
pub(super) const ENTRIES: usize = 12;
pub(super) const RECEIVE_BYTES: usize = 32;
type Rings = [[Descriptor; ENTRIES]; 2];
pub(super) const RINGS: Rings = [[Descriptor::EMPTY; ENTRIES]; 2];
type Dma = SimDma<Stack>;
type Engine<'a, M> = Bam<'a, Window<&'a M>, Dma>;
pub(super) type Host<'a, M> = Satellite<&'a M, Queues<Engine<'a, M>, Dma>>;

pub(super) fn world(base: BusAddr) -> Sim<Stack> {
    let mc = ModelConfig::default();
    let mut satellite = Model::new(mc);
    satellite.bus.attach(FUNCTIONS.pgd, pgd());
    let regs = &mut satellite.bus.attach(FUNCTIONS.ifd, ifd()).values;
    regs.insert(0x801, 0x32);
    regs.insert(0x802, 9);
    let mut bam = qcom_bam_model::ModelConfig::new(LAYOUT, 1);
    bam.enabled = true;
    Sim::new(Stack::new(satellite, bam), base)
}

pub(super) fn satellite<'a, M: Mmio>(
    s: &Sim<Stack>,
    mmio: &'a M,
    descriptors: &'a mut Rings,
    bits: u8,
) -> Host<'a, M> {
    let mc = ModelConfig::default();
    let buffers = descriptors
        .each_mut()
        .map(|d| Buffer::new(s.alloc(ENTRIES * dma::bam::DESCRIPTOR_BYTES, 8), d));
    let pair = mc.pipes.unwrap();
    let mut cfg = BamConfig::remote(LAYOUT, 1, pair.tx, pair.rx);
    cfg.dma_bits = bits;
    let engine = Bam::new(Window::new(mmio, BAM), buffers, cfg).unwrap();
    let q = Queues::new(
        engine,
        pair,
        s.alloc(128, 32),
        s.alloc(RECEIVE_BYTES, 32),
        Receiver::Words,
    )
    .unwrap();
    Satellite::new(mmio, q, SatelliteConfig::new(mc.id, mc.framer)).unwrap()
}

pub(super) fn check(trace: &[probe::Stamped]) {
    let cfg = ModelConfig::default();
    let ngd = regs::base(cfg.revision, cfg.id);
    for (base, end, map) in [
        (0, ngd, regs::COMPONENT),
        (ngd, BAM, regs::NGD),
        (BAM, usize::MAX, LAYOUT.map()),
    ] {
        let local: Vec<_> = trace
            .iter()
            .filter_map(|event| {
                let mut r = event.record;
                if let Record::Mmio(io) = &mut r {
                    if !(base..end).contains(&io.offset) {
                        return None;
                    }
                    io.offset -= base;
                    assert!(
                        hw::regmap::lookup(map, io.offset).is_some(),
                        "{base:#x} {io:?}"
                    );
                }
                Some(r)
            })
            .collect();
        assert_eq!(audit::fences(&local, map).next(), None);
        assert_eq!(audit::sync(&local, map).next(), None);
    }
}
