//! Test wiring with an actual BAM pair and caller-owned ring metadata.
use crate::{BAM, Model};
use dma::bam::{DESCRIPTOR_BYTES, Descriptor};
use hw::{Mmio, Window};
use qcom_bam::{Buffer, Layout};
use qcom_qce::{Config, Controller, Port, wire};
use sim::{Sim, SimDma};
/// Queue depth, including the empty slot.
pub const DEPTH: usize = 32;
/// Two independent shadows.
pub type Shadow = [[Descriptor; DEPTH]; 2];
/// Initially empty queues.
pub const EMPTY: Shadow = [[Descriptor::EMPTY; DEPTH]; 2];
/// Actual BAM provider and QCE controller.
pub type Engine<'a, M> =
    Controller<&'a M, qcom_bam::Controller<'a, Window<&'a M>, SimDma<Model>>, SimDma<Model>>;
/// Create the two queues with the QCE lock group selected. The model
/// uses the local DMA controller reset path on an exclusively owned BAM.
pub fn bind<'a, M: Mmio>(
    s: &Sim<Model>,
    m: &'a M,
    slots: &'a mut Shadow,
    cfg: Config,
    aad: usize,
) -> Engine<'a, M> {
    let [rx, tx] = wire::pipes(cfg.pair).unwrap();
    let mut config = qcom_bam::Config::local(Layout::V1_7, 0, rx, tx);
    config.commands = matches!(cfg.port, Port::Bam { .. });
    config.dma_bits = 36;
    for channel in &mut config.channels {
        channel.group = cfg.pair;
    }
    let buffers = slots
        .each_mut()
        .map(|shadow| Buffer::new(s.alloc(DEPTH * DESCRIPTOR_BYTES, 8), shadow));
    let bam = qcom_bam::Controller::new(m.window(BAM), buffers, config).unwrap();
    let mem = s.alloc(wire::workspace(aad).unwrap(), wire::ALIGNMENT);
    Controller::new(m, bam, mem, cfg).unwrap()
}
