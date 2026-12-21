//! Shared OPE test images and one unprocessed stripe.
#![allow(dead_code)]
use csi2::Bayer;
use qcom_ope::{Pack, Plane, Port, Read, Stripe, Unpack, Write};
use qcom_ope_model::{ModelConfig, OpeModel};
use sim::{DMA_BASE, Sim, SimDma};
pub(crate) fn world() -> Sim<OpeModel> {
    Sim::new(OpeModel::new(ModelConfig::default()), DMA_BASE)
}
pub(crate) fn buffers(s: &Sim<OpeModel>) -> (SimDma<OpeModel>, SimDma<OpeModel>) {
    let input = s.alloc(256, 64);
    let output = s.alloc(512, 64);
    s.with_device(|m, _| m.map(&input, &output));
    (input, output)
}
pub(crate) fn copy<'a>() -> Stripe<'a> {
    let p = Plane::new(0, 8, 2, 8);
    Stripe::raw(Bayer::Bggr, Read::new(p, Unpack::Plain8))
        .output(Port::VideoY, Write::new(p, Pack::Plain8))
        .unwrap()
}
