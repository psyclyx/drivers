#![allow(dead_code)]
use hw::{
    Bound,
    time::{ms, us},
};
use qm35::{Config, Controller, Rails};
use qm35_model::{Model, ModelConfig, Pin, pins};
use sim::{DMA_BASE, FlatRegs, Sim};
pub(crate) const SPI: spi::Client = spi::Client {
    cs: 2,
    mode: spi::Mode::Mode0,
    max_hz: 20_000_000,
};
pub(crate) const SUPPLIES: Rails = Rails::VDD1.with(Rails::VDD3).with(Rails::VDD4);
pub(crate) type World = Sim<FlatRegs>;
pub(crate) type Radio = Controller<Pin>;
pub(crate) fn world() -> World {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn fast() -> Config<Pin> {
    let mut cfg = Config::new(SPI, pins(), SUPPLIES);
    cfg.timeouts.boot = ms(2);
    cfg.timeouts.ready = Bound::new(ms(1), us(25));
    cfg.timeouts.reply = Bound::new(ms(2), us(50));
    cfg.retries.ready = 1;
    cfg.retries.errors = 1;
    cfg.retries.resets = 1;
    cfg
}
pub(crate) fn up_with(mc: ModelConfig) -> (World, Model, Radio) {
    let s = world();
    let mut l = Model::new(mc);
    let mut c = Controller::new(fast()).unwrap();
    s.run(c.start(&mut l, &s, &mut async |_, _| true)).unwrap();
    (s, l, c)
}
pub(crate) fn up() -> (World, Model, Radio) {
    up_with(ModelConfig::default())
}

// Length-only synthetic fixtures. All certificate and image bytes are
// placeholders observed by the sequencing model.
pub(crate) fn options() -> qm35::rom::Options {
    let mut o = qm35::rom::Options::LINUX;
    let t = &mut o.timeouts;
    t.strap = us(10);
    t.b0 = us(20);
    t.ready = Bound::new(us(120), us(20));
    t.command = Bound::new(ms(1), us(80));
    t.retry = us(60);
    t.settle = us(80);
    t.output = Bound::new(ms(1), us(100));
    t.chunk = t.output;
    t.status = t.output;
    t.reboot = us(80);
    o
}
pub(crate) fn stitched(size: usize) -> Vec<u8> {
    let mut raw = Vec::new();
    for n in [840, 840, 868, size] {
        raw.extend((n as u32).to_le_bytes());
        raw.resize(raw.len() + n, 0);
    }
    raw[16] = 1;
    raw
}
pub(crate) fn word(dst: &mut [u8], i: usize, n: usize) {
    dst[i..i + 4].copy_from_slice(&(n as u32).to_le_bytes());
}
pub(crate) fn package(size: usize) -> Vec<u8> {
    let n = 80 + 2548 + size;
    let mut raw = vec![0; 144 + n];
    raw[..4].copy_from_slice(b"PWFC");
    word(&mut raw, 4, 1 << 16);
    raw[8] = 2;
    word(&mut raw, 124, n);
    let body = &mut raw[144..];
    body[..4].copy_from_slice(b"SGMI");
    word(body, 4, 1 << 16);
    word(body, 8, 80);
    body[12..14].copy_from_slice(&2548u16.to_le_bytes());
    body[14] = 1;
    word(body, 16, 80 + 2548);
    word(body, 20, size);
    body[80 + 12] = 1;
    raw
}
pub(crate) fn two_stage(first: usize, second: usize) -> Vec<u8> {
    let stage1 = package(first);
    let mut stage2 = package(second);
    stage2[9] = 1;
    let mut raw = vec![0; 60];
    raw[..4].copy_from_slice(b"PMWF");
    word(&mut raw, 4, 1 << 16);
    raw[8] = 2;
    word(&mut raw, 12, 60);
    word(&mut raw, 16, stage1.len());
    word(&mut raw, 20, 60 + stage1.len());
    word(&mut raw, 24, stage2.len());
    raw.extend(stage1);
    raw.extend(stage2);
    raw
}
