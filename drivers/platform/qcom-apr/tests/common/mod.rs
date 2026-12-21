//! Synthetic APR endpoints and messages.
#![allow(dead_code)]
use apr::{Header, service};
use hw::{Bound, time::ms};
use qcom_apr::{AUDIO, Controller, Endpoint, Remote, Slot, VOICE};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const AUDIO_PORT: usize = 0;
pub(crate) const VOICE_PORT: usize = 1;
pub(crate) fn host() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn fast() -> Bound {
    Bound::new(ms(8), ms(1))
}
pub(crate) fn audio(token: u32) -> Header {
    Header::adsp(service::ASM, 0x102, 0x102, token, 42)
}
pub(crate) fn voice(token: u32) -> Header {
    Header::adsp(service::CVP, 2, 17, token, 43)
}
pub(crate) fn packet(header: Header, body: &[u8]) -> Vec<u8> {
    let mut buf = vec![0; apr::HEADER + body.len()];
    header.encode(&mut buf, body).unwrap();
    buf
}
pub(crate) fn original(header: Header) -> Vec<u8> {
    packet(header, &[1, 2, 3])
}
pub(crate) fn response(header: Header) -> Vec<u8> {
    qcom_apr_model::reply(&original(header), 0).unwrap()
}
pub(crate) fn world<T>(run: impl FnOnce(&mut Controller<'_>) -> T) -> T {
    let (mut a, mut b, mut v) = ([0; 64], [0; 64], [0; 64]);
    let mut audio = [Slot::new(&mut a), Slot::new(&mut b)];
    let mut voice = [Slot::new(&mut v)];
    let mut endpoints = [
        Endpoint::new(&AUDIO, &mut audio),
        Endpoint::new(&VOICE, &mut voice),
    ];
    let mut scratch = [0; 256];
    let mut router = Controller::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    run(&mut router)
}
