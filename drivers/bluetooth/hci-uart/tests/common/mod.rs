#![allow(dead_code)]
use bt_hci::BdAddr;
use hci_uart::{
    Config, Controller, Timeouts,
    qca::{Board, Carried, Chip, Files, Firmware, Versions, WCN786X},
    wire::{
        bcm::Hcd,
        qca::{Baud, Nvm, Patch},
    },
};
use hci_uart_model::{Model, ModelConfig, Profile};
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use uart::{Flow, Line};

pub(crate) type World = Sim<FlatRegs>;
pub(crate) const ADDRESS: BdAddr = BdAddr([2, 4, 6, 8, 10, 12]);
pub(crate) const BOOT: Line = Line::new(115_200, Flow::RtsCts);
pub(crate) const HIGH: u32 = 3_000_000;

pub(crate) fn fast() -> Config {
    let mut cfg = Config::linux(BOOT);
    let bound = Bound::new(ms(6), us(10));
    cfg.timeouts = Timeouts {
        command: bound,
        output: bound,
        speed: bound,
        close: bound,
        suspend: bound,
        retransmit: us(70),
        ibs_idle: ms(1),
        wake: us(50),
        tx_idle: us(400),
        ..Timeouts::LINUX
    };
    cfg.retries.wake = 3;
    cfg
}
pub(crate) fn world(profile: Profile, width: usize) -> (World, Model) {
    let mut cfg = ModelConfig::new(profile);
    cfg.width = width;
    cfg.hci.acl_echo = true;
    (Sim::new(FlatRegs::new(0), DMA_BASE), Model::new(cfg))
}
pub(crate) struct Buffers {
    pub(crate) rx: [u8; 1028],
    pub(crate) tx: [u8; 1029],
}
impl Buffers {
    pub(crate) fn new() -> Self {
        Self {
            rx: [0; 1028],
            tx: [0; 1029],
        }
    }
    pub(crate) fn controller(&mut self) -> Controller<'_> {
        Controller::new(&mut self.rx, &mut self.tx, fast()).unwrap()
    }
}
pub(crate) fn hcd() -> Hcd<'static> {
    Hcd::parse(&[
        0x4c, 0xfc, 5, 0, 0, 0, 0, 5, 0x4e, 0xfc, 4, 255, 255, 255, 255,
    ])
    .unwrap()
}
pub(crate) fn tlv(kind: u8, body: &[u8]) -> Vec<u8> {
    let mut out = (((body.len() as u32) << 8) | u32::from(kind))
        .to_le_bytes()
        .to_vec();
    out.extend_from_slice(body);
    out
}
pub(crate) fn patch(size: usize, mode: u8) -> Vec<u8> {
    let mut bytes = vec![0x5a; size - 4];
    let n = (bytes.len() - 24) as u32;
    bytes[..4].copy_from_slice(&(n + 24).to_le_bytes());
    bytes[4..8].copy_from_slice(&n.to_le_bytes());
    bytes[10] = mode;
    bytes[12..18].copy_from_slice(&[0x34, 0x12, 1, 2, 7, 0]);
    tlv(1, &bytes)
}
pub(crate) fn tag(id: u16, data: &[u8]) -> Vec<u8> {
    let mut result = Vec::new();
    result.extend_from_slice(&id.to_le_bytes());
    result.extend_from_slice(&(data.len() as u16).to_le_bytes());
    result.extend_from_slice(&[0; 8]);
    result.extend_from_slice(data);
    result
}
pub(crate) fn nvm() -> Vec<u8> {
    let mut body = tag(2, &[0x22; 6]);
    body.extend(tag(17, &[2, 4, 0, 17]));
    body.extend(tag(27, &[0x30]));
    tlv(2, &body)
}
pub(crate) fn files<'a>(image: &'a [u8], nvm: &'a mut [u8], ibs: bool) -> Firmware<'a> {
    Firmware::Download {
        patch: Patch::parse(image).unwrap(),
        nvm: Nvm::prepare(nvm, Baud::new(HIGH).unwrap(), ibs).unwrap(),
    }
}
pub(crate) fn ready_qca(c: &mut Controller<'_>, s: &World, u: &mut Model) {
    s.run(c.probe_qca(u, s)).unwrap();
    s.run(c.load_qca(u, s, files(&patch(74, 0), &mut nvm(), true), None))
        .unwrap();
}
/// Every step of the predecessor, listed revisions only.
pub(crate) const PEACH: Chip = Chip::Wcn786x {
    carried: Carried::WCN7850,
    versions: Versions::Listed,
};
pub(crate) fn wcn(chip: Chip, width: usize) -> (World, Model) {
    let mut cfg = ModelConfig::new(Profile::Wcn);
    cfg.width = width;
    if chip != Chip::Wcn7850 {
        cfg.soc = WCN786X[1];
    }
    (Sim::new(FlatRegs::new(0), DMA_BASE), Model::new(cfg))
}
pub(crate) fn prepared(bytes: &mut [u8], ibs: bool) -> Nvm<'_> {
    Nvm::prepare_wcn7850(bytes, Baud::new(HIGH).unwrap(), ibs).unwrap()
}
/// A patch with one default NVM and the board ID left to the radio.
pub(crate) fn single<'a>(image: &'a [u8], nvm: &'a mut [u8], ibs: bool) -> Files<'a> {
    Files {
        patch: Patch::parse(image).unwrap(),
        nvm: Some(prepared(nvm, ibs)),
        boards: &[],
        board: Board::Read,
    }
}
