#![allow(dead_code)]
use bt_hci::BdAddr;
use hci_uart::{
    Config, Controller, Result, Timeouts,
    qca::{Board, Carried, Chip, Files, Firmware, Shared, Started, Versions},
    wire::{
        bcm::Hcd,
        qca::{Baud, Nvm, Patch, Version},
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
    body.extend(tag(27, &[0x30, 0x10]));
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
/// Both open points granted, listed revisions only.
pub(crate) const PEACH: Chip = Chip::Wcn786x {
    carried: Carried::WCN7850,
    versions: Versions::Listed,
};
pub(crate) fn profile(chip: Chip) -> ModelConfig {
    ModelConfig::new(if chip == Chip::Wcn7850 {
        Profile::Wcn
    } else {
        Profile::Peach
    })
}
pub(crate) fn wcn(chip: Chip, width: usize) -> (World, Model) {
    let mut cfg = profile(chip);
    cfg.width = width;
    (Sim::new(FlatRegs::new(0), DMA_BASE), Model::new(cfg))
}
/// Setup speed: mainline's for WCN7850, the stock library's for WCN786x.
pub(crate) fn speed(chip: Chip) -> Baud {
    let rate = if chip == Chip::Wcn7850 {
        HIGH
    } else {
        4_000_000
    };
    Baud::new(rate).unwrap()
}
pub(crate) fn prepared(chip: Chip, bytes: &mut [u8], ibs: bool) -> Nvm<'_> {
    if chip == Chip::Wcn7850 {
        Nvm::prepare_wcn7850(bytes, speed(chip), ibs).unwrap()
    } else {
        Nvm::prepare_wcn786x(bytes, speed(chip), ibs, None).unwrap()
    }
}
/// A patch with one default NVM and the board ID left to the radio.
pub(crate) fn single<'a>(chip: Chip, image: &'a [u8], nvm: &'a mut [u8], ibs: bool) -> Files<'a> {
    Files {
        patch: Patch::parse(image).unwrap(),
        nvm: Some(prepared(chip, nvm, ibs)),
        boards: &[],
        board: Board::Read,
    }
}
/// An ELF file with one segment up to the end.
pub(crate) fn elf(size: usize) -> Vec<u8> {
    let mut b = vec![0xa5; size];
    b[..52].fill(0);
    b[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
    b[28] = 52;
    b[42] = 32;
    b[44] = 1;
    b[52..84].fill(0);
    b[56] = 84;
    b[68..72].copy_from_slice(&(size as u32 - 84).to_le_bytes());
    b
}
/// The cores before the Bluetooth of a WCN786x, with files for both.
pub(crate) async fn shared(
    c: &mut Controller<'_>,
    u: &mut impl uart::Uart,
    s: &impl hw::Hal,
    chip: Chip,
) -> Result<Started> {
    c.probe_peripheral(u, s, chip).await?;
    let (image, mut nvram, tme) = (patch(300, 3), nvm(), elf(500));
    let files = Shared {
        baud: speed(chip),
        files: Some(single(chip, &image, &mut nvram, true)),
        security: Some(Patch::parse(&tme).unwrap()),
    };
    c.load_peripheral(u, s, files).await
}
/// Up to the point where files for Bluetooth are chosen.
pub(crate) async fn identify(
    c: &mut Controller<'_>,
    u: &mut impl uart::Uart,
    s: &impl hw::Hal,
    chip: Chip,
) -> Result<Version> {
    if chip != Chip::Wcn7850 {
        shared(c, u, s, chip).await?;
    }
    c.probe_wcn(u, s, chip).await
}
