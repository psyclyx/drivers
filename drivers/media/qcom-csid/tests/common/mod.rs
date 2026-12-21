//! Single-source and synchronized crop fixtures.
#![allow(dead_code)]
use csi2::{DataType, Lanes, PacketId, Phy, Raw};
use hw::{
    Bound,
    time::{ms, us},
};
use qcom_csid::{Capture, Config, Crop, Mode, Output, Path, Route, Timeouts, dual::Split};
use qcom_csid_model::{CsidModel, Frame, ModelConfig, dual};
use sim::{DMA_BASE, Sim};

pub(crate) fn fast() -> Timeouts {
    let bound = Bound::new(ms(2), ms(1));
    Timeouts {
        logic: bound,
        reset: bound,
        halt: bound,
        timestamp: Bound::new(us(4), us(1)),
        ..Timeouts::LINUX
    }
}
pub(crate) fn id() -> PacketId {
    PacketId::new(1, Raw::Bits10.dt()).unwrap()
}
pub(crate) fn lanes() -> Lanes {
    Lanes::new(Phy::Cphy, &[2, 0, 1]).unwrap()
}
pub(crate) const CROP: Crop = Crop {
    left: 1,
    top: 1,
    width: 2,
    height: 1,
    early_eof: true,
};
pub(crate) fn cfg() -> Config {
    let mut cfg = Config::new(2, lanes())
        .route(
            Path::Ipp,
            Route::new(
                id(),
                Output::Pixels {
                    crop: Some(CROP),
                    mode: Mode::Local,
                },
            ),
        )
        .route(Path::Rdi0, Route::new(id(), Output::Plain))
        .route(Path::Rdi1, Route::new(id(), Output::Packed))
        .route(
            Path::Rdi2,
            Route::new(
                PacketId::new(2, DataType::EMBEDDED8).unwrap(),
                Output::Packed,
            ),
        );
    cfg.capture = Capture {
        long: Some(id()),
        short: Some(id().vc()),
        trio: Some(id()),
    };
    cfg
}
pub(crate) fn frame() -> Frame<'static> {
    Frame {
        packet: id(),
        number: 9,
        rows: 2,
        bytes: &[4, 8, 12, 16, 0xe4, 0x41, 0x52, 0x63, 0x74, 0x39],
        ticks: [0xffff_ffff, 0x1_0000_0192],
        crc: [0x9876; 2],
    }
}
pub(crate) fn world() -> Sim<CsidModel> {
    Sim::new(CsidModel::new(ModelConfig::default()), DMA_BASE)
}

pub(crate) const SPLIT: Split = Split {
    crop: Crop {
        left: 0,
        top: 0,
        width: 4,
        height: 2,
        early_eof: true,
    },
    left: 2,
    border: [1, 1],
};

pub(crate) fn source() -> Config {
    Config {
        timeouts: fast(),
        capture: cfg().capture,
        ..Config::new(2, lanes())
    }
}
pub(crate) fn pair() -> Sim<dual::Model> {
    Sim::new(dual::Model::new(dual::ModelConfig::default()), DMA_BASE)
}
