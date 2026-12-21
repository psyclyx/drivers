//! Synthetic shared-memory geometry and a reusable test peer.
use super::{Model, ModelConfig};
use core::time::Duration;
use cpif::Layout;
use exynos_cpif::{
    ApFields, Buffers, Config, Controller, CpFields, Map, Pair, Pointer, Region, TimeWords, Words,
    boot::Rom,
};
use hw::{BusAddr, Field, time::ms};
use sim::{Sim, SimDma};

/// Non-identity, high DMA address to exercise both ROM address words.
pub const BASE: BusAddr = BusAddr(0x1_2000_0000);
/// Size of the test IPC area.
pub const BYTES: u32 = 96 * 1024;
/// Adjacent MSI and GNSS mappings.
pub const MSI: BusAddr = BusAddr(BASE.0 + BYTES as u64);
/// Simulated system.
pub type World = Sim<Model>;
/// Driver under test.
pub type Engine = Controller<SimDma<Model>>;

/// Synthetic geometry with every indirect table.
pub const fn config() -> Config {
    let mut cfg = Config::new(
        Map {
            fmt: Pair {
                cursors: 16,
                buffers: 4096,
                tx: 5120,
                rx: 5120,
            },
            raw: Pair {
                cursors: 40,
                buffers: 16384,
                tx: 8192,
                rx: 8192,
            },
            priority: Some(Pair {
                cursors: 64,
                buffers: 32768,
                tx: 4096,
                rx: 4096,
            }),
            words: Words {
                table: Pointer {
                    word: Some(88),
                    base: 256,
                },
                ap_message: 8,
                cp_message: 16,
                ap_status: 24,
                cp_status: 32,
                time: TimeWords::Packed {
                    word: 40,
                    seconds: Field::new(0, 12),
                    micros: Field::new(12, 20),
                },
                handover: Some(64),
            },
            capabilities: Some(Pointer {
                word: Some(96),
                base: 128,
            }),
            srinfo: Some((
                Pointer {
                    word: Some(104),
                    base: 2048,
                },
                512,
            )),
            indicator: Some(108),
            log: Some(Region {
                offset: 768,
                bytes: 256,
            }),
        },
        Layout::SIT,
    );
    cfg.ap = ApFields {
        host: Some(Field::new(0, 4)),
        active: Some(Field::bit(4)),
        detect: Some(Field::new(6, 2)),
        uart: Some(Field::bit(10)),
        crash: Some(Field::new(12, 4)),
        display: Some(Field::bit(18)),
    };
    cfg.cp = CpFields {
        modem: Some(Field::new(0, 4)),
        active: Some(Field::bit(5)),
        wake: Some(Field::bit(9)),
        rat: Some(Field::new(12, 6)),
    };
    cfg.rom = Some(Rom::S5400);
    cfg
}
/// Allocate all three shared regions in a high DMA window.
pub fn world(link: Config, delay: Duration) -> (World, Engine) {
    let model = Model::new(ModelConfig {
        link,
        base: BASE,
        bytes: BYTES,
        msi: Some(MSI),
        caps: link.caps,
        delay,
    })
    .expect("valid synthetic geometry");
    let s = Sim::new(model, BASE);
    let mem = Buffers {
        ipc: s.alloc(BYTES as usize, 16),
        msi: Some(s.alloc(256, 16)),
        gnss: Some(s.alloc(1024, 16)),
    };
    let c = Controller::new(mem, link).expect("synthetic buffers fit");
    (s, c)
}
/// Standard world with a delayed ROM acknowledgment.
pub fn standard() -> (World, Engine) {
    world(config(), ms(43))
}
