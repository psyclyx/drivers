//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `HostDma` and `NopHal` (never polled). Also prints their
//! sizes for the README.

mod common;

use common::GEOMETRY;
use hw::dma::HostDma;
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal, PciId, PciKey};
use mt76::chip::MT7921;
use mt76::ctrl::{Config, Controller, Firmware, McuBuffers};
use mt76::queue::{Band1, RxRing, TxRing};
use mt76::wire::mcu::Cmd;

type D = HostDma<Vec<u8>>;

fn buf(len: usize) -> D {
    HostDma::new(vec![0u8; len], BusAddr(0x1000_0000))
}

#[test]
fn control_futures_are_send() {
    let mut cfg = Config::with_chip(PciKey::new(PciId::new(0x14c3, 0x7961)), &MT7921);
    cfg.geometry = GEOMETRY;
    let sz = cfg.geometry.sizes();
    let bufs: McuBuffers<D> = McuBuffers {
        wm_ring: buf(sz[0]),
        wm_msgs: buf(sz[1]),
        fwdl_ring: buf(sz[2]),
        fwdl_msgs: buf(sz[3]),
        event_ring: buf(sz[4]),
        event_bufs: buf(sz[5]),
        wa_events: Some((buf(sz[6]), buf(sz[7]))),
        wa_cmds: None,
        main_wa_events: None,
        band1_wa_events: None,
    };
    let hal = NopHal::new();
    let mut ctrl = Controller::new(ZeroMmio, bufs, cfg).unwrap();
    let l = MT7921.layout;
    let mut tx = TxRing::new(buf(64 * 16), ZeroMmio, l.tx_data.regs(), 64).unwrap();
    let mut rx = RxRing::new(buf(32 * 16), ZeroMmio, l.rx_data.regs(), 32).unwrap();
    let fw = Firmware::new(&[], &[]);
    let mut deliver = |_: mt76::Inbound<'_>| {};
    let sizes = [
        ("power_on", {
            let f = ctrl.power_on(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("dma_init", {
            let f = ctrl.dma_init(&hal, &mut tx, &mut rx, None);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("mcu_init", {
            let f = ctrl.mcu_init(&hal, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("start", {
            let f = ctrl.start(&hal, &mut tx, &mut rx, None, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("mcu", {
            let f = ctrl.mcu(&hal, Cmd::REG_READ, &[0; 8], &mut deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("load_patch", {
            let f = ctrl.load_patch(&hal, &[]);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("load_ram", {
            let f = ctrl.load_ram(&hal, &[]);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("reset", {
            let f = ctrl.reset(&hal, &mut tx, &mut rx, None, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("recover", {
            let f = ctrl.recover(&hal, &mut tx, &mut rx, None, &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("reinit_if_needed", {
            let f = ctrl.reinit_if_needed(&hal, &mut tx, &mut rx);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop", {
            let f = ctrl.stop(&hal, &mut tx, &mut rx, None);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("ser", {
            let f = ctrl.ser(&hal, &mut tx, &mut rx, None, 1 << 2);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("load_ram_wa", {
            let f = ctrl.load_ram_wa(&hal, &[]);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("load_cb_patch", {
            let f = ctrl.load_cb_patch(&hal, &[]);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("load_phy_ram", {
            let f = ctrl.load_phy_ram(&hal, &[]);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 8192, "{name} future is {size} bytes");
    }
    eprintln!("Controller: {} bytes", size_of_val(&ctrl));
    assert_send(&ctrl.irq_handle());
}

/// The MT7915 family's futures (the same methods, the AP sequences
/// inside) are `Send` too; their sizes for the README.
#[test]
fn mt7915_control_futures_are_send() {
    let chip = &mt76::chip::MT7915;
    let mut cfg = Config::with_chip(PciKey::new(PciId::new(0x14c3, 0x7915)), chip);
    cfg.geometry = GEOMETRY;
    let sz = cfg.geometry.sizes();
    let bufs: McuBuffers<D> = McuBuffers {
        wm_ring: buf(sz[0]),
        wm_msgs: buf(sz[1]),
        fwdl_ring: buf(sz[2]),
        fwdl_msgs: buf(sz[3]),
        event_ring: buf(sz[4]),
        event_bufs: buf(sz[5]),
        wa_events: Some((buf(sz[6]), buf(sz[7]))),
        wa_cmds: Some((buf(sz[8]), buf(sz[9]))),
        main_wa_events: None,
        band1_wa_events: Some((buf(sz[12]), buf(sz[13]))),
    };
    let hal = NopHal::new();
    let mut ctrl = Controller::new(ZeroMmio, bufs, cfg).unwrap();
    let l = chip.layout;
    let mut tx = TxRing::new(buf(64 * 16), ZeroMmio, l.tx_data.regs(), 64).unwrap();
    let mut rx = RxRing::new(buf(32 * 16), ZeroMmio, l.rx_data.regs(), 32).unwrap();
    let fw = Firmware::with_wa(&[], &[], &[]);
    let b1 = l.band1.unwrap();
    let mut band1 = Band1 {
        tx: TxRing::new(buf(64 * 16), ZeroMmio, b1.tx.regs(), 64).unwrap(),
        rx: RxRing::new(buf(32 * 16), ZeroMmio, b1.rx.regs(), 32).unwrap(),
    };
    let sizes = [
        ("mt7915 start", {
            let f = ctrl.start(&hal, &mut tx, &mut rx, Some(&mut band1), &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("mt7915 recover", {
            let f = ctrl.recover(&hal, &mut tx, &mut rx, Some(&mut band1), &fw);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("mt7915 ser", {
            let f = ctrl.ser(&hal, &mut tx, &mut rx, Some(&mut band1), 1 << 2);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 8192, "{name} future is {size} bytes");
    }
    assert_send(&ctrl.irq_handle());
}
