//! The control futures are `Send` when the caller's types are: built over
//! `ZeroMmio`, `HostDma` and `NopHal` (never polled). Also prints their
//! sizes for the README.

use hw::dma::HostDma;
use hw::pci::{PciId, PciKey, vendor};
use hw::testing::{ZeroMmio, assert_send};
use hw::{BusAddr, NopHal};
use iwlwifi::UcodeType;
use iwlwifi::ctrl::{Config, Controller, Inbound};
use iwlwifi::queue::cmdq::CmdQueue;
use iwlwifi::queue::rxq::RxQueue;
use iwlwifi::queue::txq::TxQueue;
use iwlwifi::wire::cmd::CmdId;
use iwlwifi::wire::tlv::{FwFile, write_file};

type D = HostDma<Vec<u8>>;

fn dma(len: usize) -> D {
    HostDma::new(vec![0; len], BusAddr(0x10_0000))
}

#[test]
fn control_futures_are_send() {
    let cfg = Config {
        rx_queue_size: 64,
        ..Config::for_pci(PciKey::new(PciId::new(vendor::INTEL, 0x2725))).unwrap()
    };
    let w = cfg.mac.cmd_queue_size();
    let fmt = cfg.mac.info().tfd;
    let cmdq = CmdQueue::new(
        fmt,
        dma(CmdQueue::<D>::tfd_bytes(fmt, w, 65536)),
        dma(CmdQueue::<D>::cmd_bytes(w)),
        w,
        65536,
        0,
    )
    .unwrap();
    let fmt = cfg.mac.info().rx;
    let rxq = RxQueue::new(
        dma(RxQueue::<D>::rings_bytes(fmt, 64)),
        dma(RxQueue::<D>::pool_bytes(63, cfg.rb_size)),
        fmt,
        0,
        64,
        63,
        cfg.rb_size,
    )
    .unwrap();
    let mut ctrl: Controller<ZeroMmio, D> =
        Controller::new(ZeroMmio, cmdq, rxq, dma(iwlwifi::ctrl::BOOT_BYTES), cfg).unwrap();
    let mut q: TxQueue<ZeroMmio, D> = TxQueue::new(
        ZeroMmio,
        dma(64 * 256),
        dma(64 * 256),
        dma(TxQueue::<ZeroMmio, D>::bc_bytes(cfg.mac)),
        64,
        cfg.mac,
    )
    .unwrap();
    let mut file = vec![0u8; 256];
    let n = write_file(&mut file, 1, 1, &[]).unwrap();
    let fw = FwFile::parse(&file[..n], true).unwrap();
    let mut fw_dram = dma(4096);
    let hal = NopHal::new();
    let mut resp = [0u8; 8];
    let deliver = |_: Inbound<'_, D>| {};
    let sizes = [
        ("prepare_card_hw", {
            let f = ctrl.prepare_card_hw(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("start_hw", {
            let f = ctrl.start_hw(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("start_fw", {
            let f = ctrl.start_fw(&hal, &fw, UcodeType::Regular, &mut fw_dram, deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("send_cmd", {
            let f = ctrl.send_cmd(&hal, CmdId::legacy(3), &[0; 4], &mut resp, deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("alloc_txq", {
            let f = ctrl.alloc_txq(&hal, &mut q, 1, 0, 3, deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("read_error_dump", {
            let f = ctrl.read_error_dump(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("sync_nmi", {
            let f = ctrl.sync_nmi(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop_device", {
            let f = ctrl.stop_device(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 4096, "{name} future is {size} bytes");
    }
    eprintln!(
        "Controller<ZeroMmio, HostDma>: {} bytes",
        size_of_val(&ctrl)
    );
}

/// The gen1 transport's control futures (a 9260): the section-loading
/// `start_fw`, `enable_txq`, `stop_device`.
#[test]
fn gen1_control_futures_are_send() {
    let key = PciKey::new(PciId::new(vendor::INTEL, 0x2526))
        .with_subsystem(PciId::new(vendor::INTEL, 0x0014));
    let cfg = Config::for_pci(key).unwrap();
    let w = cfg.mac.cmd_queue_size();
    let fmt = cfg.mac.info().tfd;
    let cmdq = CmdQueue::new(
        fmt,
        dma(CmdQueue::<D>::tfd_bytes(fmt, w, 256)),
        dma(CmdQueue::<D>::cmd_bytes(w)),
        w,
        256,
        0,
    )
    .unwrap();
    let rx = cfg.mac.info().rx;
    let rxq = RxQueue::new(
        dma(RxQueue::<D>::rings_bytes(rx, 512)),
        dma(RxQueue::<D>::pool_bytes(63, cfg.rb_size)),
        rx,
        0,
        512,
        63,
        cfg.rb_size,
    )
    .unwrap();
    let mut ctrl: Controller<ZeroMmio, D> =
        Controller::new(ZeroMmio, cmdq, rxq, dma(iwlwifi::ctrl::BOOT_BYTES), cfg).unwrap();
    ctrl.set_byte_count_tables(BusAddr(0x10_0000)).unwrap();
    let mut q: TxQueue<ZeroMmio, D> = TxQueue::new(
        ZeroMmio,
        dma(TxQueue::<ZeroMmio, D>::tfd_bytes(cfg.mac, 256)),
        dma(256 * 256),
        dma(TxQueue::<ZeroMmio, D>::bc_bytes(cfg.mac)),
        256,
        cfg.mac,
    )
    .unwrap();
    let mut file = vec![0u8; 256];
    let n = write_file(&mut file, 1, 1, &[]).unwrap();
    let fw = FwFile::parse(&file[..n], false).unwrap();
    let mut fw_dram = dma(4096);
    let hal = NopHal::new();
    let deliver = |_: Inbound<'_, D>| {};
    let scd = iwlwifi::wire::txq::ScdTxqCfg {
        sta_id: 0,
        tid: 0,
        scd_queue: 4,
        action: 1,
        aggregate: false,
        tx_fifo: 1,
        window: 64,
        ssn: 0,
    };
    let sizes = [
        ("start_fw (section load)", {
            let f = ctrl.start_fw(&hal, &fw, UcodeType::Regular, &mut fw_dram, deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("enable_txq", {
            let f = ctrl.enable_txq(&hal, &mut q, scd, deliver);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("stop_device (gen1)", {
            let f = ctrl.stop_device(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 4096, "{name} future is {size} bytes");
    }
}
