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
    let cmdq = CmdQueue::new(
        dma(CmdQueue::<D>::tfd_bytes(w)),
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
