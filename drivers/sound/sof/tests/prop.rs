//! Property tests through the driver and the model: any payload the ROM
//! accepts arrives byte for byte; any IPC3 notification and any IPC4
//! status crosses the channel unchanged.

mod common;

use common::*;
use proptest::prelude::*;
use sof::wire::ipc3::{self, CmdHdr};
use sof::wire::ipc4::{self, Header, Status};
use sof::{Error, Fault, Inbound, Notification, Request};
use sof_model::{Fault as M, IMAGE_MAGIC, ModelConfig, firmware_file};

fn notification_cfg() -> ProptestConfig {
    ProptestConfig {
        cases: 24,
        ..ProptestConfig::default()
    }
}

proptest! {
    #![proptest_config(notification_cfg())]

    #[test]
    fn any_payload_downloads_verbatim(blocks in 2usize..64, seed in any::<u8>(), ipc4 in any::<bool>()) {
        let cfg = if ipc4 { ModelConfig::mtl() } else { ModelConfig::cnl() };
        let mut p: Vec<u8> = (0..blocks * 256).map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed)).collect();
        p[..4].copy_from_slice(IMAGE_MAGIC);
        let f = firmware_file(&cfg, &p);
        let (sim, mut ctrl, pci) = world(cfg);
        let img = image(&ctrl, &f);
        let mut l = loader(&sim, ctrl.chip());
        sim.run(ctrl.probe(&sim, &pci)).unwrap();
        sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
        prop_assert_eq!(sim.with_device(|m, _| m.downloaded().to_vec()), img.payload.to_vec());
    }

    #[test]
    fn ipc3_notifications_cross_unchanged(len in 0usize..(ipc3::MSG_MAX_SIZE - 8), id in any::<u16>(), seed in any::<u8>()) {
        let (sim, mut ctrl, pci) = world(ModelConfig::apl());
        bring_up(&sim, &mut ctrl, &pci);
        let body: Vec<u8> = (0..len).map(|i| (i as u8) ^ seed).collect();
        let cmd = ipc3::glb::TRACE_MSG | ipc3::cmd::TRACE_DMA_POSITION | u32::from(id);
        sim.with_device(|m, _| m.notify3(cmd, &body));
        let mut buf = [0u8; ipc3::MSG_MAX_SIZE];
        let mut got = None;
        for _ in 0..100 {
            sim.advance(core::time::Duration::from_micros(5));
            if let Some(ev) = ctrl.poll(&mut buf).unwrap() {
                got = Some(ev);
                break;
            }
        }
        let Some(Inbound::Notification(Notification::Ipc3 { hdr, len: n })) = got else {
            return Err(TestCaseError::fail(format!("{got:?}")));
        };
        prop_assert_eq!(hdr, CmdHdr::new((8 + len) as u32, cmd));
        prop_assert_eq!(n, 8 + len);
        prop_assert_eq!(&buf[8..n], &body[..]);
    }

    #[test]
    fn ipc4_statuses_become_errors(status in 0u32..(1 << 24)) {
        let (sim, mut ctrl, pci) = world(ModelConfig::lnl());
        bring_up(&sim, &mut ctrl, &pci);
        sim.with_device(|m, _| m.inject(M::ReplyStatus(status)));
        let r = sim.run(ctrl.ipc(
            &sim,
            Request::Ipc4 { header: Header::set_dx(), payload: &ipc4::DxState::core(0, true).to_bytes() },
            &mut [],
            &mut sof::ignore_inbound,
        ));
        if status == 0 {
            prop_assert_eq!(r, Ok(0));
        } else {
            prop_assert_eq!(r, Err(Error::Device(Fault::Ipc4Reply(Status(status)))));
        }
        // The channel is free for the next message either way.
        prop_assert!(!ctrl.channel().is_pending());
    }
}
