//! Every message the host sends on the MHI `IPCR` channel, byte for byte,
//! laid into a dirty buffer: the QRTR envelope [`QmiClient`] writes and
//! each WLFW request, with its TLV order. The expected bytes are literals,
//! so these tests do not depend on the codecs behind the encoders.
#![allow(clippy::unwrap_used)]

use ath11k::qmi::{QmiClient, QmiRx};
use ath11k::wire::ce::{CePipeConfig, PipeDir, ServiceToPipe};
use ath11k::wire::qmi::{
    self, BdfSegment, HostCap, MemRequest, MemSeg, Mlo, MloChip, PhyCap, QmiStr, ShadowTlv,
    TargetCap, bdf_type, mode, msg,
};

/// What `f` lays into a buffer of `0xa5`; nothing past its length changes.
fn laid<E: core::fmt::Debug>(f: impl FnOnce(&mut [u8]) -> Result<usize, E>) -> Vec<u8> {
    let mut b = vec![0xa5u8; 7000];
    let n = f(&mut b).unwrap();
    assert!(b[n..].iter().all(|&x| x == 0xa5));
    b.truncate(n);
    b
}

/// A QRTR v1 packet: header words, then the padded payload.
fn packet(ty: u32, src: [u32; 2], confirm: u32, dst: [u32; 2], payload: &[u8]) -> Vec<u8> {
    let len = payload.len() as u32;
    let words = [1, ty, src[0], src[1], confirm, len, dst[0], dst[1]];
    let mut b: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    b.extend_from_slice(payload);
    b.resize(b.len().next_multiple_of(4), 0);
    b
}

const CTRL: u32 = 0xffff_fffe;
const BCAST: u32 = 0xffff_ffff;

fn words(w: [u32; 5]) -> Vec<u8> {
    w.iter().flat_map(|w| w.to_le_bytes()).collect()
}

/// A client whose firmware (node 7, port 0x51) announced WLFW instance 1.
fn announced() -> QmiClient {
    let mut c = QmiClient::new(1);
    let new = packet(
        4,
        [7, CTRL],
        0,
        [BCAST, CTRL],
        &words([4, 0x45, 0x101, 7, 0x51]),
    );
    let d = c.on_packet(&new, &mut [0; 64]).unwrap();
    assert!(matches!(d.rx, QmiRx::ServerUp(_)));
    assert_eq!(d.reply, 0);
    c
}

#[test]
fn hello_is_answered() {
    let mut c = QmiClient::new(1);
    let hello = packet(2, [7, CTRL], 0, [BCAST, CTRL], &words([2, 0, 0, 0, 0]));
    let mut reply = [0xa5; 64];
    let d = c.on_packet(&hello, &mut reply).unwrap();
    assert_eq!(d.rx, QmiRx::Nothing);
    #[rustfmt::skip]
    assert_eq!(reply[..d.reply], [
        1, 0, 0, 0, // version
        2, 0, 0, 0, // HELLO
        1, 0, 0, 0, 0xfe, 0xff, 0xff, 0xff, // from node 1, control port
        0, 0, 0, 0, // confirm_rx
        20, 0, 0, 0, // size
        7, 0, 0, 0, 0xfe, 0xff, 0xff, 0xff, // to node 7, control port
        2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ]);
}

#[test]
fn request_and_resume_tx() {
    let mut c = announced();
    let mut up = [0xa5; 64];
    let n = c
        .request(&mut up, msg::WLAN_INI, |b, t| qmi::wlan_ini(b, t, true))
        .unwrap();
    #[rustfmt::skip]
    assert_eq!(up[..n], [
        1, 0, 0, 0, // version
        1, 0, 0, 0, // DATA
        1, 0, 0, 0, 0, 0x40, 0, 0, // from node 1, port 0x4000
        0, 0, 0, 0, // confirm_rx
        11, 0, 0, 0, // size, before padding
        7, 0, 0, 0, 0x51, 0, 0, 0, // to node 7, port 0x51
        0, 1, 0, 0x2f, 0, 4, 0, 0x10, 1, 0, 1, // WLAN_INI, transaction 1
        0, // pad
    ]);
    assert_eq!(up[n], 0xa5);

    let answer = [2, 1, 0, 0x2f, 0, 7, 0, 2, 4, 0, 0, 0, 0, 0];
    let mut reply = [0xa5; 64];
    let d = c
        .on_packet(&packet(1, [7, 0x51], 1, [1, 0x4000], &answer), &mut reply)
        .unwrap();
    assert_eq!(
        d.rx,
        QmiRx::Response {
            msg: msg::WLAN_INI,
            result: Ok(()),
            msg_at: (32, 46)
        }
    );
    #[rustfmt::skip]
    assert_eq!(reply[..d.reply], [
        1, 0, 0, 0, // version
        7, 0, 0, 0, // RESUME_TX
        1, 0, 0, 0, 0, 0x40, 0, 0, // from the port written to
        0, 0, 0, 0, // confirm_rx
        20, 0, 0, 0, // size
        7, 0, 0, 0, 0x51, 0, 0, 0, // to the sender
        7, 0, 0, 0, 1, 0, 0, 0, 0, 0x40, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ]);

    // The next request takes the next transaction.
    let n = c
        .request(&mut up, msg::CAP, |b, t| qmi::empty_request(b, t, msg::CAP))
        .unwrap();
    assert_eq!(n, 40);
    assert_eq!(up[32..n], [0, 2, 0, 0x24, 0, 0, 0, 0]);
}

/// Packets that mean nothing to the client do not end the boot: types it
/// does not know (Linux queues them and nobody reads them), and short or
/// foreign announcements.
#[test]
fn uninteresting_packets_are_skipped() {
    let mut c = announced();
    for ty in [8, 9, 12, 13, 99] {
        let p = packet(ty, [7, CTRL], 0, [BCAST, CTRL], &words([ty, 0, 0, 0, 0]));
        let d = c.on_packet(&p, &mut [0; 64]).unwrap();
        assert_eq!((d.rx, d.reply), (QmiRx::Nothing, 0), "type {ty}");
    }
    for body in [
        words([4, 0x45, 0x201, 7, 9]),
        words([4, 0x46, 0x101, 7, 9]),
        words([4, 0x45, 0x101, 7, 9])[..16].to_vec(),
    ] {
        let p = packet(4, [7, CTRL], 0, [BCAST, CTRL], &body);
        assert_eq!(c.on_packet(&p, &mut [0; 64]).unwrap().rx, QmiRx::Nothing);
    }
    // A QMI message of a kind that does not exist.
    let p = packet(1, [7, 0x51], 1, [1, 0x4000], &[1, 0, 0, 0x21, 0, 0, 0]);
    let d = c.on_packet(&p, &mut [0; 64]).unwrap();
    assert_eq!((d.rx, d.reply), (QmiRx::Nothing, 52));
    assert!(c.server().is_some());
    // Another node's BYE is not ours; the firmware's is.
    let bye = |node| packet(3, [node, CTRL], 0, [BCAST, CTRL], &words([3, 0, 0, 0, 0]));
    assert_eq!(
        c.on_packet(&bye(8), &mut [0; 64]).unwrap().rx,
        QmiRx::Nothing
    );
    assert_eq!(
        c.on_packet(&bye(7), &mut [0; 64]).unwrap().rx,
        QmiRx::ServerDown
    );
    let mut c = announced();
    let del = |port| {
        packet(
            5,
            [7, CTRL],
            0,
            [BCAST, CTRL],
            &words([5, 0x45, 0x101, 7, port]),
        )
    };
    assert_eq!(
        c.on_packet(&del(9), &mut [0; 64]).unwrap().rx,
        QmiRx::Nothing
    );
    assert_eq!(
        c.on_packet(&del(0x51), &mut [0; 64]).unwrap().rx,
        QmiRx::ServerDown
    );
}

#[test]
#[rustfmt::skip]
fn registrations() {
    let client = [0x15, 4, 0, 0x4c, 0x45, 0x4e, 0x4b];
    assert_eq!(laid(|b| qmi::ind_register(b, 0x102, false)), [
        &[0, 2, 1, 0x20, 0, 19, 0][..],
        &[0x10, 1, 0, 1], &client, &[0x18, 1, 0, 1, 0x1b, 1, 0, 1],
    ].concat());
    assert_eq!(laid(|b| qmi::ind_register(b, 1, true)), [
        &[0, 1, 0, 0x20, 0, 27, 0][..],
        &[0x10, 1, 0, 1], &client,
        &[0x16, 1, 0, 1, 0x17, 1, 0, 1, 0x18, 1, 0, 1, 0x1b, 1, 0, 1],
    ].concat());
    assert_eq!(laid(|b| qmi::ind_register_cnss(b, 1)), [
        &[0, 1, 0, 0x20, 0, 51, 0][..], &[0x14, 1, 0, 1], &client,
        &[0x16, 1, 0, 1, 0x17, 1, 0, 1, 0x18, 1, 0, 1, 0x1b, 1, 0, 1],
        &[0x1c, 1, 0, 1, 0x1d, 1, 0, 1, 0x1e, 1, 0, 1, 0x1f, 1, 0, 1],
        &[0x21, 1, 0, 1, 0x25, 1, 0, 1],
    ].concat());
}

#[test]
#[rustfmt::skip]
fn host_cap_of_ath12k() {
    let chip = |n: u8| MloChip {
        chip_id: n,
        num_local_links: 2,
        hw_link_id: [n + 1, n + 2],
        valid_mlo_link_id: [1, 0],
    };
    let c = HostCap {
        num_clients: Some(1),
        nm_modem: Some(4),
        mlo: Some(Mlo {
            chip_id: 0x102,
            group_id: 3,
            max_peer: 0x20,
            num_chips: 1,
            chips: [chip(0x10), chip(0x20), chip(0x30)],
        }),
        feature_list: Some(0x0807_0605_0403_0201),
        dynamic_mem_support: Some(1),
        ..HostCap::default()
    };
    assert_eq!(laid(|b| c.encode(b, 2)), [
        &[0, 2, 0, 0x34, 0, 69, 0][..],
        &[0x10, 4, 0, 1, 0, 0, 0, 0x13, 1, 0, 4],
        &[0x21, 1, 0, 1, 0x22, 2, 0, 2, 1, 0x23, 1, 0, 3, 0x24, 2, 0, 0x20, 0, 0x25, 1, 0, 1],
        &[0x26, 18, 0],
        &[0x10, 2, 0x11, 0x12, 1, 0, 0x20, 2, 0x21, 0x22, 1, 0, 0x30, 2, 0x31, 0x32, 1, 0],
        &[0x27, 8, 0, 1, 2, 3, 4, 5, 6, 7, 8, 0x33, 1, 0, 1],
    ].concat());
}

#[test]
#[rustfmt::skip]
fn wlan_cfg_both_shadow_forms() {
    let pipe = |pipe, dir, flags| CePipeConfig { pipe, dir, nentries: 32, nbytes_max: 0xdc0, flags };
    let pipes = [pipe(0, PipeDir::Out, 0), pipe(1, PipeDir::In, 8)];
    let services = [
        ServiceToPipe { service: 0x100, dir: PipeDir::Out, pipe: 3 },
        ServiceToPipe { service: 0x300, dir: PipeDir::In, pipe: 1 },
    ];
    let head = |n: u8| [
        &[0, 1, 0, 0x23, 0, n, 0][..],
        &[0x10, 3, 0, b'W', b'I', b'N'],
        &[0x11, 41, 0, 2],
        &[0, 0, 0, 0, 2, 0, 0, 0, 32, 0, 0, 0, 0xc0, 0x0d, 0, 0, 0, 0, 0, 0],
        &[1, 0, 0, 0, 1, 0, 0, 0, 32, 0, 0, 0, 0xc0, 0x0d, 0, 0, 8, 0, 0, 0],
        &[0x12, 25, 0, 2],
        &[0, 1, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0],
        &[0, 3, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0],
    ].concat();
    let lay = |shadow: &[u32], tlv| laid(|b| qmi::wlan_cfg(b, 1, "WIN", &pipes, &services, shadow, tlv));
    assert_eq!(lay(&[], ShadowTlv::V2), head(78));
    let shadow = [0x00a0_0400, 0x0123_4567];
    let regs = [9, 0, 2, 0x00, 0x04, 0xa0, 0, 0x67, 0x45, 0x23, 0x01];
    assert_eq!(lay(&shadow, ShadowTlv::V2), [&head(90)[..], &[0x14], &regs].concat());
    assert_eq!(lay(&shadow, ShadowTlv::V3), [&head(90)[..], &[0x17], &regs].concat());
}

#[test]
#[rustfmt::skip]
fn bdf_downloads() {
    let part = BdfSegment { file_id: 0x106, total_size: 9, seg_id: 2, data: Some(&[5, 6, 7]), end: false, bdf_type: bdf_type::ELF };
    assert_eq!(laid(|b| part.encode(b, 4)), [
        &[0, 4, 0, 0x25, 0, 41, 0, 1, 1, 0, 1][..],
        &[0x10, 4, 0, 6, 1, 0, 0, 0x11, 4, 0, 9, 0, 0, 0, 0x12, 4, 0, 2, 0, 0, 0],
        &[0x13, 5, 0, 3, 0, 5, 6, 7],
        &[0x14, 1, 0, 0, 0x15, 1, 0, 1],
    ].concat());
    let eeprom = BdfSegment::chunks(1, bdf_type::EEPROM, &[]).next().unwrap();
    assert_eq!(laid(|b| eeprom.encode(b, 5)), [
        &[0, 5, 0, 0x25, 0, 33, 0, 1, 1, 0, 1][..],
        &[0x10, 4, 0, 1, 0, 0, 0, 0x11, 4, 0, 64, 0, 0, 0, 0x12, 4, 0, 0, 0, 0, 0],
        &[0x14, 1, 0, 1, 0x15, 1, 0, 3],
    ].concat());
    // A full segment: the largest message, its length above one byte.
    let data = vec![0x3c; qmi::MAX_DATA_SIZE];
    let full = BdfSegment { data: Some(&data), ..part };
    let b = laid(|b| full.encode(b, 6));
    assert_eq!(b.len(), qmi::BDF_DOWNLOAD_MAX);
    assert_eq!(b[..7], [0, 6, 0, 0x25, 0, 0x26, 0x18]);
    assert_eq!(b[32..37], [0x13, 0x02, 0x18, 0x00, 0x18]);
    assert_eq!(b[37..37 + 6144], data);
    assert_eq!(b[37 + 6144..], [0x14, 1, 0, 0, 0x15, 1, 0, 1]);
}

#[test]
#[rustfmt::skip]
fn small_requests() {
    assert_eq!(laid(|b| qmi::empty_request(b, 0x1234, msg::PHY_CAP)), [0, 0x34, 0x12, 0x57, 0, 0, 0]);
    assert_eq!(laid(|b| qmi::wlan_ini(b, 1, false)), [0, 1, 0, 0x2f, 0, 4, 0, 0x10, 1, 0, 0]);
    assert_eq!(laid(|b| qmi::wlan_mode(b, 1, mode::OFF)), [
        0, 1, 0, 0x22, 0, 11, 0, 1, 4, 0, 4, 0, 0, 0, 0x10, 1, 0, 0,
    ]);
    assert_eq!(laid(|b| qmi::m3_info(b, 1, 0x1_2345_6000, 0x8000)), [
        0, 1, 0, 0x3c, 0, 18, 0,
        1, 8, 0, 0x00, 0x60, 0x45, 0x23, 1, 0, 0, 0,
        2, 4, 0, 0x00, 0x80, 0, 0,
    ]);
    let part = BdfSegment { file_id: 0, total_size: 9, seg_id: 2, data: Some(&[5, 6, 7]), end: true, bdf_type: 0 };
    assert_eq!(laid(|b| qmi::qdss_config(b, 1, &part)), [
        0, 1, 0, 0x44, 0, 26, 0,
        0x10, 4, 0, 9, 0, 0, 0, 0x11, 4, 0, 2, 0, 0, 0,
        0x12, 5, 0, 3, 0, 5, 6, 7, 0x13, 1, 0, 1,
    ]);
    assert_eq!(laid(|b| qmi::respond_mem(b, 3, &[])), [0, 3, 0, 0x36, 0, 4, 0, 1, 1, 0, 0]);
}

/// What the model's firmware sends.
#[test]
#[rustfmt::skip]
fn firmware_side() {
    let mem = MemRequest::new(&[MemSeg { size: 0x4_0000, ty: 1 }, MemSeg { size: 0x1000, ty: 4 }]).unwrap();
    assert_eq!(laid(|b| mem.encode(b)), [
        4, 0, 0, 0x35, 0, 22, 0, 1, 19, 0, 2,
        0, 0, 4, 0, 1, 0, 0, 0, 0,
        0, 0x10, 0, 0, 4, 0, 0, 0, 0,
    ]);
    let phy = PhyCap { num_phy: Some(2), board_id: Some(0x106), single_chip_mlo_support: Some(1), dynamic_ddr_support: Some(0) };
    assert_eq!(laid(|b| phy.encode(b, 8)), [
        2, 8, 0, 0x57, 0, 26, 0, 2, 4, 0, 0, 0, 0, 0,
        0x10, 1, 0, 2, 0x11, 4, 0, 6, 1, 0, 0, 0x13, 1, 0, 1, 0x17, 1, 0, 0,
    ]);
    let cap = TargetCap {
        chip_id: 1, chip_family: 2, board_id: 3, soc_id: 4, fw_version: 5,
        fw_build_timestamp: QmiStr::new(b"now"), fw_build_id: QmiStr::new(b"id"), eeprom_caldata: 6,
    };
    assert_eq!(laid(|b| cap.encode(b, 9)), [
        &[2, 9, 0, 0x24, 0, 55, 0, 2, 4, 0, 0, 0, 0, 0][..],
        &[0x10, 8, 0, 1, 0, 0, 0, 2, 0, 0, 0, 0x11, 4, 0, 3, 0, 0, 0, 0x12, 4, 0, 4, 0, 0, 0],
        &[0x13, 8, 0, 5, 0, 0, 0, 3, b'n', b'o', b'w', 0x14, 2, 0, b'i', b'd'],
        &[0x19, 4, 0, 6, 0, 0, 0],
    ].concat());
}
