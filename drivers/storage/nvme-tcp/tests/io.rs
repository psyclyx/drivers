//! Data-path scenarios: in-capsule writes, R2T-driven H2CData, C2HData
//! reassembly into the caller's buffers, digests, partial stream I/O,
//! many commands in flight.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use nvme_spec::Status;
use nvme_spec::nvm::{ReadWrite, flush};
use nvme_tcp::Data;
use nvme_tcp::error::{Error, Fault};
use nvme_tcp::wire::Digests;
use nvme_tcp_model::ModelConfig;

fn up(m: ModelConfig, digests: Digests) -> (S, Ctrl, IoQ) {
    let cfg = nvme_tcp::Config {
        digests,
        ..config_for(&m)
    };
    let (sim, mut ctrl) = world_with(m, cfg);
    bring_up(&sim, &mut ctrl, 1);
    let q = io_queue(&sim, &ctrl, 1);
    (sim, ctrl, q)
}

/// Write `data` at `slba` and read it back through the queue.
fn roundtrip(sim: &S, q: &mut IoQ, slba: u64, data: &[u8], piece: Option<usize>) {
    let nlb = (data.len() / 512) as u32;
    let mut p = Bufs {
        piece,
        ..Bufs::default()
    };
    let w = q
        .submit(
            ReadWrite::new(1, slba, nlb).write().unwrap(),
            Data::ToController(data.len() as u32),
        )
        .unwrap();
    p.out.insert(w, data.to_vec());
    let c = drive(sim, q, &mut p, 1).expect("write");
    assert_eq!((c[0].cid, c[0].status), (w, Status::SUCCESS));
    let r = q
        .submit(
            ReadWrite::new(1, slba, nlb).read().unwrap(),
            Data::FromController(data.len() as u32),
        )
        .unwrap();
    p.inn.insert(r, vec![0; data.len()]);
    let c = drive(sim, q, &mut p, 1).expect("read");
    assert_eq!((c[0].cid, c[0].status), (r, Status::SUCCESS));
    assert_eq!(p.inn[&r], data);
    let stored = sim.with_device(|t, _| t.storage()[slba as usize * 512..][..data.len()].to_vec());
    assert_eq!(stored, data);
}

#[test]
fn small_write_goes_in_the_capsule() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    // Identify Controller was one C2HData PDU.
    assert_eq!(sim.with_device(|t, _| t.c2h_pdus()), 1);
    roundtrip(&sim, &mut q, 3, &pattern(1, 4096), None);
    assert_eq!(
        sim.with_device(|t, _| t.r2ts()),
        0,
        "4 KiB fits IOCCSZ: no R2T"
    );
    assert_eq!(sim.with_device(|t, _| t.c2h_pdus()), 2);
}

#[test]
fn large_write_follows_r2ts_in_maxh2cdata_pieces() {
    let m = ModelConfig {
        maxh2cdata: 4096,
        r2t_max: 16 * 1024,
        c2h_chunk: 3 * 1024,
        ..ModelConfig::default()
    };
    let (sim, _ctrl, mut q) = up(m, Digests::NONE);
    roundtrip(&sim, &mut q, 100, &pattern(2, 64 * 1024), None);
    // 64 KiB in 16 KiB R2T windows, each in 4 KiB H2CData PDUs.
    assert_eq!(sim.with_device(|t, _| t.r2ts()), 4);
    assert_eq!(sim.with_device(|t, _| t.h2c_pdus()), 16);
    // 64 KiB of C2HData in 3 KiB pieces, after Identify's 4 KiB in two.
    assert_eq!(sim.with_device(|t, _| t.c2h_pdus()), 2 + 22);
    assert_eq!(q.maxh2cdata(), 4096);
}

#[test]
fn digests_both_ways() {
    let m = ModelConfig {
        maxh2cdata: 8192,
        r2t_max: 8192,
        ..ModelConfig::default()
    };
    let (sim, _ctrl, mut q) = up(m, Digests::BOTH);
    roundtrip(&sim, &mut q, 0, &pattern(3, 512), None);
    roundtrip(&sim, &mut q, 8, &pattern(4, 20 * 1024), None);
}

#[test]
fn c2h_success_skips_the_response() {
    let m = ModelConfig {
        c2h_success: true,
        ..ModelConfig::default()
    };
    let (sim, _ctrl, mut q) = up(m, Digests::BOTH);
    roundtrip(&sim, &mut q, 7, &pattern(5, 12 * 1024), None);
}

#[test]
fn trickling_stream_and_scattered_buffers() {
    let m = ModelConfig {
        io_chunk: 7,
        stutter: Some(3),
        maxh2cdata: 4096,
        r2t_max: 6 * 1024,
        c2h_chunk: 5000,
        ..ModelConfig::default()
    };
    let (sim, _ctrl, mut q) = up(m, Digests::BOTH);
    roundtrip(&sim, &mut q, 40, &pattern(6, 16 * 1024), Some(333));
}

#[test]
fn many_commands_in_flight_complete_independently() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    let mut p = Bufs::default();
    let mut writes = Vec::new();
    for i in 0..8u64 {
        let len = if i % 2 == 0 { 2048 } else { 8192 };
        let cid = q
            .submit(
                ReadWrite::new(1, i * 16, len / 512).write().unwrap(),
                Data::ToController(len),
            )
            .unwrap();
        p.out.insert(cid, pattern(i as u8, len as usize));
        writes.push(cid);
    }
    let f = q.submit(flush(1), Data::None).unwrap();
    let mut done = drive(&sim, &mut q, &mut p, 9).unwrap();
    done.sort_by_key(|c| c.cid);
    let mut want: Vec<u16> = writes.iter().copied().chain([f]).collect();
    want.sort_unstable();
    assert_eq!(done.iter().map(|c| c.cid).collect::<Vec<_>>(), want);
    assert!(done.iter().all(|c| c.status.is_success()));
    assert_eq!(q.in_flight(), 0);
    // Then read them all back at once.
    let mut reads = Vec::new();
    for i in 0..8u64 {
        let len = if i % 2 == 0 { 2048 } else { 8192 };
        let cid = q
            .submit(
                ReadWrite::new(1, i * 16, len / 512).read().unwrap(),
                Data::FromController(len),
            )
            .unwrap();
        p.inn.insert(cid, vec![0; len as usize]);
        reads.push((cid, i, len));
    }
    drive(&sim, &mut q, &mut p, 8).unwrap();
    for (cid, i, len) in reads {
        assert_eq!(p.inn[&cid], pattern(i as u8, len as usize), "read {i}");
    }
}

#[test]
fn command_ids_carry_a_generation() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    let mut p = Bufs::default();
    let a = q.submit(flush(1), Data::None).unwrap();
    drive(&sim, &mut q, &mut p, 1).unwrap();
    let b = q.submit(flush(1), Data::None).unwrap();
    // The same slot, the next generation (Linux nvme_cid()).
    assert_eq!(a & 0xfff, b & 0xfff);
    assert_eq!((b >> 12), ((a >> 12) + 1) & 0xf);
    drive(&sim, &mut q, &mut p, 1).unwrap();
}

#[test]
fn errors_complete_with_their_status() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    let mut p = Bufs::default();
    let cid = q
        .submit(
            ReadWrite::new(1, 1 << 20, 1).read().unwrap(),
            Data::FromController(512),
        )
        .unwrap();
    p.inn.insert(cid, vec![0; 512]);
    let c = drive(&sim, &mut q, &mut p, 1).unwrap();
    assert_eq!(c[0].status, Status::LBA_RANGE.with_dnr());
    // The queue is fine afterwards.
    roundtrip(&sim, &mut q, 0, &pattern(9, 512), None);
}

#[test]
fn missing_payload_fails_the_queue() {
    let (sim, _ctrl, mut q) = up(ModelConfig::default(), Digests::NONE);
    let mut p = Bufs::default();
    let cid = q
        .submit(
            ReadWrite::new(1, 0, 1).write().unwrap(),
            Data::ToController(512),
        )
        .unwrap();
    let r = drive(&sim, &mut q, &mut p, 1);
    assert_eq!(r, Err(Error::Device(Fault::Payload { cid, offset: 0 })));
    // The queue stays failed.
    assert_eq!(
        q.poll(&mut p),
        Err(Error::Device(Fault::Payload { cid, offset: 0 }))
    );
}
