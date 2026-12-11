//! Property: random batches of block reads and writes (and the odd
//! out-of-range read) over UAS, several in flight at once and finishing
//! in the disk's shuffled order, leave the disk equal to a shadow copy
//! and every read returns the shadow's bytes. Run with streams
//! (SuperSpeed) and without (high speed, Read/Write Ready).

#![allow(clippy::many_single_char_names)]

mod common;

use core::time::Duration;

use common::*;
use proptest::prelude::*;
use pure_hw::DmaBuffer;
use pure_scsi::{Command, Status};
use pure_usb::wire::ch9::Speed;
use pure_usb_model::ModelConfig;
use pure_usb_model::uas::{ServiceOrder, UasConfig};
use pure_usb_uas::{Config, Submitted, Uas};

const BLOCKS: usize = 256;

#[derive(Debug, Clone)]
struct Op {
    kind: u8,
    off: u8,
    n: u8,
    fill: u8,
}

fn op() -> impl Strategy<Value = Op> {
    (0u8..10, 0u8..4, 1u8..=4, any::<u8>()).prop_map(|(kind, off, n, fill)| Op {
        kind,
        off,
        n,
        fill,
    })
}

fn run(speed: Speed, seed: u64, batches: &[(u8, Vec<Op>)]) -> Result<(), TestCaseError> {
    let mut w = world_with(
        ModelConfig {
            queue_depth: 64,
            ..ModelConfig::default()
        },
        speed,
        UasConfig {
            blocks: BLOCKS,
            order: ServiceOrder::Shuffle(seed),
            ..UasConfig::default()
        },
        |h| h,
    );
    let mut u = w.uas::<16>(Config::LINUX);
    let mut io = w.alloc(Uas::<16>::IOBUF_SIZE);
    let mut shadow: Vec<u8> = (0..BLOCKS * 512).map(|i| (i / 512) as u8).collect();
    let mut bufs: Vec<D> = (0..8).map(|_| w.alloc(4 * 512)).collect();
    for (base, ops) in batches {
        // Disjoint 8-block regions per op of a batch.
        let mut expect = Vec::new();
        for (k, o) in ops.iter().enumerate() {
            let lba = ((usize::from(*base) + k) % 31) * 8 + usize::from(o.off);
            let n = usize::from(o.n);
            let len = n * 512;
            let b = &mut bufs[k];
            let cmd = match o.kind {
                0..=4 => Command::read10(lba as u32, n as u16, false, 512),
                5..=8 => {
                    b.write_bytes(0, &vec![o.fill; len]);
                    shadow[lba * 512..lba * 512 + len].fill(o.fill);
                    Command::write10(lba as u32, n as u16, false, 512)
                }
                _ => Command::read10(5000, 1, false, 512),
            };
            let mut r = req(&cmd, b);
            if let pure_usb::Data::In(s) | pure_usb::Data::Out(s) = &mut r.data {
                s.len = cmd.data_len;
            }
            match w.submit(&mut u, &mut io, &r) {
                Ok(Submitted::Queued(t)) => expect.push((t, k, o.kind, lba, len)),
                other => return Err(TestCaseError::fail(format!("submit: {other:?}"))),
            }
        }
        let done = w.collect(&mut u, &mut io, ops.len(), Duration::from_millis(500));
        prop_assert_eq!(done.len(), ops.len());
        for f in done {
            let &(_, k, kind, lba, len) = expect.iter().find(|e| e.0 == f.tag).expect("known tag");
            if kind == 9 {
                prop_assert_eq!(f.status, Status::CheckCondition);
                prop_assert_eq!(f.sense.map(|s| s.asc), Some(0x21));
                continue;
            }
            prop_assert!(f.is_good(), "{:?}", f);
            prop_assert_eq!(f.transferred as usize, len);
            if kind <= 4 {
                prop_assert_eq!(
                    bytes(&bufs[k], len),
                    shadow[lba * 512..lba * 512 + len].to_vec()
                );
            }
        }
        prop_assert!(u.is_idle());
    }
    let disk = w.disk(|d| d.disk.clone());
    prop_assert!(disk == shadow, "disk differs from shadow");
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn random_block_io_over_streams_matches_shadow(
        seed: u64,
        batches in proptest::collection::vec((any::<u8>(), proptest::collection::vec(op(), 1..=6)), 1..6),
    ) {
        run(Speed::Super, seed, &batches)?;
    }

    #[test]
    fn random_block_io_over_usb2_matches_shadow(
        seed: u64,
        batches in proptest::collection::vec((any::<u8>(), proptest::collection::vec(op(), 1..=6)), 1..6),
    ) {
        run(Speed::High, seed, &batches)?;
    }
}
