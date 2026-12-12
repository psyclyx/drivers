//! Data-path cost with no network behind it: the stream is a byte vector.
//! What remains is the driver's own work per command: build the SGL and
//! the 72-byte CapsuleCmd header (and its digest), hand it to the stream,
//! parse a 24-byte CapsuleResp, look the command id up and release the
//! slot; and the CRC32C digest over a 4 KiB block.
//!
//! * `crc32c_4k`: the data digest of one 4 KiB block.
//! * `flush_round_trip`: submit a Flush, poll until its completion, over a
//!   loopback stream that answers every capsule with a CapsuleResp.
//! * `flush_round_trip_digests`: the same with header digests.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use nvme_spec::nvm::flush;
use nvme_spec::{Cqe, Status};
use nvme_tcp::queue::{Data, NoData, Queue, QueueParams};
use nvme_tcp::stream::{Stream, StreamError};
use nvme_tcp::wire::crc32c;
use nvme_tcp::wire::pdu::{Digests, Header, IcResp, PFV_1_0, pdu_type};

/// A target in a vector: answers ICReq with ICResp and each capsule with
/// a successful CapsuleResp.
struct Loopback {
    digests: Digests,
    rx: Vec<u8>,
    pos: usize,
    pending: Vec<u8>,
}

impl Stream for Loopback {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, StreamError> {
        let n = buf.len().min(self.rx.len() - self.pos);
        if n == 0 {
            self.rx.clear();
            self.pos = 0;
            return Err(StreamError::WouldBlock);
        }
        buf[..n].copy_from_slice(&self.rx[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
    fn write(&mut self, buf: &[u8]) -> Result<usize, StreamError> {
        self.pending.extend_from_slice(buf);
        while self.pending.len() >= 8 {
            let plen = u32::from_le_bytes(self.pending[4..8].try_into().unwrap()) as usize;
            if self.pending.len() < plen {
                break;
            }
            if self.pending[0] == pdu_type::ICREQ {
                let r = IcResp {
                    pfv: PFV_1_0,
                    cpda: 0,
                    digests: self.digests,
                    maxh2cdata: 65536,
                };
                self.rx.extend_from_slice(&r.to_bytes());
            } else {
                let cid = u16::from_le_bytes([self.pending[10], self.pending[11]]);
                let hd = self.digests.header_len();
                let h = Header {
                    kind: pdu_type::RSP,
                    flags: u8::from(self.digests.header),
                    hlen: 24,
                    pdo: 0,
                    plen: 24 + hd,
                };
                let start = self.rx.len();
                self.rx.extend_from_slice(&h.to_bytes());
                self.rx
                    .extend_from_slice(Cqe::new(cid, 1, 0, Status::SUCCESS, false, 0).as_bytes());
                if self.digests.header {
                    let d = crc32c::crc32c(&self.rx[start..start + 24]);
                    self.rx.extend_from_slice(&d.to_le_bytes());
                }
            }
            self.pending.drain(..plen);
        }
        Ok(buf.len())
    }
}

fn queue(digests: Digests) -> Queue<Loopback, 64> {
    let mut q = Queue::new(
        Loopback {
            digests,
            rx: Vec::with_capacity(4096),
            pos: 0,
            pending: Vec::with_capacity(4096),
        },
        QueueParams {
            qid: 1,
            digests,
            inline_max: 4096,
        },
    );
    q.start().unwrap();
    while !q.is_established() {
        q.poll(&mut NoData).unwrap();
    }
    q
}

/// One command's round trip: the probe a reader inspects with `--emit asm`.
#[inline(never)]
fn round_trip(q: &mut Queue<Loopback, 64>) -> u16 {
    let cid = q.submit(flush(1), Data::None).unwrap();
    loop {
        if let Some(c) = q.poll(&mut NoData).unwrap() {
            return c.cid ^ cid;
        }
    }
}

fn bench(c: &mut Criterion) {
    let block = vec![0x5au8; 4096];
    let mut g = c.benchmark_group("nvme-tcp");
    g.throughput(Throughput::Bytes(4096));
    g.bench_function("crc32c_4k", |b| {
        b.iter(|| crc32c::crc32c(black_box(&block)));
    });
    g.throughput(Throughput::Elements(1));
    let mut q = queue(Digests::NONE);
    g.bench_function("flush_round_trip", |b| {
        b.iter(|| round_trip(black_box(&mut q)));
    });
    let mut q = queue(Digests::BOTH);
    g.bench_function("flush_round_trip_digests", |b| {
        b.iter(|| round_trip(black_box(&mut q)));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
