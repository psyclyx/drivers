//! Data-path cost of UAS against `hw::NopHal` with `HostDma`
//! memory and a host whose `submit` accepts and does nothing: what is
//! left is the crate's own work per command (`pure-xhci`'s bench
//! measures the ring and doorbell half).
//!
//! Measured:
//!
//! * `command_iu`: building a READ(10) Command IU (`CommandIu::new` +
//!   `to_bytes`).
//! * `status_decode`: decoding a 16-byte Sense IU header.
//! * `submit_streams`: `submit` of a READ(10) with streams: lowest free
//!   tag, Command IU into the slot, status read + data-in + Command IU
//!   handed to the host (three submits), state bits.
//! * `cycle_streams`: one whole command with streams: `submit`, then the
//!   three completions (command, data-in, a GOOD Sense IU read from the
//!   slot) through `on_completion` to `Finished`.
//! * `cycle_usb2`: the same without streams: `submit` (status read +
//!   Command IU), Read Ready (submits data-in and a new status read), the
//!   data completion, and the Sense IU. Includes writing the two IUs
//!   into the slot, as the device would.

#![allow(missing_docs, clippy::missing_panics_doc)]

use core::future::{Future, ready};
use core::time::Duration;

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use hw::dma::HostDma;
use hw::{ArrayMmio, BusAddr, DmaBuffer, NopHal, Segment};
use scsi::{Command, Lun};
use usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, PortOp, Topology, Transfer,
    TransferError,
};
use usb::wire::ch9::{SetupPacket, Speed};
use usb::wire::hub::{PortChange, PortStatus};
use usb_uas::detect::{Pipe, PipeSource, Pipes, UasInterface};
use usb_uas::tags::{Kind, token};
use usb_uas::wire::{CommandIu, SenseIu, StatusIu};
use usb_uas::{Config, Request, SLOT, Submitted, Uas};

type Dma = HostDma<Vec<u8>>;
type Nop = NopHal<ArrayMmio<4>, Dma>;

/// A host that accepts every transfer and never completes one.
struct NopHost;

impl HostController for NopHost {
    fn root_ports(&self) -> u8 {
        0
    }
    fn root_port_is_usb3(&self, _: u8) -> bool {
        false
    }
    fn root_port_status(&self, _: u8) -> Option<(PortStatus, PortChange)> {
        None
    }
    fn root_port_op(&mut self, _: u8, _: PortOp) -> Result<(), TransferError> {
        Ok(())
    }
    fn enable_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: Topology,
        _: Speed,
        _: Duration,
    ) -> impl Future<Output = Result<DeviceHandle, TransferError>> {
        ready(Ok(DeviceHandle(1)))
    }
    fn address_device_bsr<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn address_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> impl Future<Output = Result<u8, TransferError>> {
        ready(Ok(1))
    }
    fn set_ep0_max_packet<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u16,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn control<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: SetupPacket,
        _: Option<Segment>,
        _: Duration,
    ) -> impl Future<Output = Result<u32, TransferError>> {
        ready(Ok(0))
    }
    fn configure_endpoints<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: &[EndpointInfo],
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn update_hub_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: HubInfo,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn reset_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn disable_device<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn reset_endpoint<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    #[inline]
    fn submit<H: hw::Barrier>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        x: Transfer,
    ) -> Result<(), TransferError> {
        black_box(x);
        Ok(())
    }
    #[inline]
    fn submit_stream<H: hw::Barrier>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        x: Transfer,
        s: u16,
    ) -> Result<(), TransferError> {
        black_box((x, s));
        Ok(())
    }
    fn poll<H: hw::Barrier>(&mut self, _: &H) -> usb::Polled {
        usb::Polled::Idle
    }
    fn take_completion(&mut self, _: DeviceHandle, _: u8) -> Option<Completion> {
        None
    }
    fn take_any_completion(&mut self) -> Option<Completion> {
        None
    }
    fn cancel<H: hw::Sleep + hw::Barrier + hw::Diag>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        ready(Ok(()))
    }
    fn take_port_changes(&mut self) -> u64 {
        0
    }
}

const DEV: DeviceHandle = DeviceHandle(1);

fn intf() -> UasInterface {
    let p = |a| Pipe {
        address: a,
        max_streams: 256,
    };
    UasInterface {
        interface: 0,
        alt: 1,
        pipes: Pipes {
            command: p(0x01),
            status: p(0x82),
            data_in: p(0x83),
            data_out: p(0x04),
        },
        source: PipeSource::Descriptors,
    }
}

fn completion(ep: u8, kind: Kind, index: u16, n: u32) -> Completion {
    Completion {
        device: DEV,
        endpoint: ep,
        token: token(kind, index),
        transferred: n,
        status: Ok(()),
    }
}

fn bench(c: &mut Criterion) {
    let hal = Nop::new();
    let mut host = NopHost;
    let mut g = c.benchmark_group("uas");
    g.throughput(Throughput::Elements(1));

    let read = Command::read10(0x1234, 8, false, 512);
    let lun = Lun::from_u64(0);
    g.bench_function("command_iu", |b| {
        b.iter(|| CommandIu::new(black_box(5), black_box(lun), black_box(&read.cdb)).to_bytes());
    });

    let good = SenseIu {
        tag: 1,
        status_qualifier: 0,
        status: 0,
        length: 0,
    }
    .header();
    g.bench_function("status_decode", |b| {
        b.iter(|| StatusIu::parse(black_box(&good), black_box(16)));
    });

    let data = Segment::new(BusAddr(0x10_0000), 4096);
    let req = Request::new(0, &read, data);

    // Streams.
    let mut u = Uas::<32>::from_parts(DEV, true, intf(), Config::LINUX);
    u.set_queue(&hal, 256, true).unwrap();
    let mut io = HostDma::new(vec![0u8; Uas::<32>::IOBUF_SIZE], BusAddr(0x1000));
    io.write_bytes(SLOT - SenseIu::MAX, &good);
    g.bench_function("submit_streams", |b| {
        b.iter(|| {
            let r = u.submit(&mut host, &hal, &mut io, black_box(&req)).unwrap();
            // Free the tag again without completions: a reset-style zap.
            u.zap_pending(usb_uas::HostByte::Reset, |f| {
                black_box(f);
            });
            r
        });
    });

    g.bench_function("cycle_streams", |b| {
        b.iter(|| {
            let Submitted::Queued(tag) =
                u.submit(&mut host, &hal, &mut io, black_box(&req)).unwrap()
            else {
                unreachable!()
            };
            let mut out = None;
            for c in [
                completion(0x01, Kind::Command, tag, 32),
                completion(0x83, Kind::DataIn, tag, 4096),
                completion(0x82, Kind::Status, tag - 1, 16),
            ] {
                if let Some(f) = u.on_completion(&mut host, &hal, &mut io, &c) {
                    out = Some(f);
                }
            }
            black_box(out.unwrap())
        });
    });

    // USB 2: no streams, Read Ready first. Status reads come from a pool;
    // with one command in flight both reads (before and after Read Ready)
    // use slot 0.
    let mut u2 = Uas::<32>::from_parts(DEV, false, intf(), Config::LINUX);
    u2.set_queue(&hal, 32, false).unwrap();
    let rr = StatusIu::ready_bytes(false, 1);
    let slot0 = CommandIu::SIZE;
    g.bench_function("cycle_usb2", |b| {
        b.iter(|| {
            let Submitted::Queued(tag) = u2
                .submit(&mut host, &hal, &mut io, black_box(&req))
                .unwrap()
            else {
                unreachable!()
            };
            assert!(
                u2.on_completion(
                    &mut host,
                    &hal,
                    &mut io,
                    &completion(0x01, Kind::Command, tag, 32)
                )
                .is_none()
            );
            io.write_bytes(slot0, &rr);
            assert!(
                u2.on_completion(
                    &mut host,
                    &hal,
                    &mut io,
                    &completion(0x82, Kind::Status, 0, 4)
                )
                .is_none()
            );
            assert!(
                u2.on_completion(
                    &mut host,
                    &hal,
                    &mut io,
                    &completion(0x83, Kind::DataIn, tag, 4096)
                )
                .is_none()
            );
            io.write_bytes(slot0, &good);
            black_box(
                u2.on_completion(
                    &mut host,
                    &hal,
                    &mut io,
                    &completion(0x82, Kind::Status, 0, 16),
                )
                .unwrap(),
            )
        });
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
