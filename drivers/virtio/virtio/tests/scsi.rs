//! virtio-scsi against the model: probe and configure, the disk commands
//! `sd` issues (INQUIRY, READ CAPACITY, READ/WRITE, SYNCHRONIZE CACHE)
//! with data compared, CHECK CONDITION with sense, transport responses,
//! task management and asynchronous notification on the control queue,
//! the event queue, several request queues.

mod common;

use ::scsi::sense::asc;
use ::scsi::{
    Command, Inquiry, PeripheralType, ReadCapacity10, ReadCapacity16, Sense, SenseKey, Status,
};
use common::*;
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use virtio::Error;
use virtio::ring::Virtqueue;
use virtio::scsi::wire::{self as sw, AnReq, CmdResp, EVENT_LEN, Event, EventKind, Lun, Response};
use virtio::scsi::{self, ReqBuf, Request, ScsiDevice, ScsiFeatures, Transfer, control, event};
use virtio_model::{Backend, Fault, ModelConfig};

/// A virtio-scsi host brought up with its control, event and request
/// queues live.
struct ScsiWorld {
    sim: S,
    ctrl: Ctrl,
    dev: ScsiDevice,
    cvq: SplitQ,
    evq: SplitQ,
    reqs: Vec<SplitQ>,
    area: Dma,
    cbuf: Dma,
    tag: u64,
}

const BS: usize = 512;

impl ScsiWorld {
    fn new(cfg: ModelConfig) -> Self {
        let (sim, mut ctrl) = world(cfg);
        bring_up(&sim, &mut ctrl, Backend::Scsi);
        let mut dev = ScsiDevice::identify(&ctrl).expect("scsi probe");
        let cvq = split_queue(&sim, &ctrl, scsi::CTRL_QUEUE, 16);
        let evq = split_queue(&sim, &ctrl, scsi::EVENT_QUEUE, 16);
        setup(&sim, &mut ctrl, &cvq).expect("setup ctrl");
        setup(&sim, &mut ctrl, &evq).expect("setup event");
        let mut live = vec![scsi::CTRL_QUEUE, scsi::EVENT_QUEUE];
        let mut reqs = Vec::new();
        for i in 0..dev.num_queues() {
            let qi = dev.req_queue(i).expect("request queue");
            let q = split_queue(&sim, &ctrl, qi, 64);
            setup(&sim, &mut ctrl, &q).expect("setup request");
            live.push(qi);
            reqs.push(q);
        }
        dev.configure(&ctrl);
        go_live(&sim, &mut ctrl, &live);
        let area = sim.alloc(ReqBuf::LEN, 64);
        let cbuf = sim.alloc(control::LEN, 64);
        Self {
            sim,
            ctrl,
            dev,
            cvq,
            evq,
            reqs,
            area,
            cbuf,
            tag: 1,
        }
    }

    fn exec_on(
        &mut self,
        q: usize,
        lun: Lun,
        cdb: &[u8],
        out: &[Segment],
        inp: &[Segment],
    ) -> Result<CmdResp, Error> {
        let tag = self.tag;
        self.tag += 1;
        let xfer = Transfer {
            req: Request::new(lun, tag, cdb),
            data_out: out,
            data_in: inp,
        };
        let t = *self.ctrl.timeouts();
        self.sim.run(scsi::exec(
            &self.sim,
            &mut self.reqs[q],
            &ReqBuf { offset: 0 },
            &mut self.area,
            &xfer,
            tag as u32,
            &t,
        ))
    }

    /// A data-in command on queue 0; returns the response and the bytes.
    fn data_in(&mut self, lun: Lun, cmd: &Command) -> (CmdResp, Vec<u8>) {
        let len = (cmd.data_len as usize).max(1);
        let buf = self.sim.alloc(len, 512);
        let seg = Segment::new(buf.bus_addr(), cmd.data_len);
        let segs: &[Segment] = if cmd.data_len == 0 { &[] } else { &[seg] };
        let r = self
            .exec_on(0, lun, cmd.cdb.as_bytes(), &[], segs)
            .expect("transport ok");
        let mut v = vec![0u8; cmd.data_len as usize];
        buf.sync_for_cpu(0, cmd.data_len as usize);
        buf.read_bytes(0, &mut v);
        (r, v)
    }

    fn no_data(&mut self, lun: Lun, cmd: &Command) -> CmdResp {
        self.exec_on(0, lun, cmd.cdb.as_bytes(), &[], &[])
            .expect("transport ok")
    }

    fn write_on(&mut self, q: usize, lun: Lun, cmd: &Command, bytes: &[u8]) -> CmdResp {
        let mut buf = self.sim.alloc(bytes.len(), 512);
        buf.write_bytes(0, bytes);
        buf.sync_for_device(0, bytes.len());
        let seg = Segment::new(buf.bus_addr(), bytes.len() as u32);
        self.exec_on(q, lun, cmd.cdb.as_bytes(), &[seg], &[])
            .expect("transport ok")
    }

    fn read_on(&mut self, q: usize, lun: Lun, cmd: &Command) -> (CmdResp, Vec<u8>) {
        let buf = self.sim.alloc(cmd.data_len as usize, 512);
        let seg = Segment::new(buf.bus_addr(), cmd.data_len);
        let r = self
            .exec_on(q, lun, cmd.cdb.as_bytes(), &[], &[seg])
            .expect("transport ok");
        let mut v = vec![0u8; cmd.data_len as usize];
        buf.sync_for_cpu(0, cmd.data_len as usize);
        buf.read_bytes(0, &mut v);
        (r, v)
    }

    /// The sense of the last response in the request area.
    fn sense(&self, resp: &CmdResp) -> Sense {
        let mut b = [0u8; sw::SENSE_SIZE];
        let n = ReqBuf { offset: 0 }.sense(&self.area, resp, &mut b);
        Sense::normalize(&b[..n]).expect("sense")
    }
}

fn disk() -> Lun {
    Lun::new(0, 0).unwrap()
}

#[test]
fn probe_reads_linux_defaults_and_configure_writes_sizes() {
    let (sim, mut ctrl) = world(ModelConfig::scsi());
    bring_up(&sim, &mut ctrl, Backend::Scsi);
    // The device forgot the sizes; probe reads what is there.
    sim.with_device(|m, _| {
        m.scsi_mut().sense_size = 0;
        m.scsi_mut().cdb_size = 0;
    });
    let mut d = ScsiDevice::identify(&ctrl).unwrap();
    assert_eq!(d.num_queues(), 2);
    assert_eq!(d.seg_max(), 126);
    assert_eq!(d.max_sectors(), 0xffff);
    assert_eq!(d.cmd_per_lun(1024), 128);
    assert_eq!(d.num_targets(), 256);
    assert_eq!(d.max_lun(), 16383);
    assert_eq!(d.max_channel(), 0);
    assert_eq!(d.event_info_size(), EVENT_LEN as u32);
    assert_eq!((d.sense_size(), d.cdb_size()), (0, 0));
    assert_eq!(d.num_virtqueues(), 4);
    assert_eq!(d.req_queue(1), Ok(3));
    assert!(d.req_queue(2).is_err());
    assert_eq!(d.features(), ScsiFeatures::SUPPORTED);
    sim.clear_trace();
    d.configure(&ctrl);
    assert_eq!((d.sense_size(), d.cdb_size()), (96, 32));
    sim.with_device(|m, _| {
        assert_eq!(m.scsi().sense_size, 96);
        assert_eq!(m.scsi().cdb_size, 32);
    });
    let t = sim.trace();
    let cdb_at = virtio_model::DEVICE_OFF + sw::config::CDB_SIZE;
    let sense_at = virtio_model::DEVICE_OFF + sw::config::SENSE_SIZE;
    let c = sim::trace::find_write(&t, cdb_at, |v| v == 32).expect("cdb_size write");
    let s = sim::trace::find_write(&t, sense_at, |v| v == 96).expect("sense_size write");
    assert!(c < s, "virtscsi_init writes cdb_size then sense_size");
    // Zero defaults fall back as virtscsi_probe does.
    let mut cfg = ModelConfig::scsi();
    cfg.scsi.num_queues = 0;
    cfg.scsi.seg_max = 0;
    cfg.scsi.max_sectors = 0;
    cfg.scsi.cmd_per_lun = 0;
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, Backend::Scsi);
    let d = ScsiDevice::identify(&ctrl).unwrap();
    assert_eq!(
        (
            d.num_queues(),
            d.seg_max(),
            d.max_sectors(),
            d.cmd_per_lun(64)
        ),
        (1, 1, 0xffff, 1)
    );
}

#[test]
fn inquiry_and_read_capacity() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let (r, b) = w.data_in(disk(), &Command::inquiry(36));
    assert_eq!(r.status, Status::Good.raw());
    assert_eq!(r.resid, 0);
    let inq = Inquiry::parse(&b[..]).unwrap();
    assert_eq!(inq.peripheral_type, PeripheralType::Disk);
    assert_eq!(inq.peripheral_qualifier, 0);
    assert_eq!(&inq.vendor, b"QEMU    ");
    assert_eq!(&inq.product, b"QEMU HARDDISK   ");
    assert!(inq.peripheral_type.is_block());
    let (r, b) = w.data_in(disk(), &Command::read_capacity10());
    assert_eq!(r.status, Status::Good.raw());
    let c = ReadCapacity10::parse(&b[..]).unwrap();
    assert_eq!(c.last_lba, (16 << 20) / 512 - 1);
    assert_eq!(c.block_len, 512);
    assert!(!c.needs_16());
    let (r, b) = w.data_in(disk(), &Command::read_capacity16(32));
    assert_eq!(r.status, Status::Good.raw());
    let c = ReadCapacity16::parse(&b[..]).unwrap();
    assert_eq!(c.last_lba, (16 << 20) / 512 - 1);
    assert_eq!(c.block_len, 512);
    // TEST UNIT READY: no data.
    assert_eq!(
        w.no_data(disk(), &Command::test_unit_ready()).status,
        Status::Good.raw()
    );
    // An allocation length shorter than the data leaves a residual of 0 and
    // returns just what fits.
    let (r, b) = w.data_in(disk(), &Command::inquiry(8));
    assert_eq!(r.status, Status::Good.raw());
    assert_eq!(b[0], 0);
}

#[test]
fn write_read_10_and_16_roundtrip_and_flush() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let data = pattern(11, 4 * BS);
    let r = w.write_on(0, disk(), &Command::write10(100, 4, false, 512), &data);
    assert_eq!(r.status, Status::Good.raw());
    let (r, back) = w.read_on(0, disk(), &Command::read10(100, 4, false, 512));
    assert_eq!(r.status, Status::Good.raw());
    assert_eq!(back, data);
    w.sim
        .with_device(|m, _| assert_eq!(m.scsi().store()[100 * BS..104 * BS], data[..]));
    let data16 = pattern(12, 2 * BS);
    let r = w.write_on(0, disk(), &Command::write16(30_000, 2, true, 512), &data16);
    assert_eq!(r.status, Status::Good.raw());
    let (_, back) = w.read_on(0, disk(), &Command::read16(30_000, 2, false, 512));
    assert_eq!(back, data16);
    // Overlap: READ(16) of what WRITE(10) put there.
    let (_, back) = w.read_on(0, disk(), &Command::read16(101, 1, false, 512));
    assert_eq!(back, data[BS..2 * BS]);
    let r = w.no_data(disk(), &Command::synchronize_cache10(0, 0));
    assert_eq!(r.status, Status::Good.raw());
    w.sim.with_device(|m, _| assert_eq!(m.scsi().flushes(), 1));
}

#[test]
fn check_condition_carries_sense() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let blocks = ((16 << 20) / 512) as u32;
    // Past the end.
    let (r, _) = w.read_on(0, disk(), &Command::read10(blocks - 1, 2, false, 512));
    assert_eq!(r.status, Status::CheckCondition.raw());
    assert_eq!(
        r.response(),
        Response::Ok,
        "CHECK CONDITION is a good transport"
    );
    assert_eq!(r.sense_bytes(), 18);
    let s = w.sense(&r);
    assert_eq!(s.sense_key, SenseKey::IllegalRequest);
    assert_eq!(s.asc, asc::LBA_OUT_OF_RANGE);
    // REQUEST SENSE returns the same.
    let (r, b) = w.data_in(disk(), &Command::request_sense(18, false));
    assert_eq!(r.status, Status::Good.raw());
    let s = Sense::normalize(&b[..]).unwrap();
    assert_eq!(
        (s.sense_key, s.asc),
        (SenseKey::IllegalRequest, asc::LBA_OUT_OF_RANGE)
    );
    // Unknown opcode.
    let r = w
        .exec_on(0, disk(), &[0xc7, 0, 0, 0, 0, 0], &[], &[])
        .unwrap();
    assert_eq!(r.status, Status::CheckCondition.raw());
    assert_eq!(w.sense(&r).asc, asc::INVALID_OPCODE);
    // Read-only disk: DATA PROTECT.
    let mut cfg = ModelConfig::scsi();
    cfg.scsi.read_only = true;
    let mut w = ScsiWorld::new(cfg);
    let r = w.write_on(0, disk(), &Command::write10(0, 1, false, 512), &[0u8; BS]);
    assert_eq!(r.status, Status::CheckCondition.raw());
    let s = w.sense(&r);
    assert_eq!(
        (s.sense_key, s.asc),
        (SenseKey::DataProtect, asc::WRITE_PROTECTED)
    );
}

#[test]
fn wrong_lun_and_bad_target() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let lun1 = Lun::new(0, 1).unwrap();
    // INQUIRY of an absent LUN answers qualifier 3, no device.
    let (r, b) = w.data_in(lun1, &Command::inquiry(36));
    assert_eq!(r.status, Status::Good.raw());
    let inq = Inquiry::parse(&b[..]).unwrap();
    assert_eq!(inq.peripheral_qualifier, 3);
    assert_eq!(inq.peripheral_type, PeripheralType::NoLun);
    let r = w.no_data(lun1, &Command::test_unit_ready());
    assert_eq!(r.status, Status::CheckCondition.raw());
    assert_eq!(w.sense(&r).asc, asc::LUN_NOT_SUPPORTED);
    // Another target: the transport says BAD_TARGET.
    let t1 = Lun::new(1, 0).unwrap();
    assert_eq!(
        w.exec_on(0, t1, Command::test_unit_ready().cdb.as_bytes(), &[], &[]),
        Err(Error::Device(virtio::error::Fault::Scsi(
            Response::BadTarget
        )))
    );
    // Injected transport failure.
    w.sim.with_device(|m, _| m.inject(Fault::ScsiFailure));
    assert_eq!(
        w.exec_on(
            0,
            disk(),
            Command::test_unit_ready().cdb.as_bytes(),
            &[],
            &[]
        ),
        Err(Error::Device(virtio::error::Fault::Scsi(Response::Failure)))
    );
    // And the next works.
    assert!(
        w.exec_on(
            0,
            disk(),
            Command::test_unit_ready().cdb.as_bytes(),
            &[],
            &[]
        )
        .is_ok()
    );
    let errors = w.sim.with_device(|m, _| m.scsi().errors);
    assert_eq!(errors, 3);
    // A CDB longer than CDB_SIZE is refused before the ring.
    assert!(matches!(
        w.exec_on(0, disk(), &[0u8; 33], &[], &[]),
        Err(Error::Invalid(_))
    ));
}

#[test]
fn task_management_and_async_notify() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let t = *w.ctrl.timeouts();
    let r = w.sim.run(control::tmf(
        &w.sim,
        &mut w.cvq,
        &mut w.cbuf,
        0,
        &control::logical_unit_reset(disk()),
        1u32,
        &t,
    ));
    assert_eq!(r, Ok(Response::FunctionSucceeded));
    let r = w.sim.run(control::tmf(
        &w.sim,
        &mut w.cvq,
        &mut w.cbuf,
        0,
        &control::abort_task(disk(), 42),
        2u32,
        &t,
    ));
    assert_eq!(r, Ok(Response::FunctionSucceeded));
    // A TMF for a target that is not there.
    let r = w.sim.run(control::tmf(
        &w.sim,
        &mut w.cvq,
        &mut w.cbuf,
        0,
        &control::logical_unit_reset(Lun::new(3, 0).unwrap()),
        3u32,
        &t,
    ));
    assert_eq!(
        r,
        Err(Error::Device(virtio::error::Fault::Scsi(
            Response::BadTarget
        )))
    );
    w.sim.with_device(|m, _| {
        let tmfs = &m.scsi().tmfs;
        assert_eq!(tmfs.len(), 3);
        assert_eq!(tmfs[0].subtype, sw::TMF_LOGICAL_UNIT_RESET);
        assert_eq!((tmfs[1].subtype, tmfs[1].tag), (sw::TMF_ABORT_TASK, 42));
    });
    let an = AnReq {
        subscribe: true,
        lun: disk(),
        event_requested: 1 << 4,
    };
    let r = w
        .sim
        .run(control::async_notify(
            &w.sim,
            &mut w.cvq,
            &mut w.cbuf,
            0,
            &an,
            4u32,
            &t,
        ))
        .unwrap();
    assert_eq!((r.event_actual, r.response), (0, sw::S_OK));
    w.sim.with_device(|m, _| assert_eq!(m.scsi().ans, vec![an]));
    // Too small a buffer.
    let mut small = w.sim.alloc(4, 4);
    assert!(matches!(
        w.sim.run(control::tmf(
            &w.sim,
            &mut w.cvq,
            &mut small,
            0,
            &control::logical_unit_reset(disk()),
            5u32,
            &t,
        )),
        Err(Error::Invalid(_))
    ));
}

#[test]
fn event_queue_delivers_and_holds_events() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let evbuf = w.sim.alloc(scsi::EVENT_BUFS * EVENT_LEN, 64);
    for i in 0..scsi::EVENT_BUFS {
        let seg = Segment::new(evbuf.bus_addr_at(i * EVENT_LEN), EVENT_LEN as u32);
        event::post(&mut w.evq, &w.sim, seg, i as u32).unwrap();
    }
    w.evq.kick(&w.sim);
    // A buffer of the wrong length is refused.
    assert!(event::post(&mut w.evq, &w.sim, Segment::new(evbuf.bus_addr(), 8), 99).is_err());
    let ev = Event {
        event: sw::T_TRANSPORT_RESET,
        lun: Lun::new(0, 2).unwrap(),
        reason: sw::EVT_RESET_RESCAN,
    };
    assert!(w.sim.with_device(|m, bus| m.scsi_inject_event(bus, ev)));
    let u = w.evq.poll_used(&w.sim).expect("event");
    assert_eq!(u.len, EVENT_LEN as u32);
    let got = event::at(&evbuf, u.token as usize * EVENT_LEN);
    assert_eq!(got, ev);
    assert_eq!(
        got.kind(),
        EventKind::TransportReset {
            reason: sw::EVT_RESET_RESCAN
        }
    );
    assert!(!got.events_missed());
    assert_eq!(got.lun.decode(), (0, 2));
    // Parameter change with EVENTS_MISSED.
    let ev2 = Event {
        event: sw::T_PARAM_CHANGE | sw::T_EVENTS_MISSED,
        lun: disk(),
        reason: 0x2a | (0x09 << 8),
    };
    w.sim.with_device(|m, bus| m.scsi_inject_event(bus, ev2));
    let u = w.evq.poll_used(&w.sim).unwrap();
    let got = event::at(&evbuf, u.token as usize * EVENT_LEN);
    assert!(got.events_missed());
    assert_eq!(
        got.kind(),
        EventKind::ParamChange {
            asc: 0x2a,
            ascq: 0x09
        }
    );
    // Use up the remaining buffers; the next event waits for a re-post.
    for _ in 2..scsi::EVENT_BUFS {
        assert!(w.sim.with_device(|m, bus| m.scsi_inject_event(bus, ev)));
        w.evq.poll_used(&w.sim).unwrap();
    }
    assert!(!w.sim.with_device(|m, bus| m.scsi_inject_event(bus, ev2)));
    assert!(w.evq.poll_used(&w.sim).is_none());
    let seg = Segment::new(evbuf.bus_addr(), EVENT_LEN as u32);
    event::post(&mut w.evq, &w.sim, seg, 0).unwrap();
    w.evq.kick(&w.sim);
    w.sim.tick();
    let u = w.evq.poll_used(&w.sim).expect("held event delivered");
    assert_eq!(event::at(&evbuf, 0), ev2);
    assert_eq!(u.token, 0);
}

#[test]
fn requests_spread_over_several_queues() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    assert_eq!(w.reqs.len(), 2);
    for i in 0..6u32 {
        let q = (i % 2) as usize;
        let data = pattern(i, BS);
        w.write_on(q, disk(), &Command::write10(i * 8, 1, false, 512), &data);
        let (_, back) = w.read_on(1 - q, disk(), &Command::read10(i * 8, 1, false, 512));
        assert_eq!(back, data);
    }
    w.sim.with_device(|m, _| {
        assert_eq!(m.queue(scsi::REQ_QUEUE_BASE).completed, 6);
        assert_eq!(m.queue(scsi::REQ_QUEUE_BASE + 1).completed, 6);
        assert_eq!(m.scsi().requests, 12);
    });
    let _ = &w.dev;
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(16))]

    /// Random READ/WRITE (10)/(16) against a shadow disk.
    #[test]
    fn random_io_matches_a_shadow_disk(
        ops in prop::collection::vec((any::<bool>(), any::<bool>(), 0u32..256, 1u16..=8, any::<u32>()), 1..12)
    ) {
        let mut cfg = ModelConfig::scsi();
        cfg.scsi.blocks = 256;
        let mut w = ScsiWorld::new(cfg);
        let mut shadow = vec![0u8; 256 * BS];
        for (write, sixteen, lba, n, seed) in ops {
            let end = u64::from(lba) + u64::from(n);
            if write {
                let data = pattern(seed, usize::from(n) * BS);
                let cmd = if sixteen {
                    Command::write16(u64::from(lba), u32::from(n), false, 512)
                } else {
                    Command::write10(lba, n, false, 512)
                };
                let r = w.write_on(0, disk(), &cmd, &data);
                if end <= 256 {
                    prop_assert_eq!(r.status, Status::Good.raw());
                    shadow[lba as usize * BS..end as usize * BS].copy_from_slice(&data);
                } else {
                    prop_assert_eq!(r.status, Status::CheckCondition.raw());
                    prop_assert_eq!(w.sense(&r).asc, asc::LBA_OUT_OF_RANGE);
                }
            } else {
                let cmd = if sixteen {
                    Command::read16(u64::from(lba), u32::from(n), false, 512)
                } else {
                    Command::read10(lba, n, false, 512)
                };
                let (r, back) = w.read_on(0, disk(), &cmd);
                if end <= 256 {
                    prop_assert_eq!(r.status, Status::Good.raw());
                    prop_assert_eq!(&back[..], &shadow[lba as usize * BS..end as usize * BS]);
                } else {
                    prop_assert_eq!(r.status, Status::CheckCondition.raw());
                }
            }
        }
        let store = w.sim.with_device(|m, _| m.scsi().store().to_vec());
        prop_assert_eq!(store, shadow);
    }
}

/// `probe`'s auditors over virtio-scsi bring-up and configure, INQUIRY,
/// WRITE/READ(10) with data compared, a CHECK CONDITION's sense read back,
/// task management and asynchronous notification on the control queue,
/// and events on the event queue.
#[test]
fn scsi_bring_up_commands_and_events_pass_the_fence_and_sync_audits() {
    let mut w = ScsiWorld::new(ModelConfig::scsi());
    let (r, _) = w.data_in(disk(), &Command::inquiry(36));
    assert_eq!(r.status, Status::Good.raw());
    for i in 0..10 {
        let data = pattern(i, 2 * BS);
        w.write_on(
            0,
            disk(),
            &Command::write10(100 + 2 * i, 2, false, 512),
            &data,
        );
        let (_, back) = w.read_on(0, disk(), &Command::read10(100 + 2 * i, 2, false, 512));
        assert_eq!(back, data);
    }
    let blocks = ((16 << 20) / 512) as u32;
    let (r, _) = w.read_on(0, disk(), &Command::read10(blocks - 1, 2, false, 512));
    assert_eq!(w.sense(&r).asc, asc::LBA_OUT_OF_RANGE);
    let t = *w.ctrl.timeouts();
    let tmf = control::logical_unit_reset(disk());
    let r = w.sim.run(control::tmf(
        &w.sim,
        &mut w.cvq,
        &mut w.cbuf,
        0,
        &tmf,
        1u32,
        &t,
    ));
    assert_eq!(r, Ok(Response::FunctionSucceeded));
    let an = AnReq {
        subscribe: true,
        lun: disk(),
        event_requested: 1 << 4,
    };
    w.sim
        .run(control::async_notify(
            &w.sim,
            &mut w.cvq,
            &mut w.cbuf,
            0,
            &an,
            2u32,
            &t,
        ))
        .unwrap();
    let evbuf = w.sim.alloc(scsi::EVENT_BUFS * EVENT_LEN, 64);
    for i in 0..scsi::EVENT_BUFS {
        let seg = Segment::new(evbuf.bus_addr_at(i * EVENT_LEN), EVENT_LEN as u32);
        event::post(&mut w.evq, &w.sim, seg, i as u32).unwrap();
    }
    w.evq.kick(&w.sim);
    let ev = Event {
        event: sw::T_TRANSPORT_RESET,
        lun: Lun::new(0, 2).unwrap(),
        reason: sw::EVT_RESET_RESCAN,
    };
    assert!(w.sim.with_device(|m, bus| m.scsi_inject_event(bus, ev)));
    let u = w.evq.poll_used(&w.sim).expect("event");
    assert_eq!(event::at(&evbuf, u.token as usize * EVENT_LEN), ev);
    assert_audits_clean(&w.sim, modern_map(&w.sim));
}
