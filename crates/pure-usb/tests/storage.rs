//! Bulk-Only mass storage over the bus model: GET_MAX_LUN, INQUIRY,
//! READ CAPACITY, READ/WRITE(10), CHECK CONDITION + REQUEST SENSE, and
//! the transport's recovery paths (CSW stall, zero-length CSW, data
//! stall, wrong tag, phase error, bogus residue).

mod common;

use common::*;
use pure_hw::{DmaBuffer, Segment};
use pure_usb::class::storage::{BulkOnly, Data, StorageFlags};
use pure_usb::wire::bot::CswStatus;
use pure_usb::{Device, Error, Protocol};
use pure_usb_model::DeviceFaults;

struct Disk {
    w: World,
    dev: Device,
    bo: BulkOnly,
    iobuf: D,
    data: D,
}

fn disk() -> Disk {
    let mut w = world();
    w.attach(1, hs_storage(64));
    w.bring_up().unwrap();
    let (dev, cfg) = w.devices[0].clone();
    let bo = BulkOnly::probe(&cfg).unwrap();
    let iobuf = w.alloc(BulkOnly::IOBUF_SIZE);
    let data = w.alloc(8192);
    Disk {
        w,
        dev,
        bo,
        iobuf,
        data,
    }
}

impl Disk {
    fn cmd(&mut self, cdb: &[u8], data: Data) -> pure_usb::Result<pure_usb::CommandStatus> {
        let sim = self.w.sim.clone();
        sim.run(self.bo.command(
            &mut self.w.host,
            &sim,
            &self.w.cfg,
            &self.dev,
            &mut self.iobuf,
            0,
            cdb,
            data,
        ))
    }
    fn read_in(&mut self, cdb: &[u8], len: u32) -> pure_usb::Result<pure_usb::CommandStatus> {
        let seg = Segment::new(self.data.bus_addr(), len);
        self.cmd(cdb, Data::In(seg))
    }
    fn faults(&self, f: impl FnOnce(&mut DeviceFaults)) {
        self.w
            .host
            .with(|m, _| f(&mut m.device_mut(1).unwrap().faults));
    }
    fn storage<R>(&self, f: impl FnOnce(&mut pure_usb_model::devices::StorageFunction) -> R) -> R {
        self.w
            .host
            .with(|m, _| f(m.device_mut(1).unwrap().as_storage_mut().unwrap()))
    }
}

const INQUIRY: [u8; 6] = [0x12, 0, 0, 0, 36, 0];
const READ_CAPACITY: [u8; 10] = [0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0];
const TEST_UNIT_READY: [u8; 6] = [0; 6];

fn read10(lba: u32, n: u16) -> [u8; 10] {
    let l = lba.to_be_bytes();
    let c = n.to_be_bytes();
    [0x28, 0, l[0], l[1], l[2], l[3], 0, c[0], c[1], 0]
}

#[test]
fn probe_max_lun_inquiry_capacity_read() {
    let mut d = disk();
    assert_eq!(
        (d.bo.interface, d.bo.bulk_in, d.bo.bulk_out, d.bo.sub_class),
        (0, 0x81, 0x02, 6)
    );
    let sim = d.w.sim.clone();
    let lun = sim
        .run(d.bo.get_max_lun(&mut d.w.host, &sim, &d.w.cfg, &d.dev, &mut d.iobuf))
        .unwrap();
    assert_eq!(lun, 0);
    assert_eq!(
        d.cmd(&TEST_UNIT_READY, Data::None).unwrap().status,
        CswStatus::Passed
    );
    let s = d.read_in(&INQUIRY, 36).unwrap();
    assert_eq!(
        (s.status, s.residue, s.transferred),
        (CswStatus::Passed, 0, 36)
    );
    let inq = bytes(&d.data, 36);
    assert_eq!(&inq[8..16], b"PUREUSB ");
    let s = d.read_in(&READ_CAPACITY, 8).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    let cap = bytes(&d.data, 8);
    assert_eq!(u32::from_be_bytes(cap[..4].try_into().unwrap()), 63);
    assert_eq!(u32::from_be_bytes(cap[4..].try_into().unwrap()), 512);
    let s = d.read_in(&read10(5, 2), 1024).unwrap();
    assert_eq!((s.status, s.transferred), (CswStatus::Passed, 1024));
    let blk = bytes(&d.data, 1024);
    assert!(blk[..512].iter().all(|&b| b == 5) && blk[512..].iter().all(|&b| b == 6));
    // Tags increment.
    assert_eq!(d.bo.next_tag(), 5);
}

#[test]
fn write_then_read_back() {
    let mut d = disk();
    d.data.write_bytes(0, &[0xa5; 512]);
    let seg = Segment::new(d.data.bus_addr(), 512);
    let wr = [0x2a, 0, 0, 0, 0, 9, 0, 0, 1, 0];
    let s = d.cmd(&wr, Data::Out(seg)).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    d.data.write_bytes(0, &[0; 512]);
    d.read_in(&read10(9, 1), 512).unwrap();
    assert!(bytes(&d.data, 512).iter().all(|&b| b == 0xa5));
}

#[test]
fn failed_command_then_request_sense() {
    let mut d = disk();
    // Past the end: CHECK CONDITION with the whole transfer as residue.
    let s = d.read_in(&read10(100, 1), 512).unwrap();
    assert_eq!(s.status, CswStatus::Failed);
    assert_eq!(s.residue, 512);
    let s = d.read_in(&[0x03, 0, 0, 0, 18, 0], 18).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    let sense = bytes(&d.data, 18);
    assert_eq!((sense[2] & 0xf, sense[12]), (0x05, 0x21));
}

#[test]
fn csw_stall_is_cleared_and_retried() {
    let mut d = disk();
    d.faults(|f| f.storage_stall_csw = true);
    let s = d.cmd(&TEST_UNIT_READY, Data::None).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    // CLEAR_FEATURE(ENDPOINT_HALT) on bulk IN went to the device.
    let cleared = d.w.host.with(|m, _| {
        m.device_mut(1)
            .unwrap()
            .requests
            .iter()
            .any(|r| r.request == 1 && r.request_type == 2 && r.index == 0x81)
    });
    assert!(cleared);
}

#[test]
fn zero_length_csw_is_retried() {
    let mut d = disk();
    d.faults(|f| f.storage_zlp_before_csw = true);
    assert_eq!(
        d.cmd(&TEST_UNIT_READY, Data::None).unwrap().status,
        CswStatus::Passed
    );
}

#[test]
fn data_stall_then_csw() {
    let mut d = disk();
    d.faults(|f| f.storage_stall_data_in = true);
    let s = d.read_in(&read10(0, 1), 512).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    assert_eq!(s.transferred, 0);
    assert_eq!(s.residue, 512);
}

#[test]
fn wrong_tag_and_phase_error_reset_the_device() {
    let mut d = disk();
    d.faults(|f| f.storage_bad_tag = true);
    assert_eq!(
        d.cmd(&TEST_UNIT_READY, Data::None),
        Err(Error::Protocol(Protocol::StorageTransport))
    );
    assert_eq!(d.storage(|s| s.resets), 1);
    // Works again after the reset.
    assert_eq!(
        d.cmd(&TEST_UNIT_READY, Data::None).unwrap().status,
        CswStatus::Passed
    );
    d.faults(|f| f.storage_phase_error = true);
    assert_eq!(
        d.cmd(&TEST_UNIT_READY, Data::None),
        Err(Error::Protocol(Protocol::StorageTransport))
    );
    assert_eq!(d.storage(|s| s.resets), 2);
}

#[test]
fn bogus_inquiry_residue_teaches_ignore_residue() {
    let mut d = disk();
    d.faults(|f| f.storage_bogus_residue = Some(36));
    let s = d.read_in(&INQUIRY, 36).unwrap();
    assert_eq!(s.residue, 0);
    assert!(d.bo.flags.contains(StorageFlags::IGNORE_RESIDUE));
}

#[test]
fn max_lun_stall_means_one_lun() {
    let mut d = disk();
    d.faults(|f| f.storage_stall_max_lun = true);
    d.storage(|s| s.max_lun = 3);
    let sim = d.w.sim.clone();
    let lun = sim
        .run(d.bo.get_max_lun(&mut d.w.host, &sim, &d.w.cfg, &d.dev, &mut d.iobuf))
        .unwrap();
    assert_eq!(lun, 0);
    let lun = sim
        .run(d.bo.get_max_lun(&mut d.w.host, &sim, &d.w.cfg, &d.dev, &mut d.iobuf))
        .unwrap();
    assert_eq!(lun, 3);
    d.bo.flags = StorageFlags::SINGLE_LUN;
    let lun = sim
        .run(d.bo.get_max_lun(&mut d.w.host, &sim, &d.w.cfg, &d.dev, &mut d.iobuf))
        .unwrap();
    assert_eq!(lun, 0);
}

#[test]
fn unplugged_disk_reports_disconnected() {
    let mut d = disk();
    d.w.host.with(|m, _| m.detach(1));
    assert_eq!(
        d.cmd(&TEST_UNIT_READY, Data::None),
        Err(Error::Disconnected)
    );
}

#[test]
fn small_iobuf_is_rejected() {
    let mut d = disk();
    d.iobuf = d.w.alloc(16);
    assert!(matches!(
        d.cmd(&TEST_UNIT_READY, Data::None),
        Err(Error::Invalid(_))
    ));
}
