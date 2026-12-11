//! Bulk-Only mass storage over the bus model: GET_MAX_LUN, INQUIRY,
//! READ CAPACITY, READ/WRITE(10), CHECK CONDITION + REQUEST SENSE, and
//! the transport's recovery paths (CSW stall, zero-length CSW, data
//! stall, wrong tag, phase error, bogus residue).

mod common;

use common::*;
use pure_hw::{DmaBuffer, Segment};
use pure_usb::class::storage::{BulkOnly, Data, StorageFlags};
use pure_usb::scsi::{Command, Inquiry, ReadCapacity10, Sense, SenseKey};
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
    /// A `pure-scsi` command with its data stage in `self.data`.
    fn exec(&mut self, cmd: &Command) -> pure_usb::Result<pure_usb::CommandStatus> {
        let sim = self.w.sim.clone();
        sim.run(self.bo.execute(
            &mut self.w.host,
            &sim,
            &self.w.cfg,
            &self.dev,
            &mut self.iobuf,
            0,
            cmd,
            self.data.bus_addr(),
        ))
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

const INQUIRY: Command = Command::inquiry(36);
const READ_CAPACITY: Command = Command::read_capacity10();
const TEST_UNIT_READY: Command = Command::test_unit_ready();

fn read10(lba: u32, n: u16) -> Command {
    Command::read10(lba, n, false, 512)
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
    assert_eq!(d.exec(&TEST_UNIT_READY).unwrap().status, CswStatus::Passed);
    // The raw-CDB entry point and the pure-scsi one send the same CBW.
    let raw = d.cmd(
        &[0x12, 0, 0, 0, 36, 0],
        Data::In(Segment::new(d.data.bus_addr(), 36)),
    );
    assert_eq!(raw.unwrap().status, CswStatus::Passed);
    let s = d.exec(&INQUIRY).unwrap();
    assert_eq!(
        (s.status, s.residue, s.transferred),
        (CswStatus::Passed, 0, 36)
    );
    let inq = Inquiry::parse(&bytes(&d.data, 36)[..]).unwrap();
    assert_eq!(&inq.vendor, b"PUREUSB ");
    assert!(inq.peripheral_type.is_block());
    let s = d.exec(&READ_CAPACITY).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    let cap = ReadCapacity10::parse(&bytes(&d.data, 8)[..]).unwrap();
    assert_eq!((cap.last_lba, cap.block_len), (63, 512));
    let s = d.exec(&read10(5, 2)).unwrap();
    assert_eq!((s.status, s.transferred), (CswStatus::Passed, 1024));
    let blk = bytes(&d.data, 1024);
    assert!(blk[..512].iter().all(|&b| b == 5) && blk[512..].iter().all(|&b| b == 6));
    // Tags increment.
    assert_eq!(d.bo.next_tag(), 6);
}

#[test]
fn write_then_read_back() {
    let mut d = disk();
    d.data.write_bytes(0, &[0xa5; 512]);
    let s = d.exec(&Command::write10(9, 1, false, 512)).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    d.data.write_bytes(0, &[0; 512]);
    d.exec(&read10(9, 1)).unwrap();
    assert!(bytes(&d.data, 512).iter().all(|&b| b == 0xa5));
}

#[test]
fn failed_command_then_request_sense() {
    let mut d = disk();
    // Past the end: CHECK CONDITION with the whole transfer as residue.
    let s = d.exec(&read10(100, 1)).unwrap();
    assert_eq!(s.status, CswStatus::Failed);
    assert_eq!(s.residue, 512);
    let s = d.exec(&Command::request_sense(18, false)).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    let sense = Sense::normalize(&bytes(&d.data, 18)[..]).unwrap();
    assert_eq!(
        (sense.sense_key, sense.asc),
        (SenseKey::IllegalRequest, 0x21)
    );
}

#[test]
fn csw_stall_is_cleared_and_retried() {
    let mut d = disk();
    d.faults(|f| f.storage_stall_csw = true);
    let s = d.exec(&TEST_UNIT_READY).unwrap();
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
    assert_eq!(d.exec(&TEST_UNIT_READY).unwrap().status, CswStatus::Passed);
}

#[test]
fn data_stall_then_csw() {
    let mut d = disk();
    d.faults(|f| f.storage_stall_data_in = true);
    let s = d.exec(&read10(0, 1)).unwrap();
    assert_eq!(s.status, CswStatus::Passed);
    assert_eq!(s.transferred, 0);
    assert_eq!(s.residue, 512);
}

#[test]
fn wrong_tag_and_phase_error_reset_the_device() {
    let mut d = disk();
    d.faults(|f| f.storage_bad_tag = true);
    assert_eq!(
        d.exec(&TEST_UNIT_READY),
        Err(Error::Protocol(Protocol::StorageTransport))
    );
    assert_eq!(d.storage(|s| s.resets), 1);
    // Works again after the reset.
    assert_eq!(d.exec(&TEST_UNIT_READY).unwrap().status, CswStatus::Passed);
    d.faults(|f| f.storage_phase_error = true);
    assert_eq!(
        d.exec(&TEST_UNIT_READY),
        Err(Error::Protocol(Protocol::StorageTransport))
    );
    assert_eq!(d.storage(|s| s.resets), 2);
}

#[test]
fn bogus_inquiry_residue_teaches_ignore_residue() {
    let mut d = disk();
    d.faults(|f| f.storage_bogus_residue = Some(36));
    let s = d.exec(&INQUIRY).unwrap();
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
    assert_eq!(d.exec(&TEST_UNIT_READY), Err(Error::Disconnected));
}

#[test]
fn small_iobuf_is_rejected() {
    let mut d = disk();
    d.iobuf = d.w.alloc(16);
    assert!(matches!(d.exec(&TEST_UNIT_READY), Err(Error::Invalid(_))));
}
