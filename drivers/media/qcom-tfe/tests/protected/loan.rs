//! Simulated pinned physical pages. The device receives the lease after
//! a successful memory assignment. Only its owner can recover CPU access.
use hw::{Barrier, DmaBuffer, Fence, Segment, dma::memory::Protected};
use qcom_secure_buffer::{Config, Controller, Vm};
use qcom_secure_buffer_model::Model;
use scm::memory::{Grant, Region};
use sim::{Device, Sim, SimDma};

const HOST: [Grant; 1] = [Config::LINUX.grant(Vm::Host)];
const CAMERA: [Grant; 1] = [Config::LINUX.grant(Vm::Camera)];

pub(super) struct Loan<'a, T> {
    s: &'a Sim<T>,
    image: SimDma<T>,
    ctrl: Controller<'a, SimDma<T>>,
    fw: Model<'a, T>,
}
/// Four slots of the smallest size.
pub(super) const BYTES: usize = 4 * 4096;
pub(super) fn assign<'a, T: Device>(
    s: &'a Sim<T>,
    regions: &'a mut [Region; 1],
) -> Protected<Loan<'a, T>> {
    let mut image = s.alloc(BYTES, 4096);
    image.write_bytes(0, &[0; BYTES]);
    image.sync_for_device(0, BYTES);
    s.fence(Fence::DmaWrite);
    let window = Segment::new(image.bus_addr(), BYTES as u32);
    regions[0] = Region {
        base: window.addr.0,
        size: BYTES as u64,
    };
    let mut fw = Model::new(s, regions, &HOST);
    let cfg = Config::LINUX;
    let scratch = s.alloc(cfg.scratch_bytes(1, &HOST, &CAMERA).unwrap(), 64);
    let mut ctrl = Controller::new(scratch, regions, &HOST, cfg).unwrap();
    s.run(ctrl.assign(&mut fw, s, &CAMERA)).unwrap();
    assert_eq!(fw.firmware.grants(0), &CAMERA);
    assert_eq!(CAMERA[0].vmid, 0x0d);
    assert!(!ctrl.page_accessible(window.addr.0));
    Protected::new(Loan { s, image, ctrl, fw }, window)
}

impl<T: Device> Loan<'_, T> {
    pub(super) fn reclaim(mut self) -> [u8; BYTES] {
        let s = self.s;
        assert_eq!(self.fw.firmware.grants(0), &CAMERA);
        s.run(self.ctrl.stop(&mut self.fw, s)).unwrap();
        assert_eq!(self.fw.firmware.grants(0), &HOST);
        assert!(self.ctrl.page_accessible(self.image.bus_addr().0));
        s.fence(Fence::DmaRead);
        self.image.sync_for_cpu(0, BYTES);
        let mut bytes = [0; BYTES];
        self.image.read_bytes(0, &mut bytes);
        bytes
    }
}
