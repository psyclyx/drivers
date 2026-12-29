//! On the region, the locks and the messages of the real `IPCLite` driver.
#![allow(missing_docs, clippy::unwrap_used)]
use hw::DmaBuffer;
use qcom_ipclite::{Config, Controller, Host, Shared};
use qcom_ipclite_model::{Memory, Peer, Wires};
use qcom_synx::{Core, Error, Fault, Handle, Link, Table, message, parse, status};

struct Ipc {
    ctrl: Controller<Memory, Wires>,
    bus: Memory,
    /// Notes to this side.
    notes: Vec<(Handle, u32)>,
}

const fn host(core: Core) -> Host {
    match core {
        Core::Apps => Host::Apps,
        Core::Nsp => Host::Cdsp,
        Core::Eva => Host::Cvp,
        Core::Iris => Host::Vpu,
        Core::Icp => Host::Cam,
        Core::Soccp => Host::Soccp,
        Core::Icp1 => Host::Cam1,
        Core::Gmu => Host::Gpu,
    }
}

impl Link for Ipc {
    fn len(&self) -> usize {
        self.ctrl.region().len
    }
    fn read(&mut self, at: usize) -> u32 {
        let base = self.ctrl.region().offset;
        self.ctrl.memory().read_u32_le(base + at)
    }
    fn write(&mut self, at: usize, value: u32) {
        let base = self.ctrl.region().offset;
        self.ctrl.memory().write_u32_le(base + at, value);
    }
    fn compare_exchange(&mut self, at: usize, current: u32, new: u32) -> u32 {
        let base = self.ctrl.region().offset;
        self.ctrl.memory().compare_exchange(base + at, current, new)
    }
    fn try_lock(&mut self, lock: usize) -> bool {
        (0..100).any(|_| self.ctrl.try_lock(lock).unwrap())
    }
    fn unlock(&mut self, lock: usize) {
        self.ctrl.unlock(lock).unwrap();
    }
    fn tell(&mut self, core: Core, handle: Handle, status: u32) {
        if core == Core::Apps {
            self.notes.push((handle, status));
        } else {
            let sent = self
                .ctrl
                .send(&self.bus, host(core), message(handle, status));
            sent.unwrap();
        }
    }
}

#[test]
fn over_ipclite() {
    let bus = Memory::new(0x20_0000, 1);
    let mut ipc = Controller::new(bus.clone(), Wires::default(), Config::CANOE).unwrap();
    ipc.start(&bus);
    let region = ipc.region();
    let link = Ipc {
        ctrl: ipc,
        bus: bus.clone(),
        notes: vec![],
    };
    let mut t = Table::new(link, region.custom).unwrap();
    t.start();
    let mut vision = Peer::boot(&bus, Host::Cvp as u32).unwrap();
    let h = t.create(0).unwrap();

    // The vision unit takes a reference and waits, under the lock.
    let entry = region.offset + 520 + region.custom as usize;
    assert!(vision.lock(1));
    assert_eq!(bus.remote(entry + 4), h.number());
    bus.set_remote(entry + 8, 2);
    bus.set_remote(entry + 12, 1 << 18 | 1 << 2 | 1);
    let stuck = Err(Error::Device(Fault::Lock(1)));
    assert_eq!(t.signal(h, status::SUCCESS), stuck);
    vision.unlock(1);
    assert_eq!(t.wait(h), Ok(None));
    t.signal(h, status::SUCCESS).unwrap();
    assert_eq!(t.link().notes, [(h, status::SUCCESS)]);
    assert_eq!(vision.take(9), 1);
    assert_eq!(parse(vision.inbox[0]), (h, status::SUCCESS));

    // It crashes with a lock.
    let next = t.create(0).unwrap();
    assert!(vision.lock(2));
    bus.set_remote(entry + region.custom as usize + 8, 2);
    bus.set_remote(entry + region.custom as usize + 12, 1 << 2 | 1);
    let _ = t.link().ctrl.recover(&bus, Host::Cvp).unwrap();
    t.recover(Core::Eva, |_| ()).unwrap();
    assert_eq!(t.status(next), Ok(Some(status::CRASHED)));
    t.release(next).unwrap();
    t.release(h).unwrap();
    assert_eq!(bus.remote(region.offset), 1);
}
