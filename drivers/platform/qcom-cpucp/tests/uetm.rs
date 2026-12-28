//! The trace monitors of `coresight-uetm` over the vendor protocol: driver,
//! port, shared memory, and the firmware of the monitors behind it.
mod common;
use common::{cpucp, run, vendor};
use core::cell::RefCell;
use coresight::TraceId;
use coresight_uetm::{Controller, Error, Fault, Firmware, Place, Program, State, find, wire};
use coresight_uetm_model::{Call, Model as Monitor, Scmi, record};
use hw::{Kind, NopHal, hal::block_on};
use probe::{Faulty, Removal, audit};
use qcom_cpucp::{regs, vendor::Algorithm};
use qcom_cpucp_model::{Injection, Model, Service};
use sim::{DMA_BASE, Sim};
use std::rc::Rc;

const UETM: Algorithm = Algorithm(wire::ALGORITHM);
type Shared = Rc<RefCell<Scmi>>;

/// Put the firmware of the monitors behind the channel.
fn serve(fw: &Shared) -> Service {
    let fw = Rc::clone(fw);
    Box::new(move |message, algorithm, id, value| {
        let mut fw = fw.borrow_mut();
        (algorithm == u64::from_be_bytes(*b"\0\0\0\0UETM")).then(|| {
            // Linux takes no longer reply than its structure.
            let mut reply = vec![0; if id == 1 { 4 } else { 15 }];
            let r = match message {
                0x10 => block_on(fw.set(id, value), || {}),
                0x11 => block_on(fw.get(id, value, &mut reply), || {}),
                0x12 => block_on(fw.start(id, value), || {}),
                0x13 => block_on(fw.stop(id, value), || {}),
                _ => return Err(-1),
            };
            if message != 0x11 {
                reply.clear();
            }
            r.map(|()| reply).map_err(|e| match e {
                Kind::Unsupported => -1,
                Kind::Invalid => -2,
                _ => -8,
            })
        })
    })
}
fn world() -> (Sim<Model>, Shared) {
    let (sim, fw) = (cpucp(), Rc::new(RefCell::new(Scmi::canoe())));
    sim.with_device(|d, _| d.service = Some(serve(&fw)));
    (sim, fw)
}
const LAST: Place = Place::Matrix(1);

/// Find a monitor, trace and stop.
fn trace(plan: &Removal) -> (Sim<Model>, Shared, Result<(), Error>) {
    let (sim, fw) = world();
    let monitor = Sim::new(Monitor::default(), DMA_BASE);
    let io = Faulty::new(sim.mmio(), plan);
    let r = run(&sim, async {
        let mut channel = vendor(&io);
        let unit = find(&mut channel.port(&sim, UETM), LAST).await?;
        let mut trace = Controller::new(monitor.mmio(), 4096, unit)?;
        trace.load(&monitor, TraceId::new(0x25).unwrap(), &Program::default())?;
        trace.start(&sim, &mut channel.port(&sim, UETM)).await?;
        assert_eq!(trace.state(), State::Running);
        trace.stop(&sim, &mut channel.port(&sim, UETM)).await
    });
    (sim, fw, r)
}
#[test]
fn trace_over_the_channel() {
    let whole = Removal::after(u64::MAX);
    let (s, fw, r) = trace(&whole);
    r.unwrap();
    // The last of twelve records, whose 15 bytes end within a word.
    let mut want = vec![Call::Get(1)];
    want.extend([Call::Get(2); 12]);
    want.extend([Call::Set(11), Call::Start(11), Call::Stop(11)]);
    assert_eq!(fw.borrow().calls, want);
    assert_eq!(fw.borrow().running, []);
    assert_eq!(audit::sync(&s.records(), regs::SHMEM).count(), 0);
    println!("{} accesses", whole.accesses());
    for k in 0..=whole.accesses() {
        let cut = Removal::after(k);
        match trace(&cut).2 {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn every_byte_of_a_record() {
    let (s, fw) = world();
    let io = s.mmio();
    let mut channel = vendor(&io);
    let mut port = channel.port(&s, UETM);
    let mut raw = [0; wire::RECORD];
    run(&s, port.get(wire::GET_RECORD, &[9, 0, 0, 0], &mut raw)).unwrap();
    assert_eq!(raw, record(fw.borrow().units[9].unwrap()));
    // One byte more than there is.
    let mut long = [0; wire::RECORD + 1];
    let r = run(&s, port.get(wire::GET_RECORD, &[9, 0, 0, 0], &mut long));
    assert_eq!(r, Err(Kind::Device));
}
#[test]
fn refusals_and_silence() {
    let (s, fw) = world();
    let io = s.mmio();
    let mut channel = vendor(&io);
    let mut port = channel.port(&s, UETM);
    // Values that no message can carry are not sent.
    assert_eq!(run(&s, port.set(1, &[0; 5])), Err(Kind::Invalid));
    assert_eq!(run(&s, port.set(1, &[0; 76])), Err(Kind::Invalid));
    assert_eq!(fw.borrow().calls, []);
    s.with_device(|d, _| d.inject(Injection::Refuse(-1)));
    assert_eq!(
        run(&s, find(&mut port, LAST)),
        Err(Error::Device(Fault::Firmware(Kind::Unsupported)))
    );
    s.with_device(|d, _| d.inject(Injection::Hang));
    assert_eq!(
        run(&s, find(&mut port, LAST)),
        Err(Error::Device(Fault::Firmware(Kind::Timeout)))
    );
    // The channel comes back with the late reply.
    s.with_device(|d, _| d.inject(Injection::Wake));
    assert_eq!(run(&s, find(&mut port, LAST)).unwrap().index, 11);
}
#[test]
fn send() {
    let h = NopHal::new();
    let m = hw::testing::ZeroMmio;
    let mut channel = vendor(&m);
    let mut port = channel.port(&h, UETM);
    let f = find(&mut port, LAST);
    hw::testing::assert_send(&f);
    println!("find {}", size_of_val(&f));
}
