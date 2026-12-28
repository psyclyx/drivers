//! All eight CPUs go idle, then one wakes up.
use hw::{Instant, NopHal};
use psci_domain::{Controller, Limits, Topology};
use psci_domain_model::Firmware;
use smccc::{Monitor, psci};

struct Direct;
impl psci::Suspend<Firmware> for Direct {
    type Error = hw::Kind;
    fn format(&self) -> Option<psci::Format> {
        Some(psci::Format::Extended)
    }
    fn suspend(
        &self,
        m: &mut Firmware,
        state: psci::PowerState,
        _: Option<psci::Entry>,
    ) -> Result<(), hw::Kind> {
        let word = state
            .encode(psci::Format::Extended)
            .ok_or(hw::Kind::Invalid)?;
        let r = m.invoke([0xc400_0001, u64::from(word), 0, 0, 0, 0, 0, 0])?;
        if r[0] == 0 {
            Ok(())
        } else {
            Err(hw::Kind::Device)
        }
    }
}
fn main() {
    let mut fw = Firmware::new(Topology::CANOE, 0xff);
    fw.shared = true;
    let mut idle = Controller::<8>::new(Topology::CANOE, 0xff).unwrap();
    idle.start(&NopHal, psci::Format::Extended, true).unwrap();
    let mut plans = vec![];
    for cpu in 0..8 {
        let plan = idle
            .enter(cpu, Instant::from_nanos(0), Limits::ANY)
            .unwrap();
        fw.cpu = cpu;
        plan.run(&Direct, &mut fw, None, || ()).unwrap();
        println!("CPU {cpu} sleeps in {:#x}", fw.accepted[cpu].1);
        plans.push(plan);
    }
    fw.wake(6);
    let up = idle.exit(plans[6], true).unwrap();
    println!("CPU 6 brings back domains {up:#05b}");
}
