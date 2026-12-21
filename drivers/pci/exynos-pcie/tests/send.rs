//! Caller-owned future placement.
mod common;
use common::config;
use exynos_pcie::{
    Controller, Direction, Suspend, Timeouts,
    phy::{Auxiliary, Pmu},
};
use exynos_pcie_model::windows;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
use pci::wire::pcie::LinkSpeed;
fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn controllers_are_send() {
    let mut host = Controller::new(windows(ZeroMmio), config()).unwrap();
    let mut op = async |_, _| true;
    measured("start", host.start(&NopHal, &mut op));
    measured("recover", host.recover(&NopHal, &mut op));
    measured(
        "set_window",
        host.set_window(&NopHal, Direction::Outbound, 1, None),
    );
    measured("eye", host.eye(&NopHal, 0, 0, 0, &mut [0; 8]));
    measured("change_link", host.change_link(&NopHal, LinkSpeed::Gt5, 1));
    measured("exit_l1", host.exit_l1(&NopHal));
    measured("suspend", host.suspend(&NopHal, &mut op, Suspend::PowerOff));
    measured("resume", host.resume(&NopHal, &mut op));
    measured("stop", host.stop(&NopHal, &mut op));
    let mut aux = Auxiliary::new(ZeroMmio, ZeroMmio, Pmu(exynos_pmu::regs::PCIE2_PHY_CONTROL));
    measured("auxiliary", aux.park(&NopHal, &mut (), &Timeouts::LINUX));
}
