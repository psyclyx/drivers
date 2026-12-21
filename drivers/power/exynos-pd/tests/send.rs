//! Control futures over a Send MMIO handle and monitor.
use exynos_pd::{Bank, Banks, Config, Controller, Domain, Mode, System, Timeouts, Unit};
use hw::{NopHal, testing::ZeroMmio};
#[test]
fn send() {
    let h = NopHal::new();
    let views = [Unit::CmuHsi0, Unit::SysHsi0].map(|u| Bank::new(u, ZeroMmio, u.bytes()).unwrap());
    let map = Banks::new(&views).unwrap();
    let mut words = [0; Domain::Hsi0.words()];
    let mut c = Controller::new(Config::new(Domain::Hsi0), &mut words).unwrap();
    let mut pmu = syscon::Direct::new(ZeroMmio, 0x4000);
    let mut fw = smccc_model::Model::default();
    let mut sleep = [0; Mode::Sleep.words()];
    let mut sys = System::new(Mode::Sleep, &mut sleep, Timeouts::LINUX).unwrap();
    {
        let f = c.set(&map, &mut pmu, &mut fw, &h, true);
        hw::testing::assert_send(&f);
        println!("power {}", size_of_val(&f));
    }
    {
        let f = sys.resume(&map, &mut pmu, &h, false);
        hw::testing::assert_send(&f);
        println!("wake {}", size_of_val(&f));
    }
}

#[test]
fn system() {
    use exynos_pd::{Cpu, suspend};
    let h = NopHal::new();
    let mut pmu = exynos_pmu::Controller::new(
        ZeroMmio,
        smccc_model::Model::default(),
        exynos_pmu::Config {
            enables: [0; 2],
            cpus: [0; 8],
        },
    );
    let stats = cpuidle::exynos::Counters {
        ap_down: 1,
        early: 0,
        mif_down: 1,
        mif_request: 0,
    };
    let config = suspend::Config {
        cpu: Cpu::new(0, 0).unwrap(),
        mode: Mode::Stop,
        require_cp: false,
        timeouts: Timeouts::LINUX,
    };
    let mut ctl = suspend::Controller::new(config, &mut []).unwrap();
    let banks = Banks::<ZeroMmio>::new(&[]).unwrap();
    {
        let f = ctl.abort(&banks, &mut pmu, &h);
        hw::testing::assert_send(&f);
        println!("abort {}", size_of_val(&f));
    }
    {
        let f = ctl.resume(&banks, &mut pmu, &h, &stats);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
}
