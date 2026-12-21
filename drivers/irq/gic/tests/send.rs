//! D5.4: the control futures are `Send` when the caller's register type is
//! `Send + Sync`, and their sizes (recorded in the README).

use gic::{Config, Distributor, Firmware, Priorities, Redistributor};
use hw::testing::assert_send;

#[test]
fn control_futures_are_send() {
    let hal = hw::NopHal::new();
    let cfg = Config::for_iidr(0x0000_043b, &Firmware::default(), false);
    // Zeroed registers are not a GICv3 distributor; build the values the
    // futures borrow from a redistributor (which attaches on any TYPER).
    assert!(Distributor::new(hw::testing::ZeroMmio, cfg).is_err());
    let rd = Redistributor::new(hw::testing::ZeroMmio, cfg).unwrap();
    {
        use gic::regs::{PIDR2_ARCH_GICV3, gicd};
        let regs = hw::testing::PresetMmio(&[(gicd::PIDR2.offset, PIDR2_ARCH_GICV3)]);
        let dist = Distributor::new(regs, cfg).unwrap();
        let f = dist.route(&hal, 40, 1);
        assert_send(&f);
        std::println!("distributor route {} bytes", size_of_val(&f));
    }
    {
        let f = rd.sleep(&hal);
        assert_send(&f);
        std::println!("rdist sleep {} bytes", size_of_val(&f));
    }
    {
        use gic::partition::{Cpu, Partition, Partitions};
        let own = [Partition {
            members: &[Cpu::from_mpidr(0)],
            trigger: gic::Trigger::Level,
            owner: (),
        }];
        let table = Partitions::new(27, &own).unwrap();
        let local = table.bind(&rd).unwrap().unwrap();
        let f = local.enable(&hal, 0x80);
        let g = local.mask(&hal);
        assert_send(&f);
        assert_send(&g);
        std::println!(
            "partition enable {} mask {}",
            size_of_val(&f),
            size_of_val(&g)
        );
    }
    let prio = Priorities::new(true, true);
    {
        let f = rd.wake(&hal);
        assert_send(&f);
        std::println!("rdist wake: {} bytes", size_of_val(&f));
    }
    {
        let f = rd.init(&hal, &prio);
        assert_send(&f);
        std::println!("rdist init: {} bytes", size_of_val(&f));
    }
    {
        let f = rd.mask(&hal, 27);
        assert_send(&f);
        std::println!("rdist mask: {} bytes", size_of_val(&f));
    }
}
