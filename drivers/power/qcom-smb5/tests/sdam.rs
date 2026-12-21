//! Retained charger cells with a real QPNP NVMEM provider.
use core::pin::pin;
use hw::{Kind, exec::step};
use qcom_smb5::{
    Error, Fault, Invalid,
    sdam::{Detection, Storage},
};
use qpnp::monitor::Sdam;
use qpnp_model::{Page, SDAM};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, PauseAfter, TargetBus};

fn retained() -> Page {
    let mut page = Page::new(SDAM);
    for (reg, bits) in [
        (0x53, 0xe1),
        (0x54, 0x34),
        (0x55, 0x80),
        (0x56, 0xf1),
        (0x57, 0xa2),
        (0x58, 0x81),
        (0x59, 0x66),
    ] {
        page.set(reg, bits);
    }
    page
}
fn setup() -> (Sim<FlatRegs>, TargetBus, Storage<Sdam>) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = TargetBus::default();
    b.attach(SDAM, retained());
    let page = h.run(Sdam::probe_typed(&mut b, &h, SDAM)).unwrap();
    b.log.clear();
    (h, b, Storage::new(page))
}

#[test]
fn unsigned_little_endian_read_and_status_first_invalidation() {
    let (h, mut b, mut cells) = setup();
    let det = h.run(cells.sample(&mut b, &h)).unwrap();
    assert_eq!(
        det,
        Detection {
            status: 0x81,
            code: 0x8034
        }
    );
    assert_eq!(det.microvolts(), 0x8034 * 1038);
    assert!(!b.log.iter().any(|t| t.2));
    h.run(cells.clear(&mut b, &h)).unwrap();
    assert!(!cells.clearing());
    assert_eq!(
        h.run(cells.sample(&mut b, &h)),
        Ok(Detection { status: 0, code: 0 })
    );
    let writes: Vec<_> = b.log.iter().filter(|t| t.2).map(|t| t.1).collect();
    assert_eq!(writes, [0x58, 0x54]);
    let target = b.target::<Page>(SDAM).unwrap();
    assert_eq!(
        [
            target.reg(0x53),
            target.reg(0x56),
            target.reg(0x57),
            target.reg(0x59)
        ],
        [0xe1, 0xf1, 0xa2, 0x66]
    );
}

#[test]
fn interrupted_clear_never_returns_a_partial_detection() {
    let (h, mut b, mut cells) = setup();
    h.run(cells.clear(&mut b, &h)).unwrap();
    let n = b.log.len();
    for cut in 1..=n {
        let (h, mut b, mut cells) = setup();
        let mut delayed = PauseAfter::new(&mut b, cut);
        assert!(step(pin!(cells.clear(&mut delayed, &h))).is_pending());
        assert!(cells.clearing());
        assert_eq!(
            h.run(cells.sample(&mut b, &h)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(b.log.len(), cut);
        h.run(cells.clear(&mut b, &h)).unwrap();
        assert_eq!(h.run(cells.sample(&mut b, &h)).unwrap().microvolts(), 0);
    }
    println!("{n} SDAM transfers");
}
#[test]
fn lost_and_discarded_transfers_require_recovery() {
    for reg in [0x54, 0x58] {
        for fault in [
            Injection::Write(reg, Kind::Gone),
            Injection::Ignore(reg),
            Injection::Read(reg, Kind::Gone),
        ] {
            let (h, mut b, mut cells) = setup();
            b.target::<Page>(SDAM)
                .unwrap()
                .inject(qpnp_model::Fault::Register(fault));
            let expected = if matches!(fault, Injection::Ignore(_)) {
                Error::Device(Fault::Readback(reg))
            } else {
                Error::Gone
            };
            assert_eq!(h.run(cells.clear(&mut b, &h)), Err(expected));
            assert!(cells.clearing());
            if reg == 0x58 {
                assert_eq!(b.target::<Page>(SDAM).unwrap().reg(0x55), 0x80);
            }
            h.run(cells.clear(&mut b, &h)).unwrap();
            assert!(!cells.clearing());
        }
    }
}
struct Replaced(Page);
impl spmi_model::Target for Replaced {
    fn transfer(&mut self, off: u8, data: spmi::Data<'_>) -> Result<(), Kind> {
        self.0.transfer(off, data)?;
        if off == 0x54 {
            self.0.set(0x58, 0x11);
        }
        Ok(())
    }
}
#[test]
fn new_detection_during_read_or_clear_is_reported() {
    let (h, mut b, mut cells) = setup();
    b.attach(SDAM, Replaced(retained()));
    assert_eq!(
        h.run(cells.sample(&mut b, &h)),
        Err(Error::Device(Fault::Unstable))
    );
    assert_eq!(
        h.run(cells.clear(&mut b, &h)),
        Err(Error::Device(Fault::Unstable))
    );
    assert!(cells.clearing());
}

#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let h = hw::NopHal::new();
    let (_, _, mut cells) = setup();
    {
        let f = Sdam::probe_typed(&mut b, &h, SDAM);
        hw::testing::assert_send(&f);
        println!("typed SDAM probe {}", size_of_val(&f));
    }
    {
        let f = cells.sample(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("QC sample {}", size_of_val(&f));
    }
    {
        let f = cells.clear(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("QC clear {}", size_of_val(&f));
    }
}
