//! Bounded station control over the real rings, with the boot sequence
//! outside the fault range. Re-run once per host register access.
use super::{D, DEPTHS, S, config, image, world};
use brcmfmac::{Control, Controller, Device, Error, Flow, Result, Slot, Wake};
use brcmfmac_model::{BrcmfmacModel, ModelConfig, TCM};
use hw::{Window, time::ms};
use probe::{Faulty, FaultyConfig, Removal};
use sim::SimMmio;

type Mmio<'a> = Window<&'a Faulty<SimMmio<BrcmfmacModel>, &'a Removal>>;

/// Audit both BAR windows with all physical DMA records intact.
pub fn check(s: &S) {
    use brcmfmac::regs;
    use probe::{Record, audit};
    let records = s.records();
    for (base, limit, map) in [(0, TCM, regs::BAR0), (TCM, usize::MAX, regs::tcm::TCM)] {
        let local: Vec<_> = records
            .iter()
            .filter_map(|r| {
                let mut rec = r.record;
                if let Record::Mmio(io) = &mut rec {
                    if !(base..limit).contains(&io.offset) {
                        return None;
                    }
                    io.offset -= base;
                    assert!(
                        hw::regmap::lookup(map, io.offset).is_some(),
                        "{base:#x} {io:?}"
                    );
                }
                Some(rec)
            })
            .collect();
        assert_eq!(audit::fences(&local, map).next(), None);
        assert_eq!(audit::sync(&local, map).next(), None);
    }
}

pub fn sweep(
    init: impl Fn(&S) -> Control<D>,
    exercise: &impl AsyncFn(&S, &mut Device<'_, Mmio<'_>, D>, &mut Control<D>) -> Result<()>,
) -> u64 {
    let run = |k| {
        let (s, _, pci) = world();
        let plan = Removal::after(k);
        let bar = Faulty::new(s.mmio(), &plan);
        let pci = FaultyConfig::new(pci, &plan);
        let mut c = Controller::new(
            Window::new(&bar, 0),
            Window::new(&bar, TCM),
            config(ModelConfig::default()),
        )
        .unwrap();
        s.run(c.prepare(&s, &pci)).unwrap();
        s.run(c.boot(&s, &pci, &image())).unwrap();
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let mut radio = Device::new(c, s.alloc(4096, 128), &mut flows, &mut slots);
        radio.start(&s, DEPTHS, Wake::InBand).unwrap();
        let mut control = init(&s);
        let start = plan.accesses();
        let result = s
            .run_within(ms(3), exercise(&s, &mut radio, &mut control))
            .expect("bounded");
        if plan.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone), "k={k}");
        } else {
            result.unwrap();
            if k == u64::MAX {
                check(&s);
            }
        }
        (start, plan.accesses())
    };
    let (start, end) = run(u64::MAX);
    for k in start..=end {
        run(k);
    }
    end - start
}
