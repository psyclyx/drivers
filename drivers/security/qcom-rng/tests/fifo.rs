//! Exclusive FIFO, restricted mode, word boundaries and timeout behavior.
use hw::{
    Fence, Instant,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_rng::{
    Config, Controller, Detected, Error, Fault, Invalid, State, Wait,
    regs::{PRNG_CONFIG_OFFSET, PRNG_DATA_OUT_OFFSET, PRNG_LFSR_CFG_OFFSET},
    wire,
};
use qcom_rng_model::{Injection, Model, ModelConfig};
use sim::{DMA_BASE, Sim, trace};
#[test]
fn restricted() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::HOLI);
    c.start(&h).unwrap();
    assert_eq!(c.detected(), Some(Detected::Firmware));
    assert_eq!(c.try_word(), Ok(None));
    h.with_device(|d, _| assert!(d.supply(Instant::ZERO, &[0, u32::MAX, 0x1234_5678])));
    let mut out = [0xaa; 11];
    assert_eq!(c.try_read(&mut out), Ok(8));
    assert_eq!(out, [0, 0, 0, 0, 255, 255, 255, 255, 0xaa, 0xaa, 0xaa]);
    assert_eq!(h.run(c.read(&h, &mut out[..3])), Ok(0));
    assert_eq!(c.try_word(), Ok(Some(0x1234_5678)));
    c.stop(&h).unwrap();
    assert_eq!(c.try_word(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(
        h.with_device(|d, _| (d.forbidden, d.underruns, d.remaining())),
        (0, 0, 0)
    );
    assert!(probe::query::only_reads(&h.records()));
    assert_eq!(
        probe::query::count_reads(&h.records(), PRNG_DATA_OUT_OFFSET.offset),
        3
    );
    assert_eq!(
        probe::query::count_reads(&h.records(), PRNG_CONFIG_OFFSET.offset),
        0
    );
}
#[test]
fn programmed_handoff() {
    let cfg = ModelConfig {
        restricted: false,
        control: 0x40,
        lfsr: 0x1234_5678,
    };
    let h = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::MSM);
    let boot = c.start(&h).unwrap();
    assert_eq!(
        boot,
        Detected::Disabled {
            control: cfg.control,
            lfsr: cfg.lfsr
        }
    );
    assert_eq!(h.with_device(|d, _| d.registers()), (0x42, 0x1234_dddd));
    assert_eq!(
        trace::fences(&h.records()).map(|e| e.1).collect::<Vec<_>>(),
        [Fence::Full; 2]
    );
    c.stop(&h).unwrap();
    assert_eq!(h.with_device(|d, _| d.registers()), (cfg.control, cfg.lfsr));
    let adopted = Sim::new(
        Model::new(ModelConfig {
            control: 0x42,
            ..cfg
        }),
        DMA_BASE,
    );
    let mut existing = Controller::new(adopted.mmio(), Config::MSM);
    assert_eq!(existing.start(&adopted), Ok(Detected::Enabled));
    existing.stop(&adopted).unwrap();
    assert!(probe::query::only_reads(&adopted.records()));
}
#[test]
fn lock_and_recover() {
    for r in [PRNG_CONFIG_OFFSET, PRNG_LFSR_CFG_OFFSET] {
        let h = Sim::new(
            Model::new(ModelConfig {
                restricted: false,
                control: 0,
                lfsr: 0,
            }),
            DMA_BASE,
        );
        h.with_device(|d, _| d.inject(Some(Injection::Lock(r.offset))));
        let mut c = Controller::new(h.mmio(), Config::MSM);
        assert_eq!(c.start(&h), Err(Error::Device(Fault::Readback(r.offset))));
        assert_eq!(c.state(), State::Changing);
        assert_eq!(c.try_word(), Err(Error::Invalid(Invalid::State)));
        h.with_device(|d, _| d.inject(None));
        c.stop(&h).unwrap();
        assert_eq!(h.with_device(|d, _| d.registers()), (0, 0));
        c.start(&h).unwrap();
        h.with_device(|d, _| d.vanish());
        assert_eq!(c.try_word(), Err(Error::Gone));
    }
}
#[test]
fn delayed_and_partial() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::HOLI);
    c.start(&h).unwrap();
    h.with_device(|d, _| {
        assert!(d.supply(Instant::ZERO + us(12), &[0x0403_0201]));
        assert!(d.supply(Instant::ZERO + us(24), &[0x0807_0605]));
    });
    let mut out = [0xff; 7];
    h.run(c.fill(&h, &mut out)).unwrap();
    assert_eq!(h.now(), Instant::ZERO + us(24));
    assert_eq!(out, [1, 2, 3, 4, 5, 6, 7]);
    let start = h.now();
    h.with_device(|d, _| assert!(d.supply(start + ms(2), &[7])));
    let mut partial = [0x77; 9];
    assert_eq!(h.run_within(ms(4), c.read(&h, &mut partial)), Some(Ok(4)));
    assert_eq!(partial, [7, 0, 0, 0, 0x77, 0x77, 0x77, 0x77, 0x77]);
    assert_eq!(h.now().since(start), ms(3));
}
#[test]
fn all_or_error() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::HOLI);
    c.start(&h).unwrap();
    h.with_device(|d, _| assert!(d.supply(Instant::ZERO, &[1])));
    let mut bytes = [0; 5];
    assert!(matches!(
        h.run_within(ms(4), c.fill(&h, &mut bytes)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Data,
            ..
        }))
    ));
    assert_eq!(h.now(), Instant::ZERO + ms(3));
    h.with_device(|d, _| {
        assert!(d.supply(Instant::ZERO, &[2]));
        d.inject(Some(Injection::Stall));
    });
    assert_eq!(c.try_word(), Ok(None));
    h.with_device(|d, _| d.inject(None));
    assert_eq!(c.try_word(), Ok(Some(2)));
    assert_eq!(h.run(c.fill(&h, &mut [])), Ok(()));
}
#[test]
fn fifo_batch_bound() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::HOLI);
    c.start(&h).unwrap();
    h.with_device(|d, _| assert!(d.supply(Instant::ZERO, &[0x1122_3344; 33])));
    let mut out = [0; 132];
    assert_eq!(c.try_read(&mut out), Ok(64));
    assert_eq!(h.with_device(|d, _| d.remaining()), 17);
    assert_eq!(h.run(c.read(&h, &mut out[64..])), Ok(68));
    assert!(
        out.as_chunks::<4>()
            .0
            .iter()
            .all(|w| *w == [0x44, 0x33, 0x22, 0x11])
    );
}
proptest! {
#[test]
fn packing(values in prop::collection::vec(any::<u32>(),1..=40),tail in 0..=3usize){
let h=Sim::new(Model::default(),DMA_BASE);let mut c=Controller::new(h.mmio(),Config::HOLI);c.start(&h).unwrap();
h.with_device(|d,_|assert!(d.supply(Instant::ZERO,&values)));
let expected:Vec<u8>=values.iter().flat_map(|v|v.to_le_bytes()).collect();
let mut buf=vec![0;expected.len()-tail];
h.run(c.fill(&h,&mut buf)).unwrap();
prop_assert_eq!(buf.as_slice(),&expected[..expected.len()-tail]);
prop_assert_eq!(h.with_device(|d,_|d.remaining()),0);
}
#[test]
fn fields(value in any::<u32>(),len in any::<usize>()){
prop_assert_eq!(wire::clocks(value),value&0xffff_0000|0xdddd);
prop_assert_eq!(wire::enable(value),value|2);
prop_assert_eq!(wire::whole(len),len/4*4);
}
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut c = Controller::new(hw::testing::ZeroMmio, Config::HOLI);
    let mut bytes = [0; 64];
    {
        let f = c.read(&h, &mut bytes);
        hw::testing::assert_send(&f);
        println!("read {}", size_of_val(&f));
    }
    {
        let f = c.fill(&h, &mut bytes);
        hw::testing::assert_send(&f);
        println!("fill {}", size_of_val(&f));
    }
}
/// linux: qcom_rng_read. Each word may take 10 ms, and zero is no entropy.
#[test]
fn trng_words() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::TRNG);
    c.start(&h).unwrap();
    h.with_device(|d, _| {
        for i in 1..=3 {
            assert!(d.supply(Instant::ZERO + ms(8 * i), &[i as u32]));
        }
    });
    let mut out = [0; 12];
    assert_eq!(h.run_within(ms(40), c.fill(&h, &mut out)), Some(Ok(())));
    assert_eq!(out, [1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0]);
    let start = h.now();
    assert!(matches!(
        h.run_within(ms(40), c.fill(&h, &mut out)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Data,
            ..
        }))
    ));
    assert_eq!(h.now().since(start), ms(10));
    h.with_device(|d, _| assert!(d.supply(start, &[7, 0, 9])));
    assert_eq!(h.run(c.read(&h, &mut out)), Err(Error::Device(Fault::Zero)));
    assert_eq!(c.try_word(), Ok(Some(9)));
    assert_eq!(h.with_device(|d, _| d.forbidden), 0);
}
