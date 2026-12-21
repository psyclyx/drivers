//! Per-frame register values, independent matching and history.
mod common;
use blit::{Address, Engine};
use common::*;
use exynos_lme::{
    Bank, Events, Job, Order, Tuning, Vector,
    regs::{self as r, dma as d},
};
use exynos_lme_model::{ModelConfig, Power};
use hw::DmaBuffer;
use sim::Sim;
type World = Sim<exynos_lme_model::Model>;

fn submit(s: &World, controller: &mut Host, job: Job) {
    let ticket = controller.submit(s, job).unwrap();
    let result = s.run(controller.wait(s)).unwrap();
    assert_eq!(ticket, result.ticket);
    assert!(result.events.contains(Events::END | Events::MOTION));
    assert_eq!(controller.buffers().busy(), 0);
    s.with_device(|m, _| assert_eq!(m.error(), None));
}

#[test]
fn live_copy_of_every_shadow_bank() {
    for bank in [Bank::A, Bank::B, Bank::C, Bank::D] {
        let s = world();
        let mut config = cfg();
        config.bank = bank;
        config.crc_seed = 0xa7;
        let mut job = Job::new(47, 35);
        job.current.offset = 16;
        let inputs = buffers(&s);
        let addresses = inputs
            .each_ref()
            .map(|buffer| u32::try_from(buffer.bus_addr().0).unwrap());
        let addr = |i: usize| addresses[i];
        let mut power = Power::default();
        let mut c = exynos_lme::Controller::new(s.mmio(), config, inputs).unwrap();
        s.run(c.start(&s, &mut power)).unwrap();
        submit(&s, &mut c, job);
        s.with_device(|m, _| {
            assert_eq!(m.completed(), 1);
            assert_eq!(m.word(r::ACTIVE), bank as u32);
            for (reg, expected) in [
                (r::SEED, 0xa7),
                (r::SEED.at(1, 8), 0xa7),
                (r::METRIC, 13),
                (r::SEARCH, 0x8080),
                (r::WEIGHT, 0x31151),
                (r::PREFETCH, 129),
                (r::IMAGE, 0x1182f),
                (r::PITCH, 48),
                (r::CACHE, 0x11c),
                (r::INPUT, addr(0)),
                (r::INPUT.at(1, 12), addr(1) + 16),
                (r::MV_OUT.at(1, d::ADDRESS.offset), addr(2)),
                (r::MV_OUT.at(1, d::STRIDE.offset), 24),
                (r::MV_OUT.at(1, d::LINES.offset), 9),
                (r::MV_OUT.at(1, d::PADDING.offset), 0x424),
                (r::SAD_OUT.at(1, d::ADDRESS.offset), addr(3)),
                (r::SAD_OUT.at(1, d::ROW.offset), 12),
                (r::SAD_OUT.at(1, d::PADDING.offset), 0x404),
                (r::HISTORY_IN.at(1, d::ADDRESS.offset), addr(5) + 12),
                (r::HISTORY_IN.at(1, d::SECOND.offset), addr(4)),
                (r::HISTORY_OUT.at(1, d::ADDRESS.offset), addr(5)),
                (r::HISTORY_OUT.at(1, d::SECOND.offset), addr(4) + 12),
                (r::HISTORY_OUT.at(1, d::ROTATE.offset), 0x103),
                (r::HISTORY_IN.at(1, d::STRIDE.offset), 6),
                (r::HISTORY_IN.at(1, d::DIRECTION.offset), 1),
            ] {
                assert_eq!(m.word(bank.reg(reg)), expected, "shadow {reg:?}");
                assert_eq!(m.word(reg.at(1, r::DIRECT)), expected, "live {reg:?}");
            }
        });
        s.run(c.stop(&s, &mut power)).unwrap();
    }
}

fn texture(x: u32, y: u32) -> u8 {
    let bits = (x + 97 * y).wrapping_mul(0x9e37_79b9);
    ((bits ^ (bits >> 11)).rotate_right(16) & 255) as u8
}

fn pattern(job: Job, mut shift: impl FnMut(u32, u32) -> [i32; 2]) -> Vec<u8> {
    let l = job.layout().unwrap();
    let mut image = vec![0xff; l.luma.bytes as usize];
    for y in 0..job.height {
        for x in 0..job.width {
            let [dx, dy] = shift(x, y);
            image[(y * l.luma.pitch + x) as usize] = texture(
                x.saturating_add_signed(dx).min(job.width - 1),
                y.saturating_add_signed(dy).min(job.height - 1),
            );
        }
    }
    image
}

#[test]
fn translation_reprocessing_and_edge_tiles() {
    let s = world_with(ModelConfig::default());
    let (mut c, mut power) = bring_up(&s);
    let mut job = Job::new(31, 19);
    c.buffers()
        .write(job.previous, &pattern(job, |_, _| [0, 0]))
        .unwrap();
    c.buffers()
        .write(job.current, &pattern(job, |_, _| [2, -1]))
        .unwrap();
    c.buffers().write(job.vectors, &[0xa5; 96]).unwrap();
    c.buffers().write(job.sad.unwrap(), &[0x5a; 48]).unwrap();
    submit(&s, &mut c, job);
    for offset in (0..80).step_by(4) {
        assert_eq!(vector(&mut c, offset), Vector { x: 2, y: -1 });
    }
    assert_eq!(read::<16>(&mut c, 2, 80), [0xa5; 16]);
    assert_eq!(read::<40>(&mut c, 3, 0), [0; 40]);
    assert_eq!(read::<8>(&mut c, 3, 40), [0x5a; 8]);
    job.order = Order::Reprocess;
    job.tuning = Tuning::V220;
    submit(&s, &mut c, job);
    assert_eq!(
        vector(&mut c, job.layout().unwrap().vector_offset(1, 2).unwrap()),
        Vector { x: -2, y: 1 }
    );
    s.with_device(|m, _| {
        assert_eq!(m.word(r::METRIC), 9);
        assert_eq!(m.word(r::WEIGHT), 0x31150);
    });
    s.run(c.stop(&s, &mut power)).unwrap();
}

#[test]
fn history_serpentine_and_reset() {
    let s = world_with(ModelConfig {
        radius: 2,
        ..ModelConfig::default()
    });
    let (mut c, mut power) = bring_up(&s);
    let mut job = Job::new(16, 32);
    c.buffers()
        .write(job.previous, &pattern(job, |_, _| [0, 0]))
        .unwrap();
    c.buffers()
        .write(
            job.current,
            &pattern(job, |_, y| if y < 16 { [1, 0] } else { [-2, 1] }),
        )
        .unwrap();
    submit(&s, &mut c, job);
    let forward = [1, 0, 0xfe, 1];
    let backward = [0xfe, 1, 1, 0];
    assert_eq!(read::<4>(&mut c, 5, 0), forward);
    job.first = false;
    c.buffers().write(job.previous, &[7; 512]).unwrap();
    c.buffers().write(job.current, &[7; 512]).unwrap();
    for turn in 0..3 {
        submit(&s, &mut c, job);
        assert_eq!(vector(&mut c, 0), Vector { x: 1, y: 0 });
        assert_eq!(vector(&mut c, 60), Vector { x: -2, y: 1 });
        if turn % 2 == 0 {
            assert_eq!(read::<4>(&mut c, 4, 0), backward);
        } else {
            assert_eq!(read::<4>(&mut c, 5, 0), forward);
        }
    }
    job.tuning.forward_only = true;
    submit(&s, &mut c, job);
    assert_eq!(read::<4>(&mut c, 5, 0), [0; 4]);
    c.buffers().write(job.history[1], &forward).unwrap();
    job.tuning.forward_only = false;
    job.first = true;
    submit(&s, &mut c, job);
    assert_eq!(read::<4>(&mut c, 5, 0), [0; 4]);
    assert_eq!(read::<4>(&mut c, 4, 0), backward);
    assert_eq!(read::<64>(&mut c, 2, 0), [0; 64]);
    s.run(c.stop(&s, &mut power)).unwrap();
}

#[test]
fn raw_difference_and_sad_disable() {
    let s = world();
    let (mut c, mut power) = bring_up(&s);
    let mut job = basic();
    c.buffers().write(job.current, &[0xff; 256]).unwrap();
    submit(&s, &mut c, job);
    for pair in read::<16>(&mut c, 3, 0).as_chunks::<2>().0 {
        assert_eq!(u16::from_le_bytes(*pair), 8160);
    }
    job.sad = None;
    job.current = job.previous;
    let ticket = c.submit(&s, job).unwrap();
    assert_eq!(c.buffers().busy(), 0x35);
    c.buffers().write(Address::base(3), &[0x5a; 16]).unwrap();
    let done = s.run(c.wait(&s)).unwrap();
    assert_eq!(done.ticket, ticket);
    assert_eq!(read::<16>(&mut c, 3, 0), [0x5a; 16]);
    assert_eq!(vector(&mut c, 0), Vector::default());
    s.with_device(|m, _| assert_eq!(m.word(r::SAD_OUT), 0));
    s.run(c.stop(&s, &mut power)).unwrap();
}
