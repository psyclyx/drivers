//! Boot, the global interface, halt, sleep and crashes.
mod common;

use common::*;
use hw::{DmaBuffer, time::us};
use mali_csf_model::{Injection, Line, Model, ModelConfig, SectionFault, Timer, Violation, image};

fn bad(va: u32, why: SectionFault) -> Violation {
    Violation::FirmwareSection { va, why }
}

#[test]
fn boot_publishes_the_interface() {
    let mut w = powered(ModelConfig::default());
    w.load_firmware();
    assert_eq!(w.get(0x0400_0000), 0, "no version before the boot");
    w.enable_space(0, w.mcu.root());
    assert!(w.boot());
    assert_eq!(w.get(0x0400_0000), 0x0208_0000);
    assert_eq!(w.get(0x0400_0010), 8, "groups");
    assert_eq!(w.get(0x0400_100c), 0x3000, "suspend size");
    // 96 registers, 8 scoreboard entries, all endpoint kinds.
    assert_eq!(w.get(0x0400_1040), 0x0007_085f);
    assert_eq!(w.r(MCU_STATUS), 1);
    w.init_global();
    let global = w.model(|m| m.global());
    assert_eq!(global.alloc_en, 0x0111_1111);
    assert_eq!(global.poweroff.unwrap(), us(10_000));
    assert!((us(700)..us(900)).contains(&global.idle.unwrap()));
    w.clean();
}

/// Load, damage, boot: no answer, and this violation.
#[track_caller]
fn no_boot(damage: impl FnOnce(&mut World), wanted: &[Violation]) {
    let mut w = powered(ModelConfig::default());
    w.load_firmware();
    w.enable_space(0, w.mcu.root());
    damage(&mut w);
    assert!(!w.boot());
    w.expect(wanted);
}

#[test]
fn boot_needs_everything_in_place() {
    // The vectors at address 0 look redundant.
    no_boot(
        |w| w.mcu.set(&w.sim.clone(), 0, 0),
        &[bad(0, SectionFault::Unmapped)],
    );
    no_boot(
        |w| w.shared.get_mut(&0x0080_0000).unwrap().write_u8(0x1234, 0),
        &[bad(0x0080_1000, SectionFault::Unclean)],
    );
    no_boot(
        |w| {
            let code = w.shared.get_mut(&0x0080_0000).unwrap();
            code.write_u32_le(8, 0);
            code.sync_for_device(8, 4);
        },
        &[bad(0x0080_0000, SectionFault::Content)],
    );
    no_boot(
        |w| {
            // The zero-filled tail counts too.
            let data = w.shared.get_mut(&0x0200_0000).unwrap();
            data.write_u32_le(0x3ffc, 1);
            data.sync_for_device(0x3ffc, 4);
        },
        &[bad(0x0200_3000, SectionFault::Content)],
    );
    no_boot(
        |w| {
            let at = w.shared[&0x0400_0000].bus_addr().0;
            w.mcu.set(&w.sim.clone(), 0x0400_0000, at | RW | WB << 2);
        },
        &[bad(0x0400_0000, SectionFault::Cacheability)],
    );
    no_boot(
        |w| {
            let at = w.shared[&0x0080_0000].bus_addr().0;
            w.mcu
                .set(&w.sim.clone(), 0x0080_0000, at | RW | WB << 2 | 1 << 7);
        },
        &[bad(0x0080_0000, SectionFault::Permission)],
    );
    no_boot(|w| w.disable_space(0), &[Violation::McuStartWithoutAs0]);
    no_boot(
        |w| {
            w.disable_space(0);
            w.l2_off();
        },
        &[Violation::McuStartWithoutL2],
    );
}

#[test]
fn missing_vectors_raise_a_page_fault() {
    let mut w = powered(ModelConfig::default());
    w.load_firmware();
    w.mcu.set(&w.sim.clone(), 0, 0);
    w.enable_space(0, w.mcu.root());
    assert!(!w.boot());
    assert!(w.model(|m| m.line(Line::Mmu)));
    assert_eq!(w.r(MMU_IRQ_RAWSTAT), 1);
    // Translation fault at level 3, a read.
    assert_eq!(w.r(space_regs(0) + 0x1c), 0x2c3);
}

#[test]
fn global_requests() {
    let mut w = booted();
    let ping = w.toggle(GLB_IN, GLB_OUT, 1 << 8);
    assert!(!w.poll_word(GLB_OUT, 1 << 8, ping, us(1000)), "no doorbell");
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 8, ping);
    assert_eq!(w.r(JOB_IRQ_RAWSTAT), GLOBAL_IF);
    // A toggle bit set to what it is already asks for nothing.
    w.put(GLB_IN, w.get(GLB_IN));
    w.ring(0);
    w.sim.advance(us(1000));
    assert_eq!(w.model(|m| m.global().pings), 1);
    w.clean();

    w.toggle(GLB_IN, GLB_OUT, 1 << 8);
    let req = w.get(GLB_IN) ^ 1 << 8;
    w.put(GLB_IN, req);
    w.put_unclean(GLB_IN, req ^ 1 << 8);
    w.ring(0);
    w.sim.advance(us(1000));
    assert_eq!(w.model(|m| m.global().pings), 1, "the CPU cache kept it");
    let at = w.shared[&0x0400_0000].bus_addr().0 + 0x2000;
    w.expect(&[Violation::Unclean(at)]);
}

#[test]
fn unanswered_requests() {
    let mut w = booted();
    w.inject(Injection::IgnoreGlobal(1 << 8));
    let ping = w.toggle(GLB_IN, GLB_OUT, 1 << 8);
    w.ring(0);
    assert!(!w.poll_word(GLB_OUT, 1 << 8, ping, us(100_000)));
    w.model(Model::heal);
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 8, ping);
    w.clean();
}

#[test]
fn timer_units() {
    let mut w = booted();
    // Raw ticks for 10 ms, without NO_MODIFIER: 10 s.
    w.put(GLB_IN + 0x14, 245_760);
    let bits = w.toggle(GLB_IN, GLB_OUT, 1 << 3);
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 3, bits);
    w.expect(&[Violation::TimerUnit(Timer::Poweroff)]);
    w.put(GLB_IN + 0x88, 1);
    let bits = w.toggle(GLB_IN, GLB_OUT, 1 << 3);
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 3, bits);
    w.clean();
    assert_eq!(w.model(|m| m.global().poweroff), Some(us(10_000)));
    // GPU cycles as the source: 8.5e6 are 10 ms too.
    w.put(GLB_IN + 0x14, 0x0081_b320 | 1 << 31);
    w.toggle(GLB_IN, GLB_OUT, 1 << 3);
    w.ring(0);
    w.sim.advance(us(100));
    assert_eq!(w.model(|m| m.global().poweroff), Some(us(10_000)));
    w.clean();
    w.put(GLB_IN + 0x14, 0);
    w.toggle(GLB_IN, GLB_OUT, 1 << 3);
    w.ring(0);
    w.sim.advance(us(100));
    w.expect(&[Violation::ZeroPoweroffTimer]);

    // Cycles where units of 1024 cycles belong, and the other way round.
    w.put(GLB_IN + 0x10, 2_500_000_000);
    w.put(GLB_IN + 0x90, 96);
    w.toggle(GLB_IN, GLB_OUT, 1 << 1 | 1 << 16);
    w.ring(0);
    w.sim.advance(us(100));
    w.expect(&[
        Violation::TimerUnit(Timer::Progress),
        Violation::TimerUnit(Timer::Eviction),
    ]);
    // 4 s.
    w.put(GLB_IN + 0x90, 96_000);
    w.toggle(GLB_IN, GLB_OUT, 1 << 16);
    w.ring(0);
    w.sim.advance(us(100));
    assert_eq!(w.model(|m| m.global().eviction), Some(us(4_000_000)));
    w.clean();
}

#[test]
fn the_idle_timer_is_read_when_enabled() {
    let mut w = booted();
    let before = w.model(|m| m.global().idle);
    w.put(GLB_IN + 0x80, 38);
    w.ring(0);
    w.sim.advance(us(100));
    assert_eq!(w.model(|m| m.global().idle), before);
    w.expect(&[Violation::IdleTimerWhileEnabled]);
    let req = w.get(GLB_IN);
    w.put(GLB_IN, req & !(1 << 10));
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 10, 0);
    w.put(GLB_IN, req);
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 10, 1 << 10);
    assert_ne!(w.model(|m| m.global().idle), before);
    w.clean();
}

#[test]
fn halt_and_warm_start() {
    let mut w = booted();
    w.suspend();
    w.clean();
    assert!(w.resume());
    w.init_global();
    assert_eq!(w.model(|m| m.boots()), 2);
    w.clean();
    // With HALT left set it halts again and says nothing.
    w.suspend();
    w.l2_on();
    w.enable_space(0, w.mcu.root());
    assert!(!w.boot());
    assert_eq!(w.r(MCU_STATUS), 2);
}

#[test]
fn power_order() {
    let mut w = booted();
    w.halt();
    w.w(MCU_CONTROL, 0);
    w.expect(&[Violation::McuDisabledBeforeL2Off]);

    let w = booted();
    w.l2_off();
    w.expect(&[Violation::L2OffWhileMcuRuns]);
}

#[test]
fn a_crash_needs_a_reload() {
    let mut w = booted();
    w.w(GPU_IRQ_MASK, 1 << 19);
    w.inject(Injection::FirmwareFatal);
    assert_eq!(w.r(MCU_STATUS), 3);
    assert_eq!(w.get(GLB_OUT) >> 27 & 1, 1, "FATAL");
    assert_eq!(w.get(GLB_OUT + 0x10), 0x4e);
    assert_eq!(w.sim.asserted_vectors(), [0, 2]);
    w.reset();
    w.l2_on();
    w.enable_space(0, w.mcu.root());
    assert!(!w.boot(), "its data is not fresh");
    w.expect(&[bad(0x0200_0000, SectionFault::Content)]);
    w.reset();
    w.l2_on();
    w.load_firmware();
    w.enable_space(0, w.mcu.root());
    assert!(w.boot());
    w.init_global();
    w.clean();
}

#[test]
fn silent_boot_and_deaf_halt() {
    let mut w = powered(ModelConfig::default());
    w.load_firmware();
    w.enable_space(0, w.mcu.root());
    w.inject(Injection::SilentBoot);
    assert!(!w.boot());
    w.clean();

    let mut w = booted();
    w.inject(Injection::HangHalt);
    w.put(GLB_IN, w.get(GLB_IN) | 1);
    w.ring(0);
    assert!(!w.poll(MCU_STATUS, 3, 2, us(100_000)));
}

#[test]
fn sleep_and_wake() {
    let mut w = booted();
    w.w(GPU_IRQ_MASK, 1 << 18);
    w.w(GPU_IRQ_CLEAR, !0);
    w.put(GLB_IN, w.get(GLB_IN) | 1 << 12);
    w.ring(0);
    w.wait(MCU_STATUS, 3, 2);
    assert_eq!(w.r(MCU_CONTROL), 1 << 31 | 2);
    assert_eq!(w.get(GLB_OUT) >> 12 & 1, 1);
    w.l2_off();
    w.ring(3);
    assert_eq!(w.r(GPU_IRQ_RAWSTAT) >> 18 & 1, 1, "DOORBELL_MIRROR");

    w.l2_on();
    w.put(GLB_IN, w.get(GLB_IN) & !(1 << 12));
    let active = |w: &World| w.r(space_regs(0) + 0x28) & 2 != 0;
    assert!(active(&w), "AS_ACTIVE_INT");
    while active(&w) {
        w.sim.advance(us(1));
    }
    w.w(MCU_CONTROL, 2);
    w.ring(0);
    w.wait_word(GLB_OUT, 1 << 12, 0);
    w.clean();

    // Again, without the wait.
    w.put(GLB_IN, w.get(GLB_IN) | 1 << 12);
    w.ring(0);
    w.wait(MCU_STATUS, 3, 2);
    w.l2_off();
    w.w64(ASN_HASH, 0x005b_6db6_0036_db6d);
    w.w(L2_PWRON, 1);
    w.sim.advance(us(51));
    w.w(MCU_CONTROL, 2);
    w.expect(&[Violation::WakeWhileAsActive]);
}

#[test]
fn utilisation_counters() {
    let w = booted();
    assert_eq!(w.r(0x4_0004) >> 9 & 1, 1, "RESET, not acknowledged");
    w.w(0x4_0000, 5);
    w.w64(0x4_0010, 0x0506);
    w.w(0x4_0008, 1000);
    w.w(0x4_0000, 1);
    assert_eq!(w.r(0x4_0004), 1 << 31);
    w.sim.advance(us(1000));
    assert_eq!(w.r(0x4_0100), 0, "no work");
    assert!(w.r(0x4_0108) >= 850_000, "but a running MCU");
}

/// The parser takes every image of the public firmware collection. The
/// images are not ours to commit.
#[test]
fn real_images_parse() {
    let Some(dir) = std::env::var_os("GPU_FW_DIR") else {
        eprintln!("skipped: GPU_FW_DIR is not set");
        return;
    };
    let mut seen = Vec::new();
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_string_lossy().into_owned();
        if !name.starts_with("mali_csffw") {
            continue;
        }
        let parsed = image::Image::parse(&std::fs::read(&path).unwrap());
        let parsed = parsed.unwrap_or_else(|why| panic!("{name}: {why}"));
        println!(
            "{name}: format {:?}, interface {:#010x}, {} sections, others {:?}",
            parsed.format,
            parsed.version,
            parsed.sections.len(),
            parsed.others
        );
        // Every one has vectors at address 0.
        assert!(parsed.sections.iter().any(|s| s.start == 0), "{name}");
        seen.push(name);
    }
    assert!(!seen.is_empty(), "GPU_FW_DIR has no mali_csffw images");
}

/// The architecture 11.8 image boots the model, read by the test's loader.
#[test]
fn the_real_image_boots() {
    let Some(dir) = std::env::var_os("GPU_FW_DIR") else {
        eprintln!("skipped: GPU_FW_DIR is not set");
        return;
    };
    let path = std::path::Path::new(&dir).join("mali_csffw-11.8.bin");
    let w = booted_with(ModelConfig {
        firmware: std::fs::read(path).unwrap(),
        ..ModelConfig::default()
    });
    assert_eq!(w.get(0x0400_0000), 0x0208_0000);
    w.clean();
}
