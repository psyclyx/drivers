//! GP1, gain and waveform publication after a dropped or delayed write.
mod common;
use cirrus_dsp::{Register, Space};
use cirrus_dsp_model::PauseAfter;
use common::{Files, inject, reg};
use cs40l26::{Edge, Effect, Error, Fault, Invalid, Sine, State, Wave, ctrl::Control};
use cs40l26_model::{
    Fault as Inject, STREAM,
    image::{BUZZ, EXT, MAP, MBOX, VIBE, x},
};
use hw::exec::step;

const EFFECT: Effect = Effect {
    wave: Wave::Ram(0),
    duration_ms: 32,
    inverted: true,
};
const WAVE: &[u8] = &[0, 0, 0, 12, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 1, 0];
fn mismatch(reg: Register) -> Error {
    Error::Device(Fault::Readback(reg.offset))
}

#[test]
fn lost_unmap_keeps_open_table_locked() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    let wave = s.run(c.upload(&mut io, &s, WAVE)).unwrap();
    s.run(c.map_gpio(&mut io, &s, Edge::Press, Some(wave), 60))
        .unwrap();
    let event = x(MAP, 0);
    let old = reg(&s, event);
    inject(&s, Inject::Drop(event));
    assert_eq!(
        s.run(c.map_gpio(&mut io, &s, Edge::Press, None, 0)),
        Err(mismatch(event))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(reg(&s, event), old);
    assert_eq!(s.run(c.erase(&mut io, &s, 0)), Err(Invalid::State.into()));
}

#[test]
fn remap_commits_only_after_both_writes_return() {
    let mut files = Files::app();
    for at in 1..=2 {
        let (s, io, mut c) = files.run();
        let mut gate = PauseAfter::write(io, at);
        let f = step(core::pin::pin!(c.map_gpio(
            &mut gate,
            &s,
            Edge::Release,
            Some(Wave::Ram(1)),
            60
        )));
        assert!(f.is_pending());
        assert_eq!(c.state(), State::Starting);
        assert_eq!(
            s.run(c.play(&mut gate, &s, EFFECT)),
            Err(Invalid::State.into())
        );
        assert_eq!(
            s.run(c.map_gpio(&mut gate, &s, Edge::Release, None, 0)),
            Err(Invalid::State.into())
        );
        c.after_reset(&s);
        assert_eq!(c.state(), State::Reset);
    }
}

#[test]
fn remap_waits_for_the_pending_gpio_edge() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    s.run(c.map_gpio(&mut io, &s, Edge::Press, Some(Wave::Ram(1)), 60))
        .unwrap();
    let reg0 = reg(&s, x(MAP, 0));
    inject(&s, Inject::Event(0x0100_0011));
    assert_eq!(
        s.run(c.map_gpio(&mut io, &s, Edge::Press, None, 0)),
        Err(Invalid::Pending.into())
    );
    s.run(c.next_event(&mut io, &s)).unwrap();
    assert!(c.gpio_playing());
    assert_eq!(
        s.run(c.map_gpio(&mut io, &s, Edge::Press, None, 0)),
        Err(Invalid::State.into())
    );
    assert_eq!(reg(&s, x(MAP, 0)), reg0);
    inject(&s, Inject::Event(0x0100_0001));
    s.run(c.next_event(&mut io, &s)).unwrap();
    s.run(c.map_gpio(&mut io, &s, Edge::Press, None, 0))
        .unwrap();
}

#[test]
fn dropped_effect_settings_prevent_a_trigger() {
    let mut files = Files::app();
    for reg in [x(VIBE, 0), x(EXT, 0)] {
        let (s, mut io, mut c) = files.run();
        inject(&s, Inject::Drop(reg));
        assert_eq!(s.run(c.play(&mut io, &s, EFFECT)), Err(mismatch(reg)));
        assert_eq!(c.playing(), None);
        assert_eq!(c.state(), State::Failed);
    }
}

#[test]
fn stale_or_partial_waveforms_are_never_published() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    let addr = x(VIBE, 32 + reg(&s, x(VIBE, 9)) as usize + 3);
    inject(&s, Inject::Drop(addr));
    assert_eq!(s.run(c.upload(&mut io, &s, WAVE)), Err(mismatch(addr)));
    assert_eq!(s.run(c.counts(&mut io, &s)).unwrap().1, 0);
    assert_eq!(s.run(c.upload(&mut io, &s, WAVE)), Ok(Wave::Open(0)));
    let sine = Sine {
        period_ms: 6,
        level: 128,
        duration_ms: 120,
    };
    let addr = x(BUZZ, 1);
    inject(&s, Inject::Drop(addr));
    assert_eq!(s.run(c.sine(&mut io, &s, 0, sine)), Err(mismatch(addr)));
    assert_eq!(
        s.run(c.play(
            &mut io,
            &s,
            Effect {
                wave: Wave::Buzz(0),
                ..EFFECT
            }
        )),
        Err(Invalid::Effect.into())
    );
    assert_eq!(s.run(c.sine(&mut io, &s, 0, sine)), Ok(Wave::Buzz(0)));
}

#[test]
fn interrupted_gain_allows_retry_and_preserves_stop() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    s.run(c.gain(&mut io, &s, 75)).unwrap();
    let mut gate = PauseAfter::write(io, 1);
    assert!(step(core::pin::pin!(c.gain(&mut gate, &s, 20))).is_pending());
    let mut io = gate.into_inner();
    assert!(c.gain_pending());
    assert_eq!(c.gain_percent(), 75);
    assert_eq!(
        s.run(c.play(&mut io, &s, EFFECT)),
        Err(Invalid::State.into())
    );
    assert_eq!(s.run(c.suspend(&mut io, &s)), Err(Invalid::State.into()));
    s.run(c.gain(&mut io, &s, 20)).unwrap();
    assert!(!c.gain_pending());
    s.run(c.start_stream(&mut io, &s, STREAM, |_| {})).unwrap();
    let gain = x(EXT, 1);
    inject(&s, Inject::Drop(gain));
    assert_eq!(s.run(c.gain(&mut io, &s, 60)), Err(mismatch(gain)));
    assert!(c.gain_pending());
    s.run(c.stop_stream(&mut io, &s)).unwrap();
    assert_eq!(c.gain_percent(), 0);
    assert!(!c.gain_pending());
    assert_eq!(
        reg(&s, gain),
        u32::from(cs40l26::wire::attenuation(0).unwrap())
    );
    let mut gate = PauseAfter::write(io, 1);
    assert!(step(core::pin::pin!(c.gain(&mut gate, &s, 80))).is_pending());
    assert!(c.gain_pending());
    s.run(c.shutdown(&mut gate, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn typed_control_ownership_and_verification() {
    let mut files = Files::app();
    let (s, mut io, mut c) = files.run();
    for (owner, name, n) in [
        (EXT, b"SOURCE_ATTENUATION".as_slice(), 4),
        (MAP, b"ENT_MAP_TABLE_EVENT_DATA_PACKED", 8),
        (MBOX, b"QUEUE_RD", 4),
        (BUZZ, b"BUZZ_EFFECTS2_BUZZ_FREQ", 4),
        (VIBE, b"OWT_NEXT_XM", 4),
        (VIBE, b"WAVE_XM_TABLE", 4),
    ] {
        let ctl = Control {
            algorithm: owner.id & 0xffff,
            space: Space::X,
            name,
        };
        assert_eq!(
            s.run(c.write_control(&mut io, &s, ctl, &[0; 8][..n])),
            Err(Invalid::Control.into())
        );
    }
    let ctl = Control {
        algorithm: VIBE.id,
        space: Space::X,
        name: b"Q_STORED",
    };
    let q = x(VIBE, 5);
    inject(&s, Inject::Drop(q));
    assert_eq!(
        s.run(c.write_control(&mut io, &s, ctl, &42u32.to_be_bytes())),
        Err(mismatch(q))
    );
    assert_eq!(c.state(), State::Failed);
}
