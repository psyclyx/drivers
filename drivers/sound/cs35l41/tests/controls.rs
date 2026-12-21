//! Interrupted writable controls and converter settings.
mod common;

use cirrus_dsp::{Algorithm, Firmware, Space};
use cirrus_dsp_model::{Fault as DropFault, PauseAfter};
use common::{bring_up, profile, register};
use cs35l41::{
    Error, Fault, Invalid, Output, State,
    dsp::Control,
    regs,
    update::{CSPL, Progress},
};
use cs35l41_model::LEVEL;
use hw::exec::step;

#[test]
fn an_unconfirmed_limit_blocks_playback_but_not_mute_or_retry() {
    let (s, mut io, mut c) = bring_up();
    s.run(c.play(&mut io, &s, Output::Direct, LEVEL)).unwrap();
    let mut gate = PauseAfter::write(io, 1);
    assert!(step(core::pin::pin!(c.peak_limit(&mut gate, &s, 800))).is_pending());
    assert_eq!(c.update_progress(), Progress::Limit);
    let mut io = gate.into_inner();
    s.run(c.mute(&mut io, &s, true)).unwrap();
    assert_eq!(
        s.run(c.mute(&mut io, &s, false)),
        Err(Invalid::Updating.into())
    );
    s.run(c.stop(&mut io, &s)).unwrap();
    assert_eq!(
        s.run(c.play(&mut io, &s, Output::Direct, LEVEL)),
        Err(Invalid::Updating.into())
    );
    assert!(s.run(c.hibernate(&mut io, &s)).is_err());
    let reg = regs::BSTCVRT_PEAK_CUR;
    s.with_device(|d, _| d.device.mem.inject(DropFault::Drop(reg)));
    assert_eq!(
        s.run(c.peak_limit(&mut io, &s, 1200)),
        Err(Error::Device(Fault::Readback(reg.offset)))
    );
    assert_eq!(c.update_progress(), Progress::Limit);
    assert_eq!(s.run(c.peak_limit(&mut io, &s, 1200)), Ok(1200));
    assert_eq!(c.update_progress(), Progress::Idle);
    s.run(c.play(&mut io, &s, Output::Direct, LEVEL)).unwrap();
}

#[test]
fn generic_writes_cannot_submit_a_cspl_command() {
    let image = profile(false);
    let firmware = Firmware::parse(&image).unwrap();
    let (s, mut io, mut c) = bring_up();
    let mut storage = [Algorithm::EMPTY];
    let dir = s
        .run(c.boot_dsp(&mut io, &s, firmware, &[], &mut storage))
        .unwrap();
    let control = Control {
        firmware,
        algorithm: CSPL,
        space: Space::X,
        name: b"CSPL_COMMAND",
    };
    assert_eq!(
        s.run(c.write_control(&mut io, &s, dir, control, &8u32.to_be_bytes())),
        Err(Invalid::Control.into())
    );
    assert_eq!(c.update_progress(), Progress::Idle);
}

#[test]
fn readable_control_is_checked_across_words_and_cancellation() {
    let image = profile(false);
    let firmware = Firmware::parse(&image).unwrap();
    for dropped in [true, false] {
        let (s, mut io, mut c) = bring_up();
        let mut storage = [Algorithm::EMPTY];
        let dir = s
            .run(c.boot_dsp(&mut io, &s, firmware, &[], &mut storage))
            .unwrap();
        let control = Control {
            firmware,
            algorithm: CSPL,
            space: Space::Y,
            name: b"CSPL_UPDATE_PARAMS_CONFIG",
        };
        let reg = register(Space::Y, 7);
        s.run(c.play(&mut io, &s, Output::Protected, LEVEL))
            .unwrap();
        if dropped {
            s.with_device(|d, _| d.device.mem.inject(DropFault::Drop(reg)));
            assert_eq!(
                s.run(c.write_control(&mut io, &s, dir, control, &[1; 32])),
                Err(Error::Device(Fault::Readback(reg.offset)))
            );
        } else {
            let mut gate = PauseAfter::write(io, 1);
            assert!(
                step(core::pin::pin!(
                    c.write_control(&mut gate, &s, dir, control, &[1; 32])
                ))
                .is_pending()
            );
            io = gate.into_inner();
        }
        assert_eq!(c.update_progress(), Progress::Uncertain);
        assert_eq!(
            s.run(c.peak_limit(&mut io, &s, 800)),
            Err(Invalid::Updating.into())
        );
        s.run(c.mute(&mut io, &s, true)).unwrap();
        s.run(c.shutdown(&mut io, &s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(c.update_progress(), Progress::Idle);
    }
}
