//! Bounded proofs of SIA8109 fields.
use crate::{Boost, Mode, Scene, wire};

#[kani::proof]
fn pulse_count() {
    let n: u8 = kani::any();
    if let Some(mode) = Mode::new(n) {
        let edges = mode.edges();
        assert!(edges > 0 && edges <= 31);
        assert!(edges % 2 == 1 && edges.div_ceil(2) == n);
    } else {
        assert!(n == 0 || n > 16);
    }
}

#[kani::proof]
fn boost_and_scene() {
    let code: u8 = kani::any();
    if let Some(b) = Boost::decode(code) {
        assert_eq!(b as u8, code);
    } else {
        assert!(!matches!(code, 0xc6 | 0xc8 | 0xcc | 0xce));
    }
    let s = match code {
        0 => Scene::Voice,
        1 => Scene::Receiver,
        _ => Scene::Playback,
    };
    let msg = s.message();
    assert_eq!(msg[0], wire::SYSCTRL);
    assert_eq!(msg[1 + wire::EXCUR_CTRL_2 as usize], 0);
    assert!(Boost::decode(msg[1 + wire::BOOST_CFG as usize]).is_some());
}

#[kani::proof]
fn selected_boost_in_initial_message() {
    let code: u8 = kani::any();
    let Some(boost) = Boost::decode(code) else {
        return;
    };
    let scene = match kani::any::<u8>() {
        0 => Scene::Voice,
        1 => Scene::Playback,
        _ => Scene::Receiver,
    };
    let profile = scene.with_boost(boost);
    let msg = profile.message();
    let i: usize = kani::any();
    if i < msg.len() {
        assert_eq!(
            msg[i],
            if i == 1 + wire::BOOST_CFG as usize {
                code
            } else {
                scene.message()[i]
            }
        );
    }
    assert_eq!(crate::Profile::from(scene).message(), scene.message());
}
