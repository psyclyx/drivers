//! Synthetic HALO images, algorithm addresses and tuning controls.
use cirrus_dsp::{Algorithm, Register, Space, memory::XM};
use cirrus_dsp_model::image::Image;
use cs40l26::wire::{HAPTICS, algorithm};

/// Default test application.
pub const ROOT: Algorithm = Algorithm {
    id: HAPTICS,
    version: 0x0007_0230,
    x: 128,
    x_words: 64,
    y: 0,
    y_words: 16,
};
const fn algo(id: u32, x: u32, words: u32) -> Algorithm {
    Algorithm {
        id,
        version: 0x0001_0010,
        x,
        x_words: words,
        y: 64,
        y_words: 32,
    }
}
/// Runtime power management.
pub const PM: Algorithm = algo(algorithm::PM, 320, 192);
/// Queue controls.
pub const MBOX: Algorithm = algo(algorithm::MAILBOX, 512, 32);
/// GPIO mapping.
pub const MAP: Algorithm = algo(algorithm::EVENT_HANDLER, 544, 32);
/// Waveform generator.
pub const VIBE: Algorithm = algo(algorithm::VIBEGEN, 576, 512);
/// Sine generation.
pub const BUZZ: Algorithm = algo(algorithm::BUZZGEN, 1100, 32);
/// Legacy extension.
pub const EXT: Algorithm = algo(algorithm::EXT, 1140, 32);
/// GPIO output mask.
pub const GPIO: Algorithm = algo(algorithm::GPIO, 1180, 24);
/// A2H processing.
pub const A2H: Algorithm = algo(algorithm::A2H, 1210, 32);
/// Calibration.
pub const F0: Algorithm = algo(algorithm::F0_EST, 1242, 32);
/// Dynamic vibration limiter.
pub const DVL: Algorithm = algo(algorithm::DVL, 1274, 32);
/// Sensorless velocity control.
pub const SVC: Algorithm = algo(algorithm::SVC, 1306, 32);
/// Queue ring in the 32-bit alias.
pub const QUEUE: u32 = 0x0240_1000;
/// Queue length.
pub const SLOTS: u32 = 8;
/// Control address in the synthetic image.
pub const fn x(a: Algorithm, n: usize) -> Register {
    Register::new(XM.offset + (a.x as usize + n) * 4)
}
/// Y memory address in the synthetic image.
pub fn y(a: Algorithm, n: u32) -> Register {
    cirrus_dsp::Layout::Cs40l26
        .register(Space::Y, a.y + n, 0, 4)
        .unwrap()
}
fn symbols(i: &mut Image, a: Algorithm, names: &[(&[u8], u16, u32)]) {
    let symbols: Vec<_> = names
        .iter()
        .map(|&(name, word, len)| (Space::X, name, word, len))
        .collect();
    i.controls(a.id, &symbols);
}
fn block(i: &mut Image, word: u32, data: &[u32]) {
    let bytes: Vec<_> = data.iter().flat_map(|v| v.to_be_bytes()).collect();
    i.ram(Space::X, word, &bytes);
}
/// Test WMFW with the same metadata shapes as the hardware interface.
/// The model implements mailbox behavior independently of DSP opcodes.
pub fn firmware(root: Algorithm) -> Vec<u8> {
    build(root, false)
}
/// Extended image exposing either LS measurements or the EP destination.
pub fn characterized(root: Algorithm) -> Vec<u8> {
    build(root, true)
}
/// Large-signal calibration algorithm.
pub const LS: Algorithm = algo(algorithm::LS, 1360, 64);
/// Excursion protection algorithm.
pub const EP: Algorithm = algo(algorithm::EP, 1440, 64);

fn characterized_controls(i: &mut Image, calibrating: bool) {
    use cs40l26::calibration::load::{FIELDS, WORDS};
    let mut controls = Vec::new();
    if calibrating {
        symbols(
            i,
            LS,
            &[
                (b"STATE_CAL_RETURN_CODE", 0, 4),
                (b"PARAMS_TEMPERATURE", 1, 4),
            ],
        );
        let mut offset = 8;
        for field in FIELDS {
            controls.push((field.measured, offset, u32::from(field.words) * 4));
            offset += u16::from(field.words);
        }
        symbols(i, LS, &controls);
        block(i, LS.x, &[1, 0]);
        let words: [u32; WORDS] = core::array::from_fn(|n| 0x1000 + n as u32);
        block(i, LS.x + 8, &words);
    } else {
        controls.push((b"CFG".as_slice(), 0, 4));
        let mut offset = 48;
        for field in FIELDS {
            if let Some(name) = field.playback {
                offset -= u16::from(field.words);
                controls.push((name, offset, 4));
            }
        }
        symbols(i, EP, &controls);
        block(i, EP.x, &[0x61]);
    }
}
fn build(root: Algorithm, characterized: bool) -> Vec<u8> {
    let mut algorithms = vec![PM, MBOX, MAP, VIBE, BUZZ, EXT, GPIO, A2H, F0, DVL, SVC];
    let calibrating = root.id == cs40l26::wire::CALIBRATION;
    if characterized {
        algorithms.push(if calibrating { LS } else { EP });
    }
    let mut i = Image::new(root, &algorithms);
    if characterized {
        characterized_controls(&mut i, calibrating);
    }
    let mut root_symbols = vec![
        (b"HALO_STATE".as_slice(), 0, 4),
        (b"CALL_RAM_INIT", 1, 4),
        (b"FLAGS", 2, 4),
        (b"I2S_ATTENUATION", 3, 4),
        (b"REDC_PLAYTIME_MS", 7, 4),
    ];
    if root.version >= 0x0008_0102 {
        root_symbols.extend([
            (b"SOURCE_INVERT".as_slice(), 4, 4),
            (b"SOURCE_ATTENUATION", 5, 4),
            (b"BOOST_DISABLE_DELAY", 6, 4),
        ]);
    }
    symbols(&mut i, root, &root_symbols);
    let extension = if root.version >= 0x0008_0102 {
        root
    } else {
        EXT
    };
    symbols(
        &mut i,
        extension,
        &[
            (b"DBC_ENV_REL_COEF", 8, 4),
            (b"DBC_RISE_HEADROOM", 9, 4),
            (b"DBC_FALL_HEADROOM", 10, 4),
            (b"DBC_TX_LVL_THRESH_FS", 11, 4),
            (b"DBC_TX_LVL_HOLD_OFF_MS", 12, 4),
        ],
    );
    symbols(
        &mut i,
        PM,
        &[
            (b"PM_CUR_STATE", 0, 4),
            (b"PM_STATE_LOCKS", 1, 12),
            (b"PM_TIMER_TIMEOUT_TICKS", 4, 28),
            (b"POWER_ON_SEQUENCE", 16, 336),
            (b"ACTIVE_SEQUENCE", 112, 32),
        ],
    );
    symbols(
        &mut i,
        MBOX,
        &[
            (b"QUEUE_BASE", 0, 4),
            (b"QUEUE_RD", 3, 4),
            (b"STATUS", 4, 4),
        ],
    );
    symbols(&mut i, MAP, &[(b"ENT_MAP_TABLE_EVENT_DATA_PACKED", 0, 8)]);
    symbols(
        &mut i,
        VIBE,
        &[
            (b"TIMEOUT_MS", 0, 4),
            (b"TIMEOUT_GPI_MS", 1, 4),
            (b"PWLE_EXTEND_ZERO_CROSS", 2, 4),
            (b"F0_OTP_STORED", 3, 4),
            (b"REDC_OTP_STORED", 4, 4),
            (b"Q_STORED", 5, 4),
            (b"COMPENSATION_ENABLE", 6, 4),
            (b"NUM_OF_WAVES", 7, 4),
            (b"OWT_NUM_OF_WAVES_XM", 8, 4),
            (b"OWT_NEXT_XM", 9, 4),
            (b"OWT_SIZE_XM", 10, 4),
            (b"OWT_BASE_XM", 11, 4),
            (b"F0_OFFSET", 12, 4),
            (b"WAVE_XM_TABLE", 32, 4),
        ],
    );
    symbols(
        &mut i,
        EXT,
        &[
            (b"SOURCE_INVERT", 0, 4),
            (b"SOURCE_ATTENUATION", 1, 4),
            (b"BOOST_DISABLE_DELAY", 3, 4),
            (b"FLAGS", 2, 4),
        ],
    );
    let mut buzz = Vec::new();
    for slot in 0..5 {
        for field in ["DURATION", "FREQ", "LEVEL"] {
            buzz.push(format!("BUZZ_EFFECTS{}_BUZZ_{field}", slot + 2));
        }
    }
    let names: Vec<_> = buzz
        .iter()
        .enumerate()
        .map(|(n, s)| (s.as_bytes(), n as u16, 4))
        .collect();
    symbols(&mut i, BUZZ, &names);
    symbols(
        &mut i,
        GPIO,
        &[
            (b"GPI_ENABLE_BITMASK", 0, 4),
            (b"GPO_ENABLE_BITMASK", 1, 4),
            (b"SUP_GPI_COUNT", 2, 4),
        ],
    );
    symbols(
        &mut i,
        A2H,
        &[
            (b"A2HEN", 0, 4),
            (b"VOLUMELEVEL", 1, 4),
            (b"LRADELAYSAMPS", 2, 4),
        ],
    );
    i.typed_controls(
        F0.id,
        &[
            (Space::X, b"F0_EST", 0, 4),
            (Space::X, b"Q_EST", 1, 4),
            (Space::X, b"TONE_DURATION_MS", 2, 4),
            (Space::X, b"FREQ_SPAN", 3, 4),
            (Space::X, b"FREQ_CENTRE", 4, 4),
        ],
        4,
        7,
    );
    symbols(
        &mut i,
        DVL,
        &[(b"LRA_NORM_F0", 0, 4), (b"PEQ_COEF1_X", 1, 24)],
    );
    i.typed_controls(
        SVC.id,
        &[
            (Space::Y, b"RE_EST_STATUS", 0, 4),
            (Space::Y, b"LE_EST_STATUS", 1, 4),
        ],
        4,
        7,
    );
    block(&mut i, PM.x + 16, &[0x0005_0074, 0x0004_0033, 0x00ff_ffff]);
    block(&mut i, PM.x + 112, &[0x00ff_ffff]);
    block(&mut i, MBOX.x, &[QUEUE, SLOTS, QUEUE, QUEUE, 0]);
    block(&mut i, VIBE.x + 7, &[4, 0, 48, 200, 48]);
    block(&mut i, F0.x, &[0x0028_0000, 0x3100, 0, 40 << 14, 160 << 14]);
    block(&mut i, root.x + 7, &[24]);
    i.ram(Space::Y, SVC.y, &0x0004_3200u32.to_be_bytes());
    i.bytes()
}
