//! The AT / PS/2 keyboard: `drivers/input/keyboard/atkbd.c` without the
//! input device, sysfs and the LED/repeat work queue.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Keyboard::probe`] | `atkbd_probe` |
//! | [`Keyboard::select_set`] | `atkbd_select_set` |
//! | [`Keyboard::reset_state`] | `atkbd_reset_state` |
//! | [`Keyboard::activate`], [`deactivate`](Keyboard::deactivate) | `atkbd_activate`, `atkbd_deactivate` |
//! | [`Keyboard::set_leds`], [`set_repeat_rate`](Keyboard::set_repeat_rate) | `atkbd_set_leds`, `atkbd_set_repeat_rate` |
//! | [`Keyboard::receive_byte`] | `ps2_interrupt` → `atkbd_receive_byte` |
//! | [`KbdDecoder`] | the "accessed only from interrupt" half of `struct atkbd` |
//!
//! The keymap is Linux's default (`atkbd_set2_keycode` / `atkbd_set3_keycode`
//! through `atkbd_unxlate_table` on a translating controller); a caller
//! wanting `setkeycodes` remaps [`KbdEvent::Key::scancode`].

use hw::{Diag, Sleep, ignore, log};

use crate::ctrl::Config;
use crate::error::{Fault, Result, Step, Unsupported};
use crate::ps2::{self, Disposition, Ps2Dev, Ps2Port, Ps2Protocol, RxByte, RxFlags};
use crate::wire::Cmd;
use crate::wire::cmd::{is_keyboard_id, ret};
use crate::wire::set2::{
    ATKBD_KEY_NULL, ATKBD_KEY_UNKNOWN, ATKBD_KEYMAP_SIZE, ATKBD_SCR_1, ATKBD_SCR_2, ATKBD_SCR_4,
    ATKBD_SCR_8, ATKBD_SCR_CLICK, ATKBD_SCR_LEFT, ATKBD_SCR_RIGHT, ATKBD_SET2_KEYCODE,
    ATKBD_SET3_KEYCODE, ATKBD_UNXLATE_TABLE,
};

/// `xl_table[]`: the protocol bytes whose high bit must not be taken as
/// "release" on a translating controller until the matching make code was
/// seen (`atkbd_need_xlate` / `atkbd_calculate_xl_bit`).
const XL_TABLE: [u8; 6] = [
    ret::BAT,
    ret::KBD_ERR,
    ret::ACK,
    ret::NAK,
    ret::HANJA,
    ret::HANGEUL,
];

/// `atkbd_need_xlate`: strip the release bit from `code`?
#[inline]
#[must_use]
pub fn need_xlate(xl_bit: u8, code: u8) -> bool {
    if code == ret::EMUL0 || code == ret::EMUL1 {
        return false;
    }
    for (i, &x) in XL_TABLE.iter().enumerate() {
        if code == x {
            return xl_bit & (1 << i) != 0;
        }
    }
    true
}

/// `atkbd_calculate_xl_bit`: remember a make (bit set) / break (bit
/// cleared) of a key whose set-1 code collides with a protocol byte.
#[inline]
#[must_use]
pub fn calculate_xl_bit(xl_bit: u8, code: u8) -> u8 {
    for (i, &x) in XL_TABLE.iter().enumerate() {
        if (code ^ x).trailing_zeros() >= 7 {
            return if code & 0x80 == 0 {
                xl_bit | (1 << i)
            } else {
                xl_bit & !(1 << i)
            };
        }
    }
    xl_bit
}

/// `atkbd_compat_scancode`: the keymap index for `code` with the `0xe0`
/// prefix state `emul` (1 after `0xe0`) in scancode set `set`.
#[inline(always)]
#[must_use]
pub const fn compat_scancode(set: u8, emul: u8, code: u8) -> u16 {
    let code = code as u16;
    if set == 3 {
        if emul == 1 { code | 0x100 } else { code }
    } else {
        let code = (code & 0x7f) | ((code & 0x80) << 1);
        if emul == 1 { code | 0x80 } else { code }
    }
}

/// `atkbd_set_keycode_table` for one entry: the default keycode of compat
/// scancode `scancode` in `set` on a (non-)translating controller.
#[inline]
#[must_use]
pub fn default_keycode(set: u8, translated: bool, scancode: u16) -> u16 {
    let i = (scancode as usize) & (ATKBD_KEYMAP_SIZE - 1);
    if set == 3 {
        ATKBD_SET3_KEYCODE[i]
    } else if translated {
        // keycode[i] = set2[unxlate[i & 0x7f] | (i & 0x80)] for i < 0x100; 0 above.
        if i >= 0x100 {
            0
        } else {
            let s2 = usize::from(ATKBD_UNXLATE_TABLE[i & 0x7f]) | (i & 0x80);
            ATKBD_SET2_KEYCODE[s2]
        }
    } else {
        ATKBD_SET2_KEYCODE[i]
    }
}

/// `atkbd_set_repeat_rate`'s encoding: the `SETREP` parameter for a
/// period and delay in ms, and the values the keyboard will actually use
/// (rounded up to the table).
#[must_use]
pub fn repeat_rate_param(period_ms: u16, delay_ms: u16) -> (u8, u16, u16) {
    const PERIOD: [u16; 32] = [
        33, 37, 42, 46, 50, 54, 58, 63, 67, 75, 83, 92, 100, 109, 116, 125, 133, 149, 167, 182,
        200, 217, 232, 250, 270, 303, 333, 370, 400, 435, 470, 500,
    ];
    const DELAY: [u16; 4] = [250, 500, 750, 1000];
    let mut i = 0;
    while i < PERIOD.len() - 1 && PERIOD[i] < period_ms {
        i += 1;
    }
    let mut j = 0;
    while j < DELAY.len() - 1 && DELAY[j] < delay_ms {
        j += 1;
    }
    ((i as u8) | ((j as u8) << 5), PERIOD[i], DELAY[j])
}

/// The three standard LEDs (`LED_SCROLLL`, `LED_NUML`, `LED_CAPSL`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Leds {
    /// Scroll Lock.
    pub scroll: bool,
    /// Num Lock.
    pub num: bool,
    /// Caps Lock.
    pub caps: bool,
}

impl Leds {
    /// All off.
    pub const OFF: Self = Self {
        scroll: false,
        num: false,
        caps: false,
    };
    /// The `SETLEDS` parameter (`atkbd_set_leds`).
    #[inline(always)]
    #[must_use]
    pub const fn param(self) -> u8 {
        (self.scroll as u8) | ((self.num as u8) << 1) | ((self.caps as u8) << 2)
    }
    /// Decode a `SETLEDS` parameter (for models).
    #[inline(always)]
    #[must_use]
    pub const fn from_param(p: u8) -> Self {
        Self {
            scroll: p & 1 != 0,
            num: p & 2 != 0,
            caps: p & 4 != 0,
        }
    }
}

/// What one received byte turned into (`atkbd_receive_byte`'s
/// `input_event`s and warnings).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KbdEvent {
    /// A key with a known keycode.
    Key {
        /// Linux `KEY_*` keycode from the default keymap.
        keycode: u16,
        /// The compat scancode it came from (`MSC_SCAN`).
        scancode: u16,
        /// Break (release) rather than make.
        release: bool,
    },
    /// A scancode the keymap has nothing for ("Unknown key ...").
    Unknown {
        /// The compat scancode.
        scancode: u16,
        /// Released rather than pressed.
        release: bool,
    },
    /// A scroll-wheel pseudo key (only with `scroll` enabled).
    Scroll {
        /// `REL_WHEEL` delta.
        wheel: i8,
        /// `REL_HWHEEL` delta.
        hwheel: i8,
        /// `BTN_MIDDLE` state, if the click key.
        click: Option<bool>,
    },
    /// `0xaa`: the keyboard completed a BAT, it was reset or hot-plugged;
    /// Linux disables input and reconnects (re-probes).
    Bat,
    /// A spurious ACK or NAK outside a command ("Some program might be
    /// trying to access hardware directly").
    Spurious {
        /// The byte.
        byte: u8,
    },
    /// `0xff`: "too many keys pressed".
    TooManyKeys,
}

/// The receive-side state of a keyboard (`struct atkbd`'s "accessed only
/// from interrupt" fields plus the keymap selection).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KbdDecoder {
    /// The controller translates set 2 to set 1 (`SERIO_8042_XL`).
    pub translated: bool,
    /// Scancode set in use (2 or 3).
    pub set: u8,
    /// Decode the scroll-wheel keys of MS Office keyboards (`atkbd.scroll`).
    pub scroll: bool,
    /// Events are reported (`atkbd->enabled`).
    pub enabled: bool,
    emul: u8,
    release: bool,
    xl_bit: u8,
    /// `atkbd->err_count`.
    pub err_count: u32,
}

impl KbdDecoder {
    /// A decoder for scancode set 2 on a controller that does (not)
    /// translate, disabled until [`enable`](Self::enable).
    #[must_use]
    pub const fn new(translated: bool) -> Self {
        Self {
            translated,
            set: 2,
            scroll: false,
            enabled: false,
            emul: 0,
            release: false,
            xl_bit: 0,
            err_count: 0,
        }
    }
    /// `atkbd_enable`.
    pub fn enable(&mut self) {
        self.enabled = true;
    }
    /// `atkbd_disable`: drop everything but ACKs and command responses.
    pub fn disable(&mut self) {
        self.enabled = false;
    }

    /// `atkbd_receive_byte`: one byte from the keyboard (already past the
    /// PS/2 ACK/response filter) to at most one event.
    #[inline]
    pub fn receive_byte(&mut self, data: u8) -> Option<KbdEvent> {
        if !self.enabled {
            return None;
        }
        let mut code = data;
        if self.translated {
            if self.emul != 0 || need_xlate(self.xl_bit, code) {
                self.release = code >> 7 != 0;
                code &= 0x7f;
            }
            if self.emul == 0 {
                self.xl_bit = calculate_xl_bit(self.xl_bit, data);
            }
        }
        match code {
            ret::BAT => {
                self.enabled = false;
                return Some(KbdEvent::Bat);
            }
            ret::EMUL0 => {
                self.emul = 1;
                return None;
            }
            ret::EMUL1 => {
                self.emul = 2;
                return None;
            }
            ret::RELEASE => {
                self.release = true;
                return None;
            }
            ret::ACK | ret::NAK => return Some(KbdEvent::Spurious { byte: data }),
            ret::KBD_ERR => {
                self.err_count += 1;
                return Some(KbdEvent::TooManyKeys);
            }
            _ => {}
        }
        let scancode = compat_scancode(self.set, self.emul, code);
        if self.emul != 0 {
            self.emul -= 1;
            if self.emul != 0 {
                return None;
            }
        }
        let keycode = default_keycode(self.set, self.translated, scancode);
        let release = self.release;
        self.release = false;
        match keycode {
            ATKBD_KEY_NULL => None,
            ATKBD_KEY_UNKNOWN => Some(KbdEvent::Unknown { scancode, release }),
            ATKBD_SCR_1 | ATKBD_SCR_2 | ATKBD_SCR_4 | ATKBD_SCR_8 | ATKBD_SCR_CLICK
            | ATKBD_SCR_LEFT | ATKBD_SCR_RIGHT => {
                if !self.scroll {
                    return None;
                }
                let (mut wheel, mut hwheel, mut click) = (0i8, 0i8, None);
                match keycode {
                    ATKBD_SCR_1 => wheel = 1,
                    ATKBD_SCR_2 => wheel = 2,
                    ATKBD_SCR_4 => wheel = 4,
                    ATKBD_SCR_8 => wheel = 8,
                    ATKBD_SCR_CLICK => click = Some(!release),
                    ATKBD_SCR_LEFT => hwheel = -1,
                    _ => hwheel = 1,
                }
                if release {
                    wheel = -wheel;
                }
                Some(KbdEvent::Scroll {
                    wheel,
                    hwheel,
                    click,
                })
            }
            _ => Some(KbdEvent::Key {
                keycode,
                scancode,
                release,
            }),
        }
    }
}

impl Ps2Protocol for KbdDecoder {
    /// `atkbd_pre_receive_byte`: on x86 every byte is processed (frame
    /// errors are not retried, "controllers there typically do not
    /// implement this command").
    fn pre_receive(&self, _flags: RxFlags) -> Disposition {
        Disposition::Process
    }
    fn receive(&mut self, data: u8) {
        let _ = self.receive_byte(data);
    }
}

/// One keyboard on one port: the PS/2 exchange state, the decoder and
/// what `atkbd_probe` / `atkbd_select_set` learned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Keyboard {
    ps2: Ps2Dev,
    /// The receive-side state.
    pub dec: KbdDecoder,
    /// Keyboard id (`0xab83` normally, `0xabba` for one that answers no
    /// GETID, `0xaca1` NCD).
    pub id: u16,
    /// Extra keys enabled (`atkbd->extra`).
    pub extra: bool,
}

impl Keyboard {
    /// A keyboard behind a controller that does (not) translate.
    #[must_use]
    pub const fn new(translated: bool) -> Self {
        Self {
            ps2: Ps2Dev::new(),
            dec: KbdDecoder::new(translated),
            id: 0,
            extra: false,
        }
    }

    /// Scancode set in use.
    #[inline(always)]
    #[must_use]
    pub const fn set(&self) -> u8 {
        self.dec.set
    }
    /// Is a command exchange in progress?
    #[inline(always)]
    #[must_use]
    pub const fn busy(&self) -> bool {
        self.ps2.busy()
    }

    /// The data path: a byte from the controller's keyboard port
    /// (`ps2_interrupt`): consumed by a command exchange, or decoded.
    #[inline]
    pub fn receive_byte(&mut self, b: RxByte) -> Option<KbdEvent> {
        let disp = self.dec.pre_receive(b.flags);
        let data = self.ps2.receive(b, disp)?;
        self.dec.receive_byte(data)
    }

    /// `ps2_command` on this keyboard.
    pub async fn command<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        cmd: Cmd,
        param: &mut [u8],
    ) -> Result<()> {
        ps2::command(hal, port, &mut self.ps2, &mut self.dec, cfg, cmd, param).await
    }

    /// `atkbd_probe`: optionally reset the keyboard (`atkbd.reset`; off
    /// by default on x86), read the id (`0xab 0x83` normally; a keyboard
    /// that fails GETID but takes `SETLEDS` is `0xabba`), refuse
    /// non-keyboard ids and NCD terminals on translating controllers, then
    /// deactivate so nothing disturbs the rest of the setup. Returns the id.
    pub async fn probe<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        reset: bool,
    ) -> Result<u16> {
        if reset
            && self
                .command(hal, port, cfg, Cmd::ATKBD_RESET_BAT, &mut [0; 2])
                .await
                .is_err()
        {
            log!(hal, Warn, "keyboard reset failed");
        }
        let mut param = [0xa5u8; 2];
        if self
            .command(hal, port, cfg, Cmd::ATKBD_GETID, &mut param)
            .await
            .is_err()
        {
            // "If the get ID command failed, we check if we can at least set
            // the LEDs on the keyboard. This should work on every keyboard."
            let mut p = [0u8];
            self.command(hal, port, cfg, Cmd::ATKBD_SETLEDS, &mut p)
                .await?;
            self.id = 0xabba;
            return Ok(self.id);
        }
        if !is_keyboard_id(param[0]) {
            return Err(Fault::NoDevice { got: param }.into());
        }
        self.id = (u16::from(param[0]) << 8) | u16::from(param[1]);
        if self.id == 0xaca1 && self.dec.translated {
            log!(
                hal,
                Error,
                "NCD terminal keyboards are only supported on non-translating controllers. Use i8042.direct=1 to disable translation."
            );
            return Err(Unsupported::NcdTranslated.into());
        }
        // "Make sure nothing is coming from the keyboard and disturbs our
        // internal state."
        self.deactivate(hal, port, cfg).await;
        Ok(self.id)
    }

    /// `atkbd_select_set`: pick scancode set 2 or 3 (`target_set`), with
    /// the known special keyboards, the IBM extra keys (`allow_extra`) and
    /// the terminal mode left at Linux's defaults (off). Records and
    /// returns the set in use.
    pub async fn select_set<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        target_set: u8,
        allow_extra: bool,
    ) -> u8 {
        self.extra = false;
        let set = self
            .do_select_set(hal, port, cfg, target_set, allow_extra)
            .await;
        self.dec.set = set;
        set
    }

    async fn do_select_set<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        target_set: u8,
        allow_extra: bool,
    ) -> u8 {
        let mut param = [0u8; 2];
        if self.dec.translated {
            return 2;
        }
        if self.id == 0xaca1 {
            // linux: atkbd_select_set() ignores the NCD keyboard's SSCANSET result.
            param[0] = 3;
            let r = self
                .command(hal, port, cfg, Cmd::ATKBD_SSCANSET, &mut param)
                .await;
            ignore(hal, Step::SelectSet, r);
            return 3;
        }
        if allow_extra {
            param[0] = 0x71;
            if self
                .command(hal, port, cfg, Cmd::ATKBD_EX_ENABLE, &mut param)
                .await
                .is_ok()
            {
                self.extra = true;
                return 2;
            }
        }
        if target_set != 3 {
            return 2;
        }
        if self
            .command(hal, port, cfg, Cmd::ATKBD_OK_GETID, &mut param)
            .await
            .is_ok()
        {
            self.id = (u16::from(param[0]) << 8) | u16::from(param[1]);
            return 2;
        }
        param[0] = 3;
        if self
            .command(hal, port, cfg, Cmd::ATKBD_SSCANSET, &mut param)
            .await
            .is_err()
        {
            return 2;
        }
        param[0] = 0;
        if self
            .command(hal, port, cfg, Cmd::ATKBD_GSCANSET, &mut param)
            .await
            .is_err()
        {
            return 2;
        }
        if param[0] != 3 {
            param[0] = 2;
            if self
                .command(hal, port, cfg, Cmd::ATKBD_SSCANSET, &mut param)
                .await
                .is_err()
            {
                return 2;
            }
        }
        // linux: atkbd_select_set() ignores SETALL_MBR's result.
        let r = self
            .command(hal, port, cfg, Cmd::ATKBD_SETALL_MBR, &mut param)
            .await;
        ignore(hal, Step::SelectSet, r);
        3
    }

    /// `atkbd_reset_state`: LEDs off, autorepeat fastest.
    pub async fn reset_state<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<()> {
        self.command(hal, port, cfg, Cmd::ATKBD_SETLEDS, &mut [0])
            .await?;
        self.command(hal, port, cfg, Cmd::ATKBD_SETREP, &mut [0])
            .await
    }

    /// `atkbd_activate`: enable scanning (`0xf4`). Also enables the
    /// decoder (`atkbd_enable`, which Linux does just before).
    pub async fn activate<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) -> Result<()> {
        self.dec.enable();
        if let Err(e) = self
            .command(hal, port, cfg, Cmd::ATKBD_ENABLE, &mut [])
            .await
        {
            log!(hal, Error, "Failed to enable keyboard");
            return Err(e);
        }
        Ok(())
    }

    /// `atkbd_deactivate`: reset to defaults and disable scanning (`0xf5`).
    /// Failure is logged, as in Linux.
    pub async fn deactivate<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
    ) {
        if self
            .command(hal, port, cfg, Cmd::ATKBD_RESET_DIS, &mut [])
            .await
            .is_err()
        {
            log!(hal, Error, "Failed to deactivate keyboard");
        }
    }

    /// `atkbd_set_leds` for the three standard LEDs (the extra LEDs of
    /// `EX_SETLEDS` are left off).
    pub async fn set_leds<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        leds: Leds,
    ) -> Result<()> {
        self.command(hal, port, cfg, Cmd::ATKBD_SETLEDS, &mut [leds.param()])
            .await?;
        if self.extra {
            self.command(hal, port, cfg, Cmd::ATKBD_EX_SETLEDS, &mut [0, 0])
                .await?;
        }
        Ok(())
    }

    /// `atkbd_set_repeat_rate`: program the typematic period and delay
    /// (ms); returns what the keyboard will use.
    pub async fn set_repeat_rate<H: Sleep + Diag, P: Ps2Port<H>>(
        &mut self,
        hal: &H,
        port: &mut P,
        cfg: &Config,
        period_ms: u16,
        delay_ms: u16,
    ) -> Result<(u16, u16)> {
        let (p, period, delay) = repeat_rate_param(period_ms, delay_ms);
        self.command(hal, port, cfg, Cmd::ATKBD_SETREP, &mut [p])
            .await?;
        Ok((period, delay))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeat_rate_rounds_up() {
        assert_eq!(repeat_rate_param(0, 0), (0, 33, 250));
        assert_eq!(repeat_rate_param(33, 250), (0, 33, 250));
        assert_eq!(repeat_rate_param(34, 251), (1 | (1 << 5), 37, 500));
        assert_eq!(repeat_rate_param(9999, 9999), (31 | (3 << 5), 500, 1000));
        assert_eq!(
            Leds {
                scroll: true,
                num: false,
                caps: true
            }
            .param(),
            5
        );
        assert_eq!(
            Leds::from_param(2),
            Leds {
                scroll: false,
                num: true,
                caps: false
            }
        );
    }

    #[test]
    fn set2_raw_decode() {
        let mut d = KbdDecoder::new(false);
        d.enable();
        // 'A' make, break.
        assert_eq!(
            d.receive_byte(0x1c),
            Some(KbdEvent::Key {
                keycode: 30,
                scancode: 0x1c,
                release: false
            })
        );
        assert_eq!(d.receive_byte(0xf0), None);
        assert_eq!(
            d.receive_byte(0x1c),
            Some(KbdEvent::Key {
                keycode: 30,
                scancode: 0x1c,
                release: true
            })
        );
        // Right Ctrl: e0 14.
        assert_eq!(d.receive_byte(0xe0), None);
        assert_eq!(
            d.receive_byte(0x14),
            Some(KbdEvent::Key {
                keycode: 97,
                scancode: 0x94,
                release: false
            })
        );
        // Pause: e1 14 77. The second byte after e1 produces, with emul
        // down to 1 so it carries the 0x80 "prefixed" bit: compat 0xf7,
        // which atkbd_set2_keycode maps to KEY_PAUSE (119).
        assert_eq!(d.receive_byte(0xe1), None);
        assert_eq!(d.receive_byte(0x14), None);
        assert_eq!(
            d.receive_byte(0x77),
            Some(KbdEvent::Key {
                keycode: 119,
                scancode: 0xf7,
                release: false
            })
        );
        assert_eq!(d.receive_byte(0xaa), Some(KbdEvent::Bat));
        assert!(!d.enabled);
    }

    #[test]
    fn translated_decode_and_xl_bits() {
        let mut d = KbdDecoder::new(true);
        d.enable();
        // Set-1 'A' is 0x1e: make, break (high bit).
        assert_eq!(
            d.receive_byte(0x1e),
            Some(KbdEvent::Key {
                keycode: 30,
                scancode: 0x1e,
                release: false
            })
        );
        assert_eq!(
            d.receive_byte(0x9e),
            Some(KbdEvent::Key {
                keycode: 30,
                scancode: 0x1e,
                release: true
            })
        );
        // 0xfa with the xl bit clear is a spurious ACK, not the break of 0x7a.
        assert_eq!(
            d.receive_byte(0xfa),
            Some(KbdEvent::Spurious { byte: 0xfa })
        );
        // After the make of set-1 0x7a (which sets the ACK xl bit), 0xfa
        // is its break. Set-1 0x7a unxlates to set-2 0x65, which Linux's
        // default keymap leaves unknown.
        assert_eq!(
            d.receive_byte(0x7a),
            Some(KbdEvent::Unknown {
                scancode: 0x7a,
                release: false
            })
        );
        assert_eq!(
            d.receive_byte(0xfa),
            Some(KbdEvent::Unknown {
                scancode: 0x7a,
                release: true
            })
        );
        // e0 prefixed: Right Ctrl set-1 is e0 1d.
        assert_eq!(d.receive_byte(0xe0), None);
        assert_eq!(
            d.receive_byte(0x1d),
            Some(KbdEvent::Key {
                keycode: 97,
                scancode: 0x9d,
                release: false
            })
        );
        assert_eq!(d.receive_byte(0xff), Some(KbdEvent::TooManyKeys));
        assert_eq!(d.err_count, 1);
        assert_eq!(compat_scancode(3, 1, 0x12), 0x112);
        assert_eq!(compat_scancode(2, 0, 0x83), 0x103);
        assert_eq!(default_keycode(2, false, 0x103), 65);
        assert_eq!(default_keycode(3, false, 0x07), 59);
        assert_eq!(default_keycode(2, true, 0x100), 0);
    }

    #[test]
    fn scroll_keys() {
        let mut d = KbdDecoder::new(false);
        d.enable();
        d.scroll = true;
        // ATKBD_SCR_CLICK is set-2 0xe0 ... the table maps compat 0x1e0? no:
        // scroll keys are set via setkeycodes in Linux; the default table has
        // none of them, so the default decoder never produces Scroll.
        assert!(matches!(d.receive_byte(0x1c), Some(KbdEvent::Key { .. })));
        let mut d = KbdDecoder::new(false);
        assert_eq!(d.receive_byte(0x1c), None, "disabled decoder drops");
        d.enable();
        assert!(matches!(d.receive_byte(0x7f), Some(KbdEvent::Key { .. })));
    }
}
