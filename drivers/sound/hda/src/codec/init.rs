//! Bringing a parsed configuration up: the verbs behind
//! `snd_hda_gen_init` for the scoped parser (`set_output_and_unmute`,
//! `snd_hda_activate_path`, `activate_amp_in/out`, `init_amp`,
//! `set_pin_eapd`, `path_power_update`, `hda_set_power_state`,
//! `snd_hda_codec_setup_stream`, `snd_hda_jack_pin_sense`,
//! `snd_hda_gen_update_outputs`).
//!
//! Every function here is `async` over a [`Controller`] and yields only
//! through its verb execution. The decisions (which amp value, which pin
//! control, which outputs to mute) are pure functions beside them.

use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

use super::parser::{AutoPinConfig, MAX_OUTS, OutType};
use super::path::{NidPath, OutputPaths, Paths};
use super::{AmpDir, Codec};
use crate::ctrl::Controller;
use crate::error::{BadCodec, Error, Fault, Invalid, Result, Wait};
use crate::wire::verb::verb;
use crate::wire::{
    AmpSet, ConvStream, EapdBtl, PinCaps, PinCtl, PinSense, PowerState, PowerStateStatus,
    StreamFormat, WidgetCaps, WidgetType,
};

/// `set_pin_target` + `update_pin_ctl`: correct `val` against the pin's
/// capabilities and write `SET_PIN_WIDGET_CONTROL`. Returns what was written.
pub async fn set_pin_ctl<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    pin: u8,
    val: PinCtl,
) -> Result<PinCtl> {
    let val = val.corrected(codec.pin_caps(pin));
    ctrl.codec_write(
        hal,
        codec.cad,
        pin,
        verb::SET_PIN_WIDGET_CONTROL,
        u16::from(val.0),
    )
    .await?;
    Ok(val)
}

/// `set_pin_eapd`: turn the external amplifier on or off if the pin has
/// EAPD (`AC_PINCAP_EAPD`); `inv_eapd` inverts the sense (some codecs).
pub async fn set_pin_eapd<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    pin: u8,
    enable: bool,
    inv_eapd: bool,
) -> Result<bool> {
    if !codec.pin_caps(pin).is_set(PinCaps::EAPD) {
        return Ok(false);
    }
    let enable = enable != inv_eapd;
    let val = if enable {
        EapdBtl(0).with(EapdBtl::EAPD, 1)
    } else {
        EapdBtl(0)
    };
    ctrl.codec_write(
        hal,
        codec.cad,
        pin,
        verb::SET_EAPD_BTLENABLE,
        u16::from(val.0),
    )
    .await?;
    Ok(true)
}

/// `update_amp` for one amp: `SET_AMP_GAIN_MUTE` on both channels of
/// `dir` (index `idx` for inputs) to `value` (gain in bits 6..0, mute bit 7).
pub async fn set_amp<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    nid: u8,
    dir: AmpDir,
    idx: u8,
    value: u8,
) -> Result<()> {
    let set = match dir {
        AmpDir::Output => AmpSet::output_stereo(value & 0x80 != 0, value & 0x7f),
        AmpDir::Input => AmpSet::input_stereo(idx, value & 0x80 != 0, value & 0x7f),
    };
    ctrl.codec_write(hal, codec.cad, nid, verb::SET_AMP_GAIN_MUTE, set.payload())
        .await
}

/// `has_amp_in`: an input amp counts except on a pin that is not the
/// path's source.
fn has_amp_in<const N: usize>(codec: &Codec<N>, path: &NidPath, i: usize) -> bool {
    let nid = path.path[i];
    let caps = codec.wcaps(nid);
    if !caps.is_set(WidgetCaps::IN_AMP) {
        return false;
    }
    !(caps.widget_type() == Some(WidgetType::Pin) && i > 0)
}

/// `has_amp_out`: an output amp counts except on a pin that is the
/// path's source.
fn has_amp_out<const N: usize>(codec: &Codec<N>, path: &NidPath, i: usize) -> bool {
    let nid = path.path[i];
    let caps = codec.wcaps(nid);
    if !caps.is_set(WidgetCaps::OUT_AMP) {
        return false;
    }
    !(caps.widget_type() == Some(WidgetType::Pin) && i == 0)
}

/// `snd_hda_activate_path(codec, path, enable, add_aamix = false)`: walk
/// the path from sink to source; where a widget has several inputs and
/// is not a mixer write its connection select; on every input amp set the
/// path's input to the activation value and the other inputs to the
/// deactivation value (`init_amp` + `activate_amp_in`); on every output
/// amp set the activation value (`activate_amp_out`). Amps on widgets
/// still used by another active path are left alone when deactivating
/// (`check_and_activate_amp`).
pub async fn activate_path<
    H: Sleep + Barrier + Diag,
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
    const P: usize,
>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    paths: &mut Paths<P>,
    idx: u8,
    enable: bool,
) -> Result<()> {
    let path = *paths.get(idx).ok_or(Invalid::PathIndex(idx))?;
    if path.depth == 0 {
        return Err(Invalid::PathIndex(idx).into());
    }
    if let Some(p) = paths.get_mut(idx) {
        p.active = enable;
    }
    for i in (0..usize::from(path.depth)).rev() {
        let nid = path.path[i];
        if enable && path.multi[i] {
            ctrl.codec_write(
                hal,
                codec.cad,
                nid,
                verb::SET_CONNECT_SEL,
                u16::from(path.idx[i]),
            )
            .await?;
        }
        if has_amp_in(codec, &path, i) {
            let caps = codec.amp_caps(nid, AmpDir::Input);
            let kind = codec.widget_type(nid);
            let (nums, sel) = if kind == Some(WidgetType::Pin) {
                (1usize, 0u8)
            } else {
                (codec.conns(nid).len().max(1), path.idx[i])
            };
            for n in 0..nums {
                let n = n as u8;
                let want = if n == sel { enable } else { false };
                if !want && paths.is_active_nid(nid) && n == sel {
                    // still used by another active path
                    continue;
                }
                if n != sel && !enable {
                    continue;
                }
                set_amp(
                    hal,
                    ctrl,
                    codec,
                    nid,
                    AmpDir::Input,
                    n,
                    caps.activation_value(want),
                )
                .await?;
            }
        }
        if has_amp_out(codec, &path, i) {
            if !enable && paths.is_active_nid(nid) {
                continue;
            }
            let caps = codec.amp_caps(nid, AmpDir::Output);
            set_amp(
                hal,
                ctrl,
                codec,
                nid,
                AmpDir::Output,
                0,
                caps.activation_value(enable),
            )
            .await?;
        }
    }
    Ok(())
}

/// `path_power_update(codec, path, allow_powerdown)`: every widget on the
/// path with power control (not the AFG) goes to D0 if the path is active
/// (or power-down is not allowed), else D3, writing only where
/// `GET_POWER_STATE` disagrees. Returns the last node changed.
pub async fn path_power_update<
    H: Sleep + Barrier + Diag,
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
    const P: usize,
>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    paths: &Paths<P>,
    idx: u8,
    allow_powerdown: bool,
) -> Result<Option<u8>> {
    let path = *paths.get(idx).ok_or(Invalid::PathIndex(idx))?;
    let mut changed = None;
    for &nid in path.nids() {
        if !codec.wcaps(nid).is_set(WidgetCaps::POWER) || Some(nid) == codec.afg {
            continue;
        }
        let state = if !allow_powerdown || paths.is_active_nid(nid) {
            PowerState::D0
        } else {
            PowerState::D3
        };
        let cur = PowerStateStatus(
            ctrl.codec_read(hal, codec.cad, nid, verb::GET_POWER_STATE, 0)
                .await?,
        );
        if cur != PowerStateStatus::settled(state) {
            ctrl.codec_write(hal, codec.cad, nid, verb::SET_POWER_STATE, state as u16)
                .await?;
            changed = Some(nid);
        }
    }
    Ok(changed)
}

/// `snd_hdac_sync_power_state`: poll `GET_POWER_STATE` on `nid` until the
/// actual state is `target` or the codec reports an error (then wait
/// 20 ms), for at most 500 ms. Returns the last status read.
pub async fn sync_power_state<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    cad: u8,
    nid: u8,
    target: PowerState,
) -> Result<PowerStateStatus> {
    let t = *ctrl.timeouts();
    // Each look is a verb round trip, so this cannot be a `hw::wait`
    // probe; the bound is measured the same way.
    let deadline = t.power_state.deadline(hal.now());
    loop {
        let st = PowerStateStatus(
            ctrl.codec_read(hal, cad, nid, verb::GET_POWER_STATE, 0)
                .await?,
        );
        if st.is_set(PowerStateStatus::ERROR) {
            hal.sleep(t.power_state_error_delay).await;
            return Ok(st);
        }
        if st.actual() == target {
            return Ok(st);
        }
        if hal.now() >= deadline {
            return Err(Error::Timeout {
                waiting_for: Wait::PowerState { cad, nid },
                timeout: hw::Timeout {
                    after: t.power_state.limit,
                    last: Some(u64::from(st.0)),
                },
            });
        }
        hal.sleep(t.power_state.poll).await;
    }
}

/// `hda_set_power_state` without a codec-driver override: for D3 wait
/// the de-pop delay (10 ms with EPSS, 100 ms otherwise); then up to ten
/// times: `SET_POWER_STATE` on the function group, on every widget with
/// power control (`snd_hda_codec_set_power_to_all`), and sync, stopping
/// when the codec does not report an error. Returns the final status.
pub async fn set_power_state<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    state: PowerState,
) -> Result<PowerStateStatus> {
    let Some(fg) = codec.fg() else {
        return Err(Fault::BadCodec {
            cad: codec.cad,
            reason: BadCodec::NoFunctionGroup,
        }
        .into());
    };
    let t = *ctrl.timeouts();
    if state == PowerState::D3 {
        // "this delay seems necessary to avoid click noise at power-down"
        let epss = codec.power_caps.is_set(crate::wire::PowerStateCaps::EPSS);
        hal.sleep(if epss { t.depop_epss } else { t.depop }).await;
    }
    let mut st = PowerStateStatus(0);
    for _ in 0..ctrl.config().retries.power_state {
        ctrl.codec_write(hal, codec.cad, fg, verb::SET_POWER_STATE, state as u16)
            .await?;
        for w in codec.widgets() {
            if w.caps.is_set(WidgetCaps::POWER) {
                ctrl.codec_write(hal, codec.cad, w.nid, verb::SET_POWER_STATE, state as u16)
                    .await?;
            }
        }
        st = match sync_power_state(hal, ctrl, codec.cad, fg, state).await {
            Ok(s) => s,
            Err(Error::Timeout { .. }) => PowerStateStatus(
                ctrl.codec_read(hal, codec.cad, fg, verb::GET_POWER_STATE, 0)
                    .await?,
            ),
            Err(e) => return Err(e),
        };
        if !st.is_set(PowerStateStatus::ERROR) {
            break;
        }
    }
    Ok(st)
}

/// `snd_hda_codec_setup_stream(codec, nid, stream_tag, channel_id, format)`
/// in the default order: `SET_CHANNEL_STREAMID` then `SET_STREAM_FORMAT`
/// (`pcm_format_first` reverses them for some codecs).
#[allow(clippy::too_many_arguments)]
pub async fn setup_stream<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    cad: u8,
    nid: u8,
    stream_tag: u8,
    channel: u8,
    format: StreamFormat,
    pcm_format_first: bool,
) -> Result<()> {
    if nid == 0 {
        return Ok(());
    }
    let conv = ConvStream {
        stream: stream_tag,
        channel,
    };
    if pcm_format_first {
        ctrl.codec_write(hal, cad, nid, verb::SET_STREAM_FORMAT, format.0)
            .await?;
    }
    ctrl.codec_write(
        hal,
        cad,
        nid,
        verb::SET_CHANNEL_STREAMID,
        u16::from(conv.payload()),
    )
    .await?;
    if !pcm_format_first {
        ctrl.codec_write(hal, cad, nid, verb::SET_STREAM_FORMAT, format.0)
            .await?;
    }
    Ok(())
}

/// `really_cleanup_stream`: detach the converter (stream 0, format 0).
pub async fn cleanup_stream<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    cad: u8,
    nid: u8,
) -> Result<()> {
    if nid == 0 {
        return Ok(());
    }
    ctrl.codec_write(hal, cad, nid, verb::SET_CHANNEL_STREAMID, 0)
        .await?;
    ctrl.codec_write(hal, cad, nid, verb::SET_STREAM_FORMAT, 0)
        .await
}

/// `snd_hda_jack_pin_sense`: trigger the measurement if the pin needs it
/// (`AC_PINCAP_TRIG_REQ`), then read `GET_PIN_SENSE`.
pub async fn read_pin_sense<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    pin: u8,
) -> Result<PinSense> {
    if codec.pin_caps(pin).is_set(PinCaps::TRIG_REQ) {
        ctrl.codec_write(hal, codec.cad, pin, verb::SET_PIN_SENSE, 0)
            .await?;
    }
    Ok(PinSense(
        ctrl.codec_read(hal, codec.cad, pin, verb::GET_PIN_SENSE, 0)
            .await?,
    ))
}

/// `snd_hda_jack_detect_state` for a pin without a cached jack table: a
/// non-detectable pin counts as present (`detect_pin_state`).
pub async fn jack_present<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    pin: u8,
) -> Result<bool> {
    if !codec.is_jack_detectable(pin) {
        return Ok(true);
    }
    Ok(read_pin_sense(hal, ctrl, codec, pin)
        .await?
        .is_set(PinSense::PRESENCE))
}

/// Which output group a pin control is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OutputGroup {
    /// `cfg.line_out_pins`.
    LineOut,
    /// `cfg.hp_pins`.
    Headphone,
    /// `cfg.speaker_pins`.
    Speaker,
}

/// `parse_output_paths`' "set initial pinctl targets": `PIN_HP` for the
/// primaries when they are headphones (or `prefer_hp_amp`), `PIN_HP` for
/// headphones, `PIN_OUT` otherwise.
#[must_use]
pub const fn output_pin_ctl(
    cfg: &AutoPinConfig,
    group: OutputGroup,
    prefer_hp_amp: bool,
) -> PinCtl {
    match group {
        OutputGroup::LineOut => {
            if prefer_hp_amp || matches!(cfg.line_out_type, OutType::HpOut) {
                PinCtl::HP
            } else {
                PinCtl::OUT
            }
        }
        OutputGroup::Headphone => PinCtl::HP,
        OutputGroup::Speaker => {
            if prefer_hp_amp {
                PinCtl::HP
            } else {
                PinCtl::OUT
            }
        }
    }
}

/// `set_output_and_unmute`: write the pin control, activate the path,
/// turn EAPD on.
pub async fn init_output_path<
    H: Sleep + Barrier + Diag,
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
    const P: usize,
>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    paths: &mut Paths<P>,
    idx: u8,
    pin_ctl: PinCtl,
) -> Result<()> {
    let Some(path) = paths.get(idx).copied() else {
        return Ok(());
    };
    if path.depth == 0 {
        return Ok(());
    }
    let pin = path.to();
    set_pin_ctl(hal, ctrl, codec, pin, pin_ctl).await?;
    activate_path(hal, ctrl, codec, paths, idx, true).await?;
    set_pin_eapd(hal, ctrl, codec, pin, true, false).await?;
    Ok(())
}

/// `init_multi_out` + `init_extra_out`: every output path of `out` with
/// its group's pin control, then D0 for the path widgets (`set_path_power`
/// with the paths active).
pub async fn init_outputs<
    H: Sleep + Barrier + Diag,
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
    const P: usize,
>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    cfg: &AutoPinConfig,
    out: &OutputPaths,
    paths: &mut Paths<P>,
) -> Result<()> {
    let v = output_pin_ctl(cfg, OutputGroup::LineOut, false);
    for &idx in out.out_paths.iter().take(usize::from(cfg.line_outs)) {
        init_output_path(hal, ctrl, codec, paths, idx, v).await?;
    }
    if cfg.line_out_type != OutType::HpOut {
        for &idx in out.hp_paths.iter().take(usize::from(cfg.hp_outs)) {
            init_output_path(hal, ctrl, codec, paths, idx, PinCtl::HP).await?;
        }
    }
    if cfg.line_out_type != OutType::Speaker {
        let v = output_pin_ctl(cfg, OutputGroup::Speaker, false);
        for &idx in out.speaker_paths.iter().take(usize::from(cfg.speaker_outs)) {
            init_output_path(hal, ctrl, codec, paths, idx, v).await?;
        }
    }
    for list in [&out.out_paths, &out.hp_paths, &out.speaker_paths] {
        for &idx in list.iter().take(MAX_OUTS) {
            if idx != 0 {
                path_power_update(hal, ctrl, codec, paths, idx, false).await?;
            }
        }
    }
    Ok(())
}

/// `create_input_ctls`' pin half + `init_input_src` for one input path:
/// `PIN_IN` (with the default VREF for microphones) on the pin, activate
/// the path, D0 for its widgets.
pub async fn init_input_path<
    H: Sleep + Barrier + Diag,
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
    const P: usize,
>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    paths: &mut Paths<P>,
    idx: u8,
    is_mic: bool,
) -> Result<()> {
    let Some(path) = paths.get(idx).copied() else {
        return Ok(());
    };
    if path.depth == 0 {
        return Ok(());
    }
    let pin = path.from();
    let mut val = PinCtl::IN;
    if is_mic {
        val = PinCtl(val.0 | PinCtl::default_vref(codec.pin_caps(pin)));
    }
    set_pin_ctl(hal, ctrl, codec, pin, val).await?;
    activate_path(hal, ctrl, codec, paths, idx, true).await?;
    path_power_update(hal, ctrl, codec, paths, idx, false).await?;
    Ok(())
}

/// Which jacks are plugged (`spec->hp_jack_present`, `line_jack_present`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct JackPresence {
    /// Any headphone jack present.
    pub hp: bool,
    /// Any line-out jack present.
    pub line: bool,
}

/// What `check_auto_mute_availability` decided.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AutomutePolicy {
    /// Headphone jacks are detectable (`spec->detect_hp`).
    pub detect_hp: bool,
    /// Line-out jacks are detectable (`spec->detect_lo`).
    pub detect_lo: bool,
    /// Mute the speakers when headphones or line-out are plugged
    /// (`spec->automute_speaker`).
    pub automute_speaker: bool,
    /// Mute the line-outs when headphones are plugged (`spec->automute_lo`).
    pub automute_lo: bool,
}

impl AutomutePolicy {
    /// `check_auto_mute_availability`: needs two output kinds; headphones
    /// (or line-outs when they are the primaries with speakers present)
    /// must be jack-detectable. Like Linux it copies the primary outputs
    /// into `speaker_pins`/`hp_pins` when they are of that kind, so the
    /// mute decision sees them under both names.
    pub fn from_config<const N: usize>(codec: &Codec<N>, cfg: &mut AutoPinConfig) -> Self {
        let mut p = Self::default();
        let present = u8::from(cfg.hp_pins[0] != 0)
            + u8::from(cfg.line_out_pins[0] != 0)
            + u8::from(cfg.speaker_pins[0] != 0);
        if present < 2 {
            return p;
        }
        if cfg.speaker_pins[0] == 0 && cfg.line_out_type == OutType::Speaker {
            cfg.speaker_pins = cfg.line_out_pins;
            cfg.speaker_outs = cfg.line_outs;
        }
        if cfg.hp_pins[0] == 0 && cfg.line_out_type == OutType::HpOut {
            cfg.hp_pins = cfg.line_out_pins;
            cfg.hp_outs = cfg.line_outs;
        }
        let speakers = cfg.speaker_outs > 0;
        p.detect_hp = cfg
            .headphones()
            .iter()
            .any(|&n| codec.is_jack_detectable(n));
        if cfg.line_out_type == OutType::LineOut && cfg.line_outs > 0 {
            if speakers {
                p.detect_lo = cfg.line_outs().iter().any(|&n| codec.is_jack_detectable(n));
            }
            p.automute_lo = p.detect_hp;
        }
        p.automute_speaker = speakers && (p.detect_hp || p.detect_lo);
        p
    }
}

/// The mute state of each output group (`spec->speaker_muted`,
/// `line_out_muted`, and the headphone mute that follows `master_mute`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OutputMutes {
    /// Headphones muted.
    pub hp: bool,
    /// Speakers muted.
    pub speaker: bool,
    /// Line-outs muted (`None` when they are the same pins as the
    /// headphones or speakers and need no separate handling).
    pub line_out: Option<bool>,
}

/// `snd_hda_gen_update_outputs`' decision: headphones follow the master
/// mute; speakers mute when a headphone or line-out jack is present (if
/// `automute_speaker`) or on master mute; line-outs mute when headphones
/// are present (if `automute_lo`) or on master mute.
#[must_use]
pub const fn automute_decision(
    cfg: &AutoPinConfig,
    policy: AutomutePolicy,
    jacks: JackPresence,
    master_mute: bool,
) -> OutputMutes {
    let speaker = (policy.automute_speaker && (jacks.hp || jacks.line)) || master_mute;
    let line_out =
        if cfg.line_out_pins[0] == cfg.hp_pins[0] || cfg.line_out_pins[0] == cfg.speaker_pins[0] {
            None
        } else {
            Some((policy.automute_lo && jacks.hp) || master_mute)
        };
    OutputMutes {
        hp: master_mute,
        speaker,
        line_out,
    }
}

/// `do_automute` for one pin: write pin control 0 to mute, the group's
/// target to unmute (never touching pins retasked as inputs), and EAPD
/// to match.
pub async fn apply_automute_pin<
    H: Sleep + Barrier + Diag,
    M: Mmio,
    D: DmaBuffer,
    const N: usize,
>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    pin: u8,
    target: PinCtl,
    mute: bool,
) -> Result<()> {
    if pin == 0 || target.is_set(PinCtl::IN_EN) {
        return Ok(());
    }
    let val = if mute { PinCtl(0) } else { target };
    // update_pin_ctl: the raw value, not corrected again (the target already was)
    ctrl.codec_write(
        hal,
        codec.cad,
        pin,
        verb::SET_PIN_WIDGET_CONTROL,
        u16::from(val.0),
    )
    .await?;
    set_pin_eapd(hal, ctrl, codec, pin, !mute, false).await?;
    Ok(())
}

/// `snd_hda_gen_update_outputs`: apply an [`OutputMutes`] decision to the
/// configuration's pins.
pub async fn apply_automute<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer, const N: usize>(
    hal: &H,
    ctrl: &mut Controller<M, D>,
    codec: &Codec<N>,
    cfg: &AutoPinConfig,
    mutes: OutputMutes,
) -> Result<()> {
    let hp_pins: &[u8] = if cfg.line_out_type == OutType::HpOut {
        cfg.line_outs()
    } else {
        cfg.headphones()
    };
    for &pin in hp_pins {
        apply_automute_pin(hal, ctrl, codec, pin, PinCtl::HP, mutes.hp).await?;
    }
    let spk: &[u8] = if cfg.line_out_type == OutType::Speaker {
        cfg.line_outs()
    } else {
        cfg.speakers()
    };
    for &pin in spk {
        apply_automute_pin(hal, ctrl, codec, pin, PinCtl::OUT, mutes.speaker).await?;
    }
    if let Some(lo) = mutes.line_out {
        let v = output_pin_ctl(cfg, OutputGroup::LineOut, false);
        for &pin in cfg.line_outs() {
            apply_automute_pin(hal, ctrl, codec, pin, v, lo).await?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::codec::parser::ParseFlags;
    use crate::wire::{PinCaps, PinConfig};

    fn hp_spk_lo() -> (Codec<16>, AutoPinConfig) {
        let mut c = Codec::<16>::empty(0);
        c.start_nid = 0x14;
        let mut hp = Codec::<16>::make_widget(0x14, WidgetCaps((4 << 20) | (1 << 7) | 1), &[]);
        hp.pin_caps = PinCaps((1 << 4) | (1 << 3) | (1 << 2));
        hp.pin_cfg = PinConfig(0x0221_401f);
        c.push_widget(hp).unwrap();
        let mut spk = Codec::<16>::make_widget(0x15, WidgetCaps((4 << 20) | 1), &[]);
        spk.pin_caps = PinCaps(1 << 4);
        spk.pin_cfg = PinConfig(0x9017_0110);
        c.push_widget(spk).unwrap();
        let mut lo = Codec::<16>::make_widget(0x16, WidgetCaps((4 << 20) | (1 << 7) | 1), &[]);
        lo.pin_caps = PinCaps((1 << 4) | (1 << 2));
        lo.pin_cfg = PinConfig(0x0101_1010);
        c.push_widget(lo).unwrap();
        let cfg = AutoPinConfig::parse(&c, &[], ParseFlags::default());
        (c, cfg)
    }

    #[test]
    fn automute_policy_and_decision() {
        let (c, mut cfg) = hp_spk_lo();
        assert_eq!(cfg.line_out_type, OutType::LineOut);
        let p = AutomutePolicy::from_config(&c, &mut cfg);
        assert!(p.detect_hp && p.detect_lo && p.automute_speaker && p.automute_lo);
        let m = automute_decision(
            &cfg,
            p,
            JackPresence {
                hp: true,
                line: false,
            },
            false,
        );
        assert_eq!(
            m,
            OutputMutes {
                hp: false,
                speaker: true,
                line_out: Some(true)
            }
        );
        let m = automute_decision(
            &cfg,
            p,
            JackPresence {
                hp: false,
                line: true,
            },
            false,
        );
        assert_eq!(
            m,
            OutputMutes {
                hp: false,
                speaker: true,
                line_out: Some(false)
            }
        );
        let m = automute_decision(&cfg, p, JackPresence::default(), false);
        assert_eq!(
            m,
            OutputMutes {
                hp: false,
                speaker: false,
                line_out: Some(false)
            }
        );
        let m = automute_decision(&cfg, p, JackPresence::default(), true);
        assert_eq!(
            m,
            OutputMutes {
                hp: true,
                speaker: true,
                line_out: Some(true)
            }
        );
        // Speaker-only + HP, HP primary: no separate line-out handling.
        let mut c2 = Codec::<16>::empty(0);
        c2.start_nid = 0x14;
        let mut hp = Codec::<16>::make_widget(0x14, WidgetCaps((4 << 20) | (1 << 7) | 1), &[]);
        hp.pin_caps = PinCaps((1 << 4) | (1 << 3) | (1 << 2));
        hp.pin_cfg = PinConfig(0x0221_401f);
        c2.push_widget(hp).unwrap();
        let mut spk = Codec::<16>::make_widget(0x15, WidgetCaps((4 << 20) | 1), &[]);
        spk.pin_caps = PinCaps(1 << 4);
        spk.pin_cfg = PinConfig(0x9017_0110);
        c2.push_widget(spk).unwrap();
        let mut cfg2 = AutoPinConfig::parse(&c2, &[], ParseFlags::default());
        cfg2.prefer_hp_primary();
        let p2 = AutomutePolicy::from_config(&c2, &mut cfg2);
        assert_eq!(
            cfg2.hp_pins[0], 0x14,
            "primary HP copied into hp_pins as Linux does"
        );
        assert!(p2.detect_hp && p2.automute_speaker && !p2.automute_lo);
        let m = automute_decision(
            &cfg2,
            p2,
            JackPresence {
                hp: true,
                line: false,
            },
            false,
        );
        assert_eq!(
            m,
            OutputMutes {
                hp: false,
                speaker: true,
                line_out: None
            }
        );
        // One output kind: nothing to automute.
        let mut c3 = Codec::<16>::empty(0);
        c3.start_nid = 0x14;
        c3.push_widget(spk).unwrap();
        let mut cfg3 = AutoPinConfig::parse(&c3, &[], ParseFlags::default());
        assert_eq!(
            AutomutePolicy::from_config(&c3, &mut cfg3),
            AutomutePolicy::default()
        );
        assert_eq!(
            output_pin_ctl(&cfg2, OutputGroup::LineOut, false),
            PinCtl::HP
        );
        assert_eq!(
            output_pin_ctl(&cfg, OutputGroup::LineOut, false),
            PinCtl::OUT
        );
        assert_eq!(output_pin_ctl(&cfg, OutputGroup::Speaker, true), PinCtl::HP);
        assert_eq!(
            output_pin_ctl(&cfg, OutputGroup::Headphone, false),
            PinCtl::HP
        );
    }
}
