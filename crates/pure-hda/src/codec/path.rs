//! Signal paths through the widget tree (`sound/hda/codecs/generic.c`:
//! `struct nid_path`, `__parse_nid_path`, `snd_hda_parse_nid_path`,
//! `snd_hda_add_new_path`, `is_reachable_path`, `look_for_dac`,
//! `try_assign_dacs`, `fill_adc_nids`, `parse_capture_source`).
//!
//! Pure over a [`Codec`] and a caller-sized [`Paths`] store. The scope is
//! the generic parser's core: a DAC → (mixer/selector)* → pin path per
//! output (line-out, headphone, speaker) with Linux's DAC sharing
//! fallbacks, and a pin → (mixer/selector)* → ADC path per input. The
//! badness search over hardwired/multi-io/swapped configurations, multi-io,
//! the analog loopback mixer and independent HP are not ported.

use super::Codec;
use super::parser::{AutoPinConfig, MAX_INS, MAX_OUTS, OutType};
use crate::error::{Result, Unsupported};
use crate::wire::{WidgetCaps, WidgetType};

/// Widgets a path can span (`MAX_NID_PATH_DEPTH`).
pub const MAX_PATH_DEPTH: usize = 10;
/// ADCs tracked (`spec->adc_nids[AUTO_CFG_MAX_INS]`, bounded here).
pub const MAX_ADCS: usize = 8;

/// `struct nid_path`: `path[0]` is the source (DAC or input pin),
/// `path[depth - 1]` the sink (pin or ADC); `idx[i]` is the connection
/// index to select at `path[i]`; `multi[i]` says `path[i]` has more than
/// one input and is not a mixer, so the select must be written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NidPath {
    /// Widgets in the path.
    pub depth: u8,
    /// The widgets, source first.
    pub path: [u8; MAX_PATH_DEPTH],
    /// Connection index to select at each widget.
    pub idx: [u8; MAX_PATH_DEPTH],
    /// Whether a connection select must be written at each widget.
    pub multi: [bool; MAX_PATH_DEPTH],
    /// Activated by the driver.
    pub active: bool,
    /// The pin is enabled (jack plugged or fixed).
    pub pin_enabled: bool,
    /// A stream is running through it.
    pub stream_enabled: bool,
}

impl NidPath {
    /// An empty path.
    pub const EMPTY: Self = Self {
        depth: 0,
        path: [0; MAX_PATH_DEPTH],
        idx: [0; MAX_PATH_DEPTH],
        multi: [false; MAX_PATH_DEPTH],
        active: false,
        pin_enabled: false,
        stream_enabled: false,
    };
    /// The widgets.
    #[inline]
    #[must_use]
    pub fn nids(&self) -> &[u8] {
        &self.path[..usize::from(self.depth)]
    }
    /// The source (DAC or input pin), 0 if empty.
    #[inline]
    #[must_use]
    pub const fn from(&self) -> u8 {
        if self.depth == 0 { 0 } else { self.path[0] }
    }
    /// The sink (pin or ADC), 0 if empty.
    #[inline]
    #[must_use]
    pub const fn to(&self) -> u8 {
        if self.depth == 0 {
            0
        } else {
            self.path[self.depth as usize - 1]
        }
    }
    /// Does the path contain `nid` (`is_nid_contained`)?
    #[inline]
    #[must_use]
    pub fn contains(&self, nid: u8) -> bool {
        self.nids().contains(&nid)
    }
}

/// The path store (`spec->paths`). Indices are 1-based as in Linux
/// (`snd_hda_get_path_idx`: "zero is handled as an invalid path").
#[derive(Debug, Clone, Copy)]
pub struct Paths<const P: usize> {
    paths: [NidPath; P],
    len: usize,
}

impl<const P: usize> Default for Paths<P> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const P: usize> Paths<P> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            paths: [NidPath::EMPTY; P],
            len: 0,
        }
    }
    /// Number of paths.
    #[inline]
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }
    /// No paths?
    #[inline]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }
    /// Every path, in index order (index `i + 1`).
    #[inline]
    pub fn iter(&self) -> core::slice::Iter<'_, NidPath> {
        self.paths[..self.len].iter()
    }
    /// `snd_hda_get_path_from_idx`.
    #[inline]
    #[must_use]
    pub fn get(&self, idx: u8) -> Option<&NidPath> {
        if idx == 0 || usize::from(idx) > self.len {
            return None;
        }
        Some(&self.paths[usize::from(idx) - 1])
    }
    /// Mutable `get`.
    #[inline]
    pub fn get_mut(&mut self, idx: u8) -> Option<&mut NidPath> {
        if idx == 0 || usize::from(idx) > self.len {
            return None;
        }
        Some(&mut self.paths[usize::from(idx) - 1])
    }
    /// Add a path; its 1-based index, or `None` when full.
    pub fn add(&mut self, p: NidPath) -> Option<u8> {
        if self.len >= P || self.len >= 254 {
            return None;
        }
        self.paths[self.len] = p;
        self.len += 1;
        Some(self.len as u8)
    }
    /// `invalidate_nid_path`: clear a path so it is not picked up later.
    pub fn invalidate(&mut self, idx: u8) {
        if let Some(p) = self.get_mut(idx) {
            *p = NidPath::EMPTY;
        }
    }
    /// `is_dac_already_used`: does any path start at `nid`?
    #[must_use]
    pub fn is_dac_used(&self, nid: u8) -> bool {
        self.iter().any(|p| p.depth > 0 && p.path[0] == nid)
    }
    /// `get_nid_path(codec, from, to, anchor)`: an existing path between
    /// the two (0 = any end), through `anchor` if positive, avoiding
    /// `-anchor` if negative.
    #[must_use]
    pub fn find(&self, from: u8, to: u8, anchor: i16) -> Option<u8> {
        for (i, p) in self.iter().enumerate() {
            if p.depth == 0 {
                continue;
            }
            if (from == 0 || p.from() == from) && (to == 0 || p.to() == to) {
                let ok = match anchor.cmp(&0) {
                    core::cmp::Ordering::Equal => true,
                    core::cmp::Ordering::Greater => p.contains(anchor.unsigned_abs() as u8),
                    core::cmp::Ordering::Less => !p.contains(anchor.unsigned_abs() as u8),
                };
                if ok {
                    return Some(i as u8 + 1);
                }
            }
        }
        None
    }
    /// `is_active_nid(codec, nid, dir, idx)` for "any": is `nid` on an
    /// active path (the AFG counts as always active)?
    #[must_use]
    pub fn is_active_nid(&self, nid: u8) -> bool {
        self.iter().any(|p| p.active && p.contains(nid))
    }
}

impl<'a, const P: usize> IntoIterator for &'a Paths<P> {
    type Item = &'a NidPath;
    type IntoIter = core::slice::Iter<'a, NidPath>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

/// `is_reachable_path(codec, from, to)`: can `from` reach `to` through
/// intermediate widgets?
#[must_use]
pub fn is_reachable_path<const N: usize>(codec: &Codec<N>, from: u8, to: u8) -> bool {
    if from == 0 || to == 0 {
        return false;
    }
    codec.conn_index(to, from, true).is_some()
}

/// `__parse_nid_path`, called recursively: extend `path` from `to`
/// backwards towards `from` (0 = any unused DAC).
fn parse_nid_path_inner<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &Paths<P>,
    from: u8,
    to: u8,
    mut anchor: i16,
    path: &mut NidPath,
    depth: usize,
) -> bool {
    if i16::from(to) == anchor {
        anchor = 0; // anchor passed
    } else if anchor < 0 && i16::from(to) == -anchor {
        return false; // hit the exclusive nid
    }
    let conns = codec.conns(to);
    let mut found: Option<usize> = None;
    for (i, c) in conns.iter().enumerate() {
        if *c != from {
            // "special case: when from_nid is 0, try to find an empty DAC"
            if from != 0
                || codec.widget_type(*c) != Some(WidgetType::AudioOut)
                || paths.is_dac_used(*c)
            {
                continue;
            }
        }
        // "anchor is not requested or already passed?"
        if anchor <= 0 {
            found = Some(i);
            break;
        }
    }
    if found.is_none() {
        if depth >= MAX_PATH_DEPTH {
            return false;
        }
        for (i, c) in conns.iter().enumerate() {
            match codec.widget_type(*c) {
                Some(WidgetType::AudioOut | WidgetType::AudioIn | WidgetType::Pin) | None => {
                    continue;
                }
                _ => {}
            }
            if parse_nid_path_inner(codec, paths, from, *c, anchor, path, depth + 1) {
                found = Some(i);
                break;
            }
        }
    }
    let Some(i) = found else {
        return false;
    };
    let d = usize::from(path.depth);
    if d + 1 >= MAX_PATH_DEPTH {
        return false;
    }
    path.path[d] = conns[i];
    path.idx[d + 1] = i as u8;
    if conns.len() > 1 && codec.widget_type(to) != Some(WidgetType::Mixer) {
        path.multi[d + 1] = true;
    }
    path.depth += 1;
    true
}

/// `snd_hda_parse_nid_path(codec, from, to, anchor, path)`: find a path
/// from `from` (0 = any unused DAC) to `to`; `anchor > 0` must be passed,
/// `anchor < 0` must be avoided.
pub fn parse_nid_path<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &Paths<P>,
    from: u8,
    to: u8,
    anchor: i16,
) -> Option<NidPath> {
    let mut path = NidPath::EMPTY;
    if parse_nid_path_inner(codec, paths, from, to, anchor, &mut path, 1) {
        let d = usize::from(path.depth);
        if d >= MAX_PATH_DEPTH {
            return None;
        }
        path.path[d] = to;
        path.depth += 1;
        Some(path)
    } else {
        None
    }
}

/// `snd_hda_add_new_path`: the index of the path from `from` to `to`
/// (existing or newly parsed), `None` if unreachable or the store is full.
pub fn add_new_path<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &mut Paths<P>,
    from: u8,
    to: u8,
    anchor: i16,
) -> Option<u8> {
    if from != 0 && to != 0 && !is_reachable_path(codec, from, to) {
        return None;
    }
    if let Some(i) = paths.find(from, to, anchor) {
        return Some(i);
    }
    let p = parse_nid_path(codec, paths, from, to, anchor)?;
    paths.add(p)
}

/// `fill_all_dac_nids`: every audio output converter, in node order.
pub fn all_dacs<const N: usize>(codec: &Codec<N>, out: &mut [u8]) -> usize {
    let mut n = 0;
    for w in codec.widgets() {
        if w.is(WidgetType::AudioOut) {
            if n >= out.len() {
                break;
            }
            out[n] = w.nid;
            n += 1;
        }
    }
    n
}

/// `look_for_dac(codec, pin, is_digital)`: an unused DAC of the right kind
/// that can reach `pin`.
#[must_use]
pub fn look_for_dac<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &Paths<P>,
    dacs: &[u8],
    pin: u8,
    digital: bool,
) -> Option<u8> {
    dacs.iter().copied().find(|&nid| {
        nid != 0
            && !paths.is_dac_used(nid)
            && codec.wcaps(nid).is_set(WidgetCaps::DIGITAL) == digital
            && is_reachable_path(codec, nid, pin)
    })
}

/// `get_dac_if_single`: the one unused DAC that can reach `pin`, if exactly one.
#[must_use]
pub fn dac_if_single<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &Paths<P>,
    dacs: &[u8],
    pin: u8,
) -> Option<u8> {
    let mut found = None;
    for &nid in dacs {
        if nid == 0 || paths.is_dac_used(nid) {
            continue;
        }
        if is_reachable_path(codec, nid, pin) {
            if found.is_some() {
                return None;
            }
            found = Some(nid);
        }
    }
    found
}

/// The parsed output configuration (`spec->out_paths`, `hp_paths`,
/// `speaker_paths` and the DAC arrays), path indices into the [`Paths`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OutputPaths {
    /// Paths for `cfg.line_out_pins` (0 = none).
    pub out_paths: [u8; MAX_OUTS],
    /// Paths for `cfg.hp_pins`.
    pub hp_paths: [u8; MAX_OUTS],
    /// Paths for `cfg.speaker_pins`.
    pub speaker_paths: [u8; MAX_OUTS],
    /// DACs of the primary outputs (`spec->private_dac_nids`).
    pub dacs: [u8; MAX_OUTS],
    /// DACs of the headphones (`multiout.hp_out_nid`).
    pub hp_dacs: [u8; MAX_OUTS],
    /// DACs of the speakers (`multiout.extra_out_nid`).
    pub speaker_dacs: [u8; MAX_OUTS],
    /// Primary outputs that got a DAC (`multiout.num_dacs`).
    pub num_dacs: u8,
}

/// `map_singles`: assign pins that can only be fed by one unused DAC.
fn map_singles<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &mut Paths<P>,
    all: &[u8],
    pins: &[u8],
    dacs: &mut [u8; MAX_OUTS],
    path_idx: &mut [u8; MAX_OUTS],
    mixer: Option<u8>,
) -> bool {
    let mut found = false;
    for (i, &pin) in pins.iter().enumerate() {
        if dacs[i] != 0 {
            continue;
        }
        let Some(dac) = dac_if_single(codec, paths, all, pin) else {
            continue;
        };
        let anchor = mixer.map_or(0, |m| -i16::from(m));
        let mut p = add_new_path(codec, paths, dac, pin, anchor);
        if p.is_none() && mixer.is_some() {
            p = add_new_path(codec, paths, dac, pin, 0);
        }
        if let Some(idx) = p {
            dacs[i] = dac;
            found = true;
            if let Some(path) = paths.get_mut(idx) {
                path.active = true;
            }
            path_idx[i] = idx;
        }
    }
    found
}

/// `try_assign_dacs` without the badness accounting: for each pin, an
/// unused reachable DAC; failing that the DAC of the first primary output
/// if it can reach the pin (shared); then a path, trying first to avoid
/// the mixer and then through it.
#[allow(clippy::too_many_arguments)]
fn try_assign_dacs<const N: usize, const P: usize>(
    codec: &Codec<N>,
    paths: &mut Paths<P>,
    all: &[u8],
    pins: &[u8],
    dacs: &mut [u8; MAX_OUTS],
    path_idx: &mut [u8; MAX_OUTS],
    primary_dacs: [u8; MAX_OUTS],
    mixer: Option<u8>,
) {
    for (i, &pin) in pins.iter().enumerate() {
        if path_idx[i] != 0 && paths.get(path_idx[i]).is_some_and(|p| p.depth > 0) {
            continue;
        }
        if dacs[i] == 0 {
            dacs[i] = look_for_dac(codec, paths, all, pin, false).unwrap_or(0);
        }
        if dacs[i] == 0 && i == 0 {
            // "try to steal the DAC of surrounds for the front"
            for j in 1..pins.len() {
                if is_reachable_path(codec, dacs[j], pin) {
                    dacs[0] = dacs[j];
                    dacs[j] = 0;
                    paths.invalidate(path_idx[j]);
                    path_idx[j] = 0;
                    break;
                }
            }
        }
        let mut dac = dacs[i];
        if dac == 0 {
            // shared with the primary output of the same index, or the first
            let try_dac = |d: u8| {
                if is_reachable_path(codec, d, pin) {
                    d
                } else {
                    0
                }
            };
            if pins.len() > 2 {
                dac = try_dac(primary_dacs[i]);
            }
            if dac == 0 {
                dac = try_dac(dacs[0]);
            }
            if dac == 0 {
                dac = try_dac(primary_dacs[i]);
            }
            if dac == 0 && is_reachable_path(codec, primary_dacs[0], pin) {
                dac = primary_dacs[0];
            }
        }
        if dac == 0 {
            continue;
        }
        let anchor = mixer.map_or(0, |m| -i16::from(m));
        let mut p = add_new_path(codec, paths, dac, pin, anchor);
        if p.is_none() && i == 0 && mixer.is_some() {
            // "try with aamix"
            p = add_new_path(codec, paths, dac, pin, 0);
        }
        match p {
            None => dacs[i] = 0,
            Some(idx) => {
                if let Some(path) = paths.get_mut(idx) {
                    path.active = true;
                }
                path_idx[i] = idx;
            }
        }
    }
}

/// The output half of `fill_and_eval_dacs` for one configuration:
/// hardwired single-DAC pins first, then the primary outputs, then
/// headphones (unless they are the primaries) and speakers (likewise).
/// `mixer` is the codec driver's analog loopback mixer (`spec->mixer_nid`),
/// avoided on the way from DAC to pin when possible.
pub fn parse_output_paths<const N: usize, const P: usize>(
    codec: &Codec<N>,
    cfg: &AutoPinConfig,
    paths: &mut Paths<P>,
    mixer: Option<u8>,
) -> Result<OutputPaths> {
    let mut all = [0u8; 16];
    let n_all = all_dacs(codec, &mut all);
    let all = &all[..n_all];
    let mut out = OutputPaths::default();

    // "fill hard-wired DACs first"
    loop {
        let mut mapped = map_singles(
            codec,
            paths,
            all,
            cfg.line_outs(),
            &mut out.dacs,
            &mut out.out_paths,
            mixer,
        );
        if cfg.line_out_type != OutType::HpOut {
            mapped |= map_singles(
                codec,
                paths,
                all,
                cfg.headphones(),
                &mut out.hp_dacs,
                &mut out.hp_paths,
                mixer,
            );
        }
        if cfg.line_out_type != OutType::Speaker {
            mapped |= map_singles(
                codec,
                paths,
                all,
                cfg.speakers(),
                &mut out.speaker_dacs,
                &mut out.speaker_paths,
                mixer,
            );
        }
        if !mapped {
            break;
        }
    }

    let primary = out.dacs;
    try_assign_dacs(
        codec,
        paths,
        all,
        cfg.line_outs(),
        &mut out.dacs,
        &mut out.out_paths,
        primary,
        mixer,
    );
    let primary = out.dacs;
    if cfg.line_out_type != OutType::HpOut {
        try_assign_dacs(
            codec,
            paths,
            all,
            cfg.headphones(),
            &mut out.hp_dacs,
            &mut out.hp_paths,
            primary,
            mixer,
        );
    }
    if cfg.line_out_type != OutType::Speaker {
        try_assign_dacs(
            codec,
            paths,
            all,
            cfg.speakers(),
            &mut out.speaker_dacs,
            &mut out.speaker_paths,
            primary,
            mixer,
        );
    }

    // "re-count num_dacs and squash invalid entries"
    let mut squashed = [0u8; MAX_OUTS];
    let mut n = 0;
    for &d in out.dacs.iter().take(usize::from(cfg.line_outs)) {
        if d != 0 {
            squashed[n] = d;
            n += 1;
        }
    }
    out.dacs = squashed;
    out.num_dacs = n as u8;
    if out.num_dacs == 0 && cfg.line_outs > 0 {
        return Err(Unsupported::NoOutputPath.into());
    }
    Ok(out)
}

/// The parsed input configuration (`spec->adc_nids`, `spec->input_paths`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputPaths {
    /// ADCs (`fill_adc_nids`: analog audio input converters in node order).
    pub adcs: [u8; MAX_ADCS],
    /// Number of ADCs.
    pub num_adcs: u8,
    /// `paths[input][adc]`: the path from `cfg.inputs[input].pin` to
    /// `adcs[adc]`, 0 if none.
    pub paths: [[u8; MAX_ADCS]; MAX_INS],
    /// Inputs (indices into `cfg.inputs`) that reach at least one ADC
    /// (`spec->input_mux` items, in order).
    pub imux: [u8; MAX_INS],
    /// Number of `imux` items.
    pub num_imux: u8,
}

impl Default for InputPaths {
    fn default() -> Self {
        Self {
            adcs: [0; MAX_ADCS],
            num_adcs: 0,
            paths: [[0; MAX_ADCS]; MAX_INS],
            imux: [0; MAX_INS],
            num_imux: 0,
        }
    }
}

impl InputPaths {
    /// The ADCs.
    #[inline]
    #[must_use]
    pub fn adcs(&self) -> &[u8] {
        &self.adcs[..usize::from(self.num_adcs)]
    }
    /// `get_input_path(adc_idx, imux_idx)`: the path for input `imux`
    /// through ADC `adc`.
    #[inline]
    #[must_use]
    pub fn path(&self, imux: usize, adc: usize) -> Option<u8> {
        let input = usize::from(*self.imux.get(imux)?);
        let p = *self.paths.get(input)?.get(adc)?;
        (p != 0).then_some(p)
    }
}

/// `create_input_ctls`'s path half: `fill_adc_nids`, then for each input
/// pin with input capability a path to every ADC (`parse_capture_source`),
/// avoiding the loopback mixer.
pub fn parse_input_paths<const N: usize, const P: usize>(
    codec: &Codec<N>,
    cfg: &AutoPinConfig,
    paths: &mut Paths<P>,
    mixer: Option<u8>,
) -> Result<InputPaths> {
    let mut inp = InputPaths::default();
    for w in codec.widgets() {
        if !w.is(WidgetType::AudioIn) || w.caps.is_set(WidgetCaps::DIGITAL) {
            continue;
        }
        if usize::from(inp.num_adcs) >= MAX_ADCS {
            break;
        }
        inp.adcs[usize::from(inp.num_adcs)] = w.nid;
        inp.num_adcs += 1;
    }
    let anchor = mixer.map_or(0, |m| -i16::from(m));
    for (i, input) in cfg.inputs().iter().enumerate() {
        let pin = input.pin;
        if !codec.is_input_pin(pin) {
            continue;
        }
        let mut added = false;
        for c in 0..usize::from(inp.num_adcs) {
            let adc = inp.adcs[c];
            if !is_reachable_path(codec, pin, adc) {
                continue;
            }
            let Some(idx) = add_new_path(codec, paths, pin, adc, anchor) else {
                continue;
            };
            inp.paths[i][c] = idx;
            if !added {
                inp.imux[usize::from(inp.num_imux)] = i as u8;
                inp.num_imux += 1;
                added = true;
            }
        }
    }
    if inp.num_imux == 0 && cfg.num_inputs > 0 && inp.num_adcs > 0 {
        return Err(Unsupported::NoInputPath.into());
    }
    Ok(inp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::codec::parser::ParseFlags;
    use crate::codec::testcodec::qemu_duplex;
    use crate::wire::{PinCaps, PinConfig};

    #[test]
    fn qemu_duplex_paths() {
        let c = qemu_duplex();
        let cfg = AutoPinConfig::parse(&c, &[], ParseFlags::default());
        let mut paths = Paths::<8>::new();
        let out = parse_output_paths(&c, &cfg, &mut paths, None).unwrap();
        assert_eq!(out.num_dacs, 1);
        assert_eq!(out.dacs[0], 2);
        let p = paths.get(out.out_paths[0]).unwrap();
        assert_eq!(p.nids(), &[2, 3]);
        assert!(p.active);
        assert!(!p.multi[1], "single connection: no select to write");
        let inp = parse_input_paths(&c, &cfg, &mut paths, None).unwrap();
        assert_eq!(inp.adcs(), &[4]);
        let ip = paths.get(inp.path(0, 0).unwrap()).unwrap();
        assert_eq!(ip.nids(), &[5, 4]);
        assert_eq!(paths.len(), 2);
        assert!(paths.is_dac_used(2));
        assert!(paths.is_active_nid(3));
        assert!(!paths.is_active_nid(5));
        assert_eq!(paths.find(2, 3, 0), Some(1));
        assert_eq!(paths.find(0, 4, 0), Some(2));
        assert_eq!(paths.find(2, 3, 5), None);
        assert_eq!(paths.find(2, 3, -3), None);
    }

    /// DAC 2 -> mixer 3 -> pin 4 (HP) and DAC 2 -> mixer 3 -> pin 5 (speaker);
    /// a second DAC 6 -> selector 7 (conns 2, 6) -> pin 8 (line out).
    fn richer() -> Codec<16> {
        let mut c = Codec::<16>::empty(0);
        c.start_nid = 2;
        c.push_widget(Codec::<16>::make_widget(2, WidgetCaps((1 << 2) | 1), &[]))
            .unwrap();
        c.push_widget(Codec::<16>::make_widget(
            3,
            WidgetCaps((2 << 20) | (1 << 8) | (1 << 1) | 1),
            &[2, 9],
        ))
        .unwrap();
        let mut hp =
            Codec::<16>::make_widget(4, WidgetCaps((4 << 20) | (1 << 8) | (1 << 7) | 1), &[3]);
        hp.pin_caps = PinCaps((1 << 4) | (1 << 3) | (1 << 2));
        hp.pin_cfg = PinConfig(0x0221_401f);
        c.push_widget(hp).unwrap();
        let mut spk = Codec::<16>::make_widget(5, WidgetCaps((4 << 20) | (1 << 8) | 1), &[3]);
        spk.pin_caps = PinCaps(1 << 4);
        spk.pin_cfg = PinConfig(0x9017_0110);
        c.push_widget(spk).unwrap();
        c.push_widget(Codec::<16>::make_widget(6, WidgetCaps((1 << 2) | 1), &[]))
            .unwrap();
        c.push_widget(Codec::<16>::make_widget(
            7,
            WidgetCaps((3 << 20) | (1 << 8) | 1),
            &[2, 6],
        ))
        .unwrap();
        let mut lo = Codec::<16>::make_widget(8, WidgetCaps((4 << 20) | (1 << 8) | 1), &[7]);
        lo.pin_caps = PinCaps(1 << 4);
        lo.pin_cfg = PinConfig(0x0101_1010);
        c.push_widget(lo).unwrap();
        // 9: mic pin, 10: ADC (conns 9, 11), 11: line-in pin
        let mut mic = Codec::<16>::make_widget(9, WidgetCaps((4 << 20) | (1 << 1) | 1), &[]);
        mic.pin_caps = PinCaps((1 << 5) | (0x10 << 8));
        mic.pin_cfg = PinConfig(0x03a1_1c20);
        mic.amp_in = crate::wire::AmpCaps(0x1f1f);
        c.push_widget(mic).unwrap();
        c.push_widget(Codec::<16>::make_widget(
            10,
            WidgetCaps((1 << 20) | (1 << 8) | (1 << 1) | 1),
            &[9, 11],
        ))
        .unwrap();
        let mut li = Codec::<16>::make_widget(11, WidgetCaps((4 << 20) | 1), &[]);
        li.pin_caps = PinCaps(1 << 5);
        li.pin_cfg = PinConfig(0x0181_3030);
        c.push_widget(li).unwrap();
        c
    }

    #[test]
    fn shared_dac_and_selector_paths() {
        let c = richer();
        let mut cfg = AutoPinConfig::parse(&c, &[], ParseFlags::default());
        assert_eq!(cfg.line_outs(), &[8]);
        assert_eq!(cfg.headphones(), &[4]);
        assert_eq!(cfg.speakers(), &[5]);
        cfg.prefer_hp_primary();
        assert_eq!(cfg.line_out_type, OutType::LineOut);
        let mut paths = Paths::<16>::new();
        let out = parse_output_paths(&c, &cfg, &mut paths, Some(3)).unwrap();
        // Line-out 8 is hardwired to DAC 6 (the only DAC reaching it unused
        // after... both 2 and 6 reach 8 through selector 7; HP 4 and speaker
        // 5 can only be fed by DAC 2 -> singles map 2 to HP first).
        assert_eq!(out.hp_dacs[0], 2);
        // Linux shares only with the primary output's DAC (6), which cannot
        // reach pin 5; the speaker stays unassigned (badness `no_dac`).
        assert_eq!(out.speaker_dacs[0], 0);
        assert_eq!(out.speaker_paths[0], 0);
        assert_eq!(out.dacs[0], 6);
        let lo = paths.get(out.out_paths[0]).unwrap();
        assert_eq!(lo.nids(), &[6, 7, 8]);
        assert!(lo.multi[1], "selector with two inputs needs a select");
        assert_eq!(lo.idx[1], 1);
        let hp = paths.get(out.hp_paths[0]).unwrap();
        assert_eq!(hp.nids(), &[2, 3, 4]);
        assert!(!hp.multi[1], "mixers are not selected");
        let inp = parse_input_paths(&c, &cfg, &mut paths, Some(3)).unwrap();
        assert_eq!(inp.adcs(), &[10]);
        assert_eq!(inp.num_imux, 2);
        let mic = paths.get(inp.path(0, 0).unwrap()).unwrap();
        assert_eq!(mic.nids(), &[9, 10]);
        assert_eq!(mic.idx[1], 0);
        let li = paths.get(inp.path(1, 0).unwrap()).unwrap();
        assert_eq!(li.nids(), &[11, 10]);
        assert_eq!(li.idx[1], 1);
        assert!(li.multi[1]);
        // anchor: a path to pin 4 avoiding mixer 3 does not exist.
        let mut p2 = Paths::<4>::new();
        assert_eq!(add_new_path(&c, &mut p2, 2, 4, -3), None);
        assert!(add_new_path(&c, &mut p2, 2, 4, 3).is_some());
        assert!(
            add_new_path(&c, &mut p2, 0, 8, 0).is_some(),
            "any unused DAC"
        );
        assert_eq!(p2.get(2).unwrap().from(), 6, "DAC 2 is used, 6 is free");
        assert!(!is_reachable_path(&c, 0, 4));
        assert_eq!(look_for_dac(&c, &p2, &[2, 6], 8, false), None);
        assert_eq!(dac_if_single(&c, &Paths::<4>::new(), &[2, 6], 4), Some(2));
        assert_eq!(dac_if_single(&c, &Paths::<4>::new(), &[2, 6], 8), None);
    }

    #[test]
    fn store_limits() {
        let mut p = Paths::<2>::new();
        assert_eq!(p.add(NidPath::EMPTY), Some(1));
        assert_eq!(p.add(NidPath::EMPTY), Some(2));
        assert_eq!(p.add(NidPath::EMPTY), None);
        assert!(p.get(0).is_none() && p.get(3).is_none());
        p.invalidate(1);
        assert_eq!(p.get(1).unwrap().depth, 0);
        assert_eq!(p.len(), 2);
    }
}
