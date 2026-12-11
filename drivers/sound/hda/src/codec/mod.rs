//! The codec: its widget tree, read from the parameters, in caller-sized
//! storage (HDA 1.0a §7.3.4; Linux `snd_hdac_device_init`,
//! `setup_fg_nodes`, `snd_hdac_refresh_widgets`, `snd_hdac_get_connections`,
//! `query_amp_caps`, `snd_hda_codec_get_pincfg`, `is_jack_detectable`).
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`parser`] | `snd_hda_parse_pin_defcfg`: pins sorted into line-outs, speakers, headphones, inputs, digital I/O |
//! | [`path`] | `__parse_nid_path`, `snd_hda_add_new_path`, `look_for_dac`, the scoped output and input path assignment |
//! | [`init`] | the verbs that bring a parsed configuration up: connection selects, amps, pin controls, EAPD, power states, converter stream/format, jack sense, auto-mute |
//! | [`fixup`] | the vendor fixup table structure (`struct hda_fixup`, `snd_hda_pick_fixup`) with illustrative Realtek entries |
//!
//! [`Codec<N>`] holds up to `N` widgets inline (`N` is the caller's
//! choice; QEMU's codecs have 4, Realtek's up to ~40) and each widget's
//! connection list up to [`MAX_CONNS`] entries; longer lists are truncated
//! and flagged. Nothing allocates.

pub mod fixup;
pub mod init;
pub mod parser;
pub mod path;

use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep, log};

use crate::ctrl::Controller;
use crate::error::{BadCodec, Fault, Result};
use crate::wire::verb::{NODE_ROOT, param, verb};
use crate::wire::{
    AfgCaps, AmpCaps, ConnListForm, ConnListLen, FunctionGroup, FunctionType, NodeCount, PcmCaps,
    PinCaps, PinConfig, PowerStateCaps, StreamCaps, Verb, WidgetCaps, WidgetType,
};

pub use parser::{AutoPinConfig, InputPin, InputType, OutType, ParseFlags};
pub use path::{InputPaths, MAX_PATH_DEPTH, NidPath, OutputPaths, Paths};

/// Connection list entries kept per widget.
pub const MAX_CONNS: usize = 16;

/// Amplifier direction (`HDA_INPUT` = 0, `HDA_OUTPUT` = 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AmpDir {
    /// Input amplifier(s), one per connection.
    Input = 0,
    /// Output amplifier.
    Output = 1,
}

/// One widget.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Widget {
    /// Node id.
    pub nid: u8,
    /// `AC_PAR_AUDIO_WIDGET_CAP`.
    pub caps: WidgetCaps,
    /// `AC_PAR_PIN_CAP` (pins only; 0 otherwise).
    pub pin_caps: PinCaps,
    /// `GET_CONFIG_DEFAULT` (pins only; 0 otherwise), as possibly overridden by a fixup.
    pub pin_cfg: PinConfig,
    /// Input amp caps, resolved: the widget's own with `AMP_OVRD`, else the function group's.
    pub amp_in: AmpCaps,
    /// Output amp caps, resolved likewise.
    pub amp_out: AmpCaps,
    /// `AC_PAR_PCM`, resolved: the widget's own with `FORMAT_OVRD`, else the function group's.
    pub pcm: PcmCaps,
    /// `AC_PAR_STREAM`, resolved likewise.
    pub stream: StreamCaps,
    conns: [u8; MAX_CONNS],
    n_conns: u8,
    /// The connection list had more than [`MAX_CONNS`] entries.
    pub conns_truncated: bool,
}

impl Widget {
    const EMPTY: Self = Self {
        nid: 0,
        caps: WidgetCaps(0),
        pin_caps: PinCaps(0),
        pin_cfg: PinConfig(0),
        amp_in: AmpCaps(0),
        amp_out: AmpCaps(0),
        pcm: PcmCaps(0),
        stream: StreamCaps(0),
        conns: [0; MAX_CONNS],
        n_conns: 0,
        conns_truncated: false,
    };

    /// The widget type.
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> Option<WidgetType> {
        self.caps.widget_type()
    }
    /// Is this a widget of `t`?
    #[inline]
    #[must_use]
    pub fn is(&self, t: WidgetType) -> bool {
        self.kind() == Some(t)
    }
    /// The connection list.
    #[inline]
    #[must_use]
    pub fn conns(&self) -> &[u8] {
        &self.conns[..usize::from(self.n_conns)]
    }
    /// Amp caps for `dir`.
    #[inline]
    #[must_use]
    pub const fn amp_caps(&self, dir: AmpDir) -> AmpCaps {
        match dir {
            AmpDir::Input => self.amp_in,
            AmpDir::Output => self.amp_out,
        }
    }
    /// Has an amplifier in `dir` (`AC_WCAP_IN_AMP` / `OUT_AMP`)?
    #[inline]
    #[must_use]
    pub fn has_amp(&self, dir: AmpDir) -> bool {
        match dir {
            AmpDir::Input => self.caps.is_set(WidgetCaps::IN_AMP),
            AmpDir::Output => self.caps.is_set(WidgetCaps::OUT_AMP),
        }
    }
}

/// `hda_vendor_ids[]`.
pub const VENDOR_NAMES: &[(u16, &str)] = &[
    (0x0014, "Loongson"),
    (0x1002, "ATI"),
    (0x1013, "Cirrus Logic"),
    (0x1057, "Motorola"),
    (0x1095, "Silicon Image"),
    (0x10de, "Nvidia"),
    (0x10ec, "Realtek"),
    (0x1102, "Creative"),
    (0x1106, "VIA"),
    (0x111d, "IDT"),
    (0x11c1, "LSI"),
    (0x11d4, "Analog Devices"),
    (0x13f6, "C-Media"),
    (0x14f1, "Conexant"),
    (0x17e8, "Chrontel"),
    (0x1854, "LG"),
    (0x19e5, "Huawei"),
    (0x1aec, "Wolfson Microelectronics"),
    (0x1af4, "QEMU"),
    (0x1fa8, "Senarytech"),
    (0x434d, "C-Media"),
    (0x4c54, "Lisuan"),
    (0x8086, "Intel"),
    (0x8384, "SigmaTel"),
];

/// `get_codec_vendor_name`: the vendor's name for the high half of a vendor id.
#[must_use]
pub fn vendor_name(vendor_id: u32) -> Option<&'static str> {
    let v = (vendor_id >> 16) as u16;
    VENDOR_NAMES
        .iter()
        .find(|(id, _)| *id == v)
        .map(|(_, n)| *n)
}

/// A codec's identity and widget tree.
#[derive(Debug, Clone, Copy)]
pub struct Codec<const N: usize> {
    /// Codec address.
    pub cad: u8,
    /// `AC_PAR_VENDOR_ID` of the root node.
    pub vendor_id: u32,
    /// `AC_PAR_SUBSYSTEM_ID` (re-read with `GET_SUBSYSTEM_ID` on the function group when zero).
    pub subsystem_id: u32,
    /// `AC_PAR_REV_ID`.
    pub revision_id: u32,
    /// The audio function group node, if any.
    pub afg: Option<u8>,
    /// The modem function group node, if any.
    pub mfg: Option<u8>,
    /// The AFG is unsolicited-response capable.
    pub afg_unsol: bool,
    /// `AC_PAR_AUDIO_FG_CAP` of the AFG.
    pub afg_caps: AfgCaps,
    /// `AC_PAR_PCM` of the function group.
    pub fg_pcm: PcmCaps,
    /// `AC_PAR_STREAM` of the function group.
    pub fg_stream: StreamCaps,
    /// `AC_PAR_AMP_IN_CAP` of the function group.
    pub fg_amp_in: AmpCaps,
    /// `AC_PAR_AMP_OUT_CAP` of the function group.
    pub fg_amp_out: AmpCaps,
    /// `AC_PAR_POWER_STATE` of the function group (`codec->power_caps`).
    pub power_caps: PowerStateCaps,
    /// First widget node id (`codec->start_nid`).
    pub start_nid: u8,
    /// Widgets reported by the function group (`codec->num_nodes`).
    pub num_nodes: u16,
    /// Jack polling is in use (`codec->jackpoll_interval`), which makes
    /// pins without `UNSOL_CAP` detectable.
    pub jack_polling: bool,
    widgets: [Widget; N],
    len: usize,
}

impl<const N: usize> Codec<N> {
    /// An empty codec at `cad`.
    #[must_use]
    pub const fn empty(cad: u8) -> Self {
        Self {
            cad,
            vendor_id: 0,
            subsystem_id: 0,
            revision_id: 0,
            afg: None,
            mfg: None,
            afg_unsol: false,
            afg_caps: AfgCaps(0),
            fg_pcm: PcmCaps(0),
            fg_stream: StreamCaps(0),
            fg_amp_in: AmpCaps(0),
            fg_amp_out: AmpCaps(0),
            power_caps: PowerStateCaps(0),
            start_nid: 0,
            num_nodes: 0,
            jack_polling: false,
            widgets: [Widget::EMPTY; N],
            len: 0,
        }
    }

    /// The function group Linux works with (`codec->afg ? afg : mfg`).
    #[inline]
    #[must_use]
    pub const fn fg(&self) -> Option<u8> {
        match self.afg {
            Some(n) => Some(n),
            None => self.mfg,
        }
    }
    /// The widgets, in node order.
    #[inline]
    #[must_use]
    pub fn widgets(&self) -> &[Widget] {
        &self.widgets[..self.len]
    }
    /// Widget `nid`, if the codec has it.
    #[inline]
    #[must_use]
    pub fn widget(&self, nid: u8) -> Option<&Widget> {
        if nid < self.start_nid {
            return None;
        }
        let i = usize::from(nid - self.start_nid);
        (i < self.len).then(|| &self.widgets[i])
    }
    /// Widget `nid`, mutably (fixups).
    #[inline]
    pub fn widget_mut(&mut self, nid: u8) -> Option<&mut Widget> {
        if nid < self.start_nid {
            return None;
        }
        let i = usize::from(nid - self.start_nid);
        (i < self.len).then(|| &mut self.widgets[i])
    }
    /// `get_wcaps`: zero for an unknown node.
    #[inline]
    #[must_use]
    pub fn wcaps(&self, nid: u8) -> WidgetCaps {
        self.widget(nid).map_or(WidgetCaps(0), |w| w.caps)
    }
    /// `get_wcaps_type`.
    #[inline]
    #[must_use]
    pub fn widget_type(&self, nid: u8) -> Option<WidgetType> {
        self.widget(nid).and_then(Widget::kind)
    }
    /// `snd_hda_get_conn_list`: the connection list of `nid`.
    #[inline]
    #[must_use]
    pub fn conns(&self, nid: u8) -> &[u8] {
        self.widget(nid).map_or(&[], Widget::conns)
    }
    /// `query_amp_caps(codec, nid, dir)`: the AFG's caps for the AFG node
    /// itself, the resolved caps for a widget.
    #[must_use]
    pub fn amp_caps(&self, nid: u8, dir: AmpDir) -> AmpCaps {
        if Some(nid) == self.afg {
            return match dir {
                AmpDir::Input => self.fg_amp_in,
                AmpDir::Output => self.fg_amp_out,
            };
        }
        self.widget(nid).map_or(AmpCaps(0), |w| w.amp_caps(dir))
    }
    /// `snd_hda_query_pin_caps`.
    #[inline]
    #[must_use]
    pub fn pin_caps(&self, nid: u8) -> PinCaps {
        self.widget(nid).map_or(PinCaps(0), |w| w.pin_caps)
    }
    /// `snd_hda_codec_get_pincfg`.
    #[inline]
    #[must_use]
    pub fn pin_cfg(&self, nid: u8) -> PinConfig {
        self.widget(nid).map_or(PinConfig(0), |w| w.pin_cfg)
    }
    /// `snd_hda_codec_set_pincfg`: override a pin's default configuration
    /// (what a `HDA_FIXUP_PINS` fixup does). `false` if `nid` is not a pin.
    pub fn set_pin_cfg(&mut self, nid: u8, cfg: PinConfig) -> bool {
        match self.widget_mut(nid) {
            Some(w) if w.is(WidgetType::Pin) => {
                w.pin_cfg = cfg;
                true
            }
            _ => false,
        }
    }
    /// `snd_hda_get_conn_index(codec, mux, nid, recursive)`: the index of
    /// `nid` in `mux`'s connection list, searching through intermediate
    /// widgets (not pins or converters) up to ten deep when `recursive`.
    #[must_use]
    pub fn conn_index(&self, mux: u8, nid: u8, recursive: bool) -> Option<u8> {
        self.conn_index_depth(mux, nid, u8::from(recursive))
    }
    fn conn_index_depth(&self, mux: u8, nid: u8, depth: u8) -> Option<u8> {
        let conns = self.conns(mux);
        if let Some(i) = conns.iter().position(|c| *c == nid) {
            return Some(i as u8);
        }
        if depth == 0 || depth > 10 {
            return None;
        }
        for (i, c) in conns.iter().enumerate() {
            match self.widget_type(*c) {
                Some(WidgetType::Pin | WidgetType::AudioOut) | None => continue,
                _ => {}
            }
            if self.conn_index_depth(*c, nid, depth + 1).is_some() {
                return Some(i as u8);
            }
        }
        None
    }
    /// `is_jack_detectable`: presence detect capable, not overridden by the
    /// BIOS, and either unsolicited-capable or polled.
    #[must_use]
    pub fn is_jack_detectable(&self, nid: u8) -> bool {
        let Some(w) = self.widget(nid) else {
            return false;
        };
        w.pin_caps.is_set(PinCaps::PRES_DETECT)
            && !w.pin_cfg.no_presence()
            && (w.caps.is_set(WidgetCaps::UNSOL_CAP) || self.jack_polling)
    }
    /// `is_input_pin`.
    #[must_use]
    pub fn is_input_pin(&self, nid: u8) -> bool {
        self.pin_caps(nid).is_set(PinCaps::IN)
    }
    /// The vendor name (`codec->core.vendor_name`), if Linux knows it.
    #[must_use]
    pub fn vendor_name(&self) -> Option<&'static str> {
        vendor_name(self.vendor_id)
    }

    /// Add a widget during a probe or when building a codec by hand (tests,
    /// fixtures). Widgets must be added in node order starting at
    /// `start_nid`.
    pub fn push_widget(&mut self, w: Widget) -> Result<()> {
        if self.len >= N {
            return Err(Fault::BadCodec {
                cad: self.cad,
                reason: BadCodec::TooManyWidgets {
                    count: self.num_nodes,
                    capacity: N,
                },
            }
            .into());
        }
        self.widgets[self.len] = w;
        self.len += 1;
        Ok(())
    }

    /// Resolve a widget's inherited parameters from the function group's
    /// (`query_amp_caps`, `query_pcm_param`, `query_stream_param`).
    #[must_use]
    pub fn resolve_widget(&self, mut w: Widget) -> Widget {
        if !w.caps.is_set(WidgetCaps::AMP_OVRD) {
            w.amp_in = if w.caps.is_set(WidgetCaps::IN_AMP) {
                self.fg_amp_in
            } else {
                AmpCaps(0)
            };
            w.amp_out = if w.caps.is_set(WidgetCaps::OUT_AMP) {
                self.fg_amp_out
            } else {
                AmpCaps(0)
            };
        }
        if !w.caps.is_set(WidgetCaps::FORMAT_OVRD) || w.pcm.0 == 0 || w.pcm.0 == u32::MAX {
            w.pcm = self.fg_pcm;
        }
        if w.stream.0 == 0 || w.stream.0 == u32::MAX {
            w.stream = self.fg_stream;
        }
        w
    }

    /// Build a widget with an explicit connection list (truncated to
    /// [`MAX_CONNS`]).
    #[must_use]
    pub fn make_widget(nid: u8, caps: WidgetCaps, conns: &[u8]) -> Widget {
        let mut w = Widget {
            nid,
            caps,
            ..Widget::EMPTY
        };
        for c in conns.iter().take(MAX_CONNS) {
            w.conns[usize::from(w.n_conns)] = *c;
            w.n_conns += 1;
        }
        w.conns_truncated = conns.len() > MAX_CONNS;
        w
    }

    /// Enumerate codec `cad` through `ctrl` (`snd_hdac_device_init` +
    /// `snd_hdac_refresh_widgets` + per-widget parameter and connection
    /// reads). Every parameter read is a verb round trip.
    pub async fn identify<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer>(
        hal: &H,
        ctrl: &mut Controller<M, D>,
        cad: u8,
    ) -> Result<Self> {
        let mut c = Self::empty(cad);
        c.vendor_id = ctrl
            .read_parm(hal, cad, NODE_ROOT, param::VENDOR_ID)
            .await?;
        if c.vendor_id == u32::MAX {
            // "read again, hopefully the access method was corrected in the last read..."
            c.vendor_id = ctrl
                .read_parm(hal, cad, NODE_ROOT, param::VENDOR_ID)
                .await?;
        }
        if c.vendor_id == u32::MAX {
            return Err(Fault::BadCodec {
                cad,
                reason: BadCodec::NoAnswer,
            }
            .into());
        }
        c.subsystem_id = ctrl
            .read_parm(hal, cad, NODE_ROOT, param::SUBSYSTEM_ID)
            .await?;
        c.revision_id = ctrl.read_parm(hal, cad, NODE_ROOT, param::REV_ID).await?;

        // setup_fg_nodes
        let root = NodeCount(
            ctrl.read_parm(hal, cad, NODE_ROOT, param::NODE_COUNT)
                .await?,
        );
        let (start, total) = root.sub_nodes();
        for i in 0..total {
            let nid = start.wrapping_add(i as u8);
            let ft = FunctionType(ctrl.read_parm(hal, cad, nid, param::FUNCTION_TYPE).await?);
            match ft.group() {
                FunctionGroup::Audio => {
                    c.afg = Some(nid);
                    c.afg_unsol = ft.is_set(FunctionType::UNSOL_CAP);
                }
                FunctionGroup::Modem => c.mfg = Some(nid),
                FunctionGroup::Other(_) => {}
            }
        }
        let Some(fg) = c.fg() else {
            log!(hal, Error, "codec #{}: no AFG or MFG node found", cad);
            return Err(Fault::BadCodec {
                cad,
                reason: BadCodec::NoFunctionGroup,
            }
            .into());
        };

        // snd_hdac_refresh_widgets
        let nc = NodeCount(ctrl.read_parm(hal, cad, fg, param::NODE_COUNT).await?);
        let (start_nid, nums) = nc.sub_nodes();
        if start_nid == 0 || nums == 0 || nums >= 0xff {
            log!(
                hal,
                Error,
                "codec #{}: cannot read sub nodes for FG {:#x}",
                cad,
                fg
            );
            return Err(Fault::BadCodec {
                cad,
                reason: BadCodec::BadNodeCount,
            }
            .into());
        }
        if usize::from(nums) > N {
            return Err(Fault::BadCodec {
                cad,
                reason: BadCodec::TooManyWidgets {
                    count: nums,
                    capacity: N,
                },
            }
            .into());
        }
        c.start_nid = start_nid;
        c.num_nodes = nums;

        // function group parameters
        if c.afg.is_some() {
            c.afg_caps = AfgCaps(ctrl.read_parm(hal, cad, fg, param::AUDIO_FG_CAP).await?);
        }
        c.fg_pcm = PcmCaps(ctrl.read_parm(hal, cad, fg, param::PCM).await?);
        c.fg_stream = StreamCaps(ctrl.read_parm(hal, cad, fg, param::STREAM).await?);
        c.fg_amp_in = AmpCaps(ctrl.read_parm(hal, cad, fg, param::AMP_IN_CAP).await?);
        c.fg_amp_out = AmpCaps(ctrl.read_parm(hal, cad, fg, param::AMP_OUT_CAP).await?);
        c.power_caps = PowerStateCaps(ctrl.read_parm(hal, cad, fg, param::POWER_STATE).await?);
        // "reread ssid if not set by parameter"
        if c.subsystem_id == u32::MAX || c.subsystem_id == 0 {
            c.subsystem_id = ctrl
                .codec_read(hal, cad, fg, verb::GET_SUBSYSTEM_ID, 0)
                .await?;
        }

        // widgets
        for i in 0..nums {
            let nid = start_nid + i as u8;
            let caps = WidgetCaps(
                ctrl.read_parm(hal, cad, nid, param::AUDIO_WIDGET_CAP)
                    .await?,
            );
            let mut w = Widget {
                nid,
                caps,
                ..Widget::EMPTY
            };
            let kind = caps.widget_type();
            if kind == Some(WidgetType::Pin) {
                w.pin_caps = PinCaps(ctrl.read_parm(hal, cad, nid, param::PIN_CAP).await?);
                w.pin_cfg = PinConfig(
                    ctrl.codec_read(hal, cad, nid, verb::GET_CONFIG_DEFAULT, 0)
                        .await?,
                );
            }
            if caps.is_set(WidgetCaps::AMP_OVRD) {
                if caps.is_set(WidgetCaps::IN_AMP) {
                    w.amp_in = AmpCaps(ctrl.read_parm(hal, cad, nid, param::AMP_IN_CAP).await?);
                }
                if caps.is_set(WidgetCaps::OUT_AMP) {
                    w.amp_out = AmpCaps(ctrl.read_parm(hal, cad, nid, param::AMP_OUT_CAP).await?);
                }
            }
            if caps.is_set(WidgetCaps::FORMAT_OVRD)
                && matches!(kind, Some(WidgetType::AudioOut | WidgetType::AudioIn))
            {
                w.pcm = PcmCaps(ctrl.read_parm(hal, cad, nid, param::PCM).await?);
                w.stream = StreamCaps(ctrl.read_parm(hal, cad, nid, param::STREAM).await?);
            }
            // snd_hdac_get_connections
            if caps.is_set(WidgetCaps::CONN_LIST) || kind == Some(WidgetType::VolumeKnob) {
                let len = ConnListLen(ctrl.read_parm(hal, cad, nid, param::CONNLIST_LEN).await?);
                if len.0 != u32::MAX {
                    Self::read_connections(hal, ctrl, cad, nid, len, &mut w).await?;
                }
            }
            let w = c.resolve_widget(w);
            c.push_widget(w)?;
        }
        log!(
            hal,
            Info,
            "codec #{}: vendor {:#010x} ({}) subsystem {:#010x} rev {:#010x}, afg {:?}, {} widgets from {:#x}",
            cad,
            c.vendor_id,
            c.vendor_name().unwrap_or("Generic"),
            c.subsystem_id,
            c.revision_id,
            c.afg,
            nums,
            start_nid
        );
        Ok(c)
    }

    /// `snd_hdac_get_connections`: read the list in its short or long
    /// form, expanding ranges, tolerating one null entry.
    async fn read_connections<H: Sleep + Barrier + Diag, M: Mmio, D: DmaBuffer>(
        hal: &H,
        ctrl: &mut Controller<M, D>,
        cad: u8,
        nid: u8,
        len: ConnListLen,
        w: &mut Widget,
    ) -> Result<()> {
        let form = ConnListForm::from_param(len);
        let mut push = |n: u8| {
            if usize::from(w.n_conns) < MAX_CONNS {
                w.conns[usize::from(w.n_conns)] = n;
                w.n_conns += 1;
            } else {
                w.conns_truncated = true;
            }
        };
        if form.len == 0 {
            return Ok(());
        }
        if form.len == 1 {
            let word = ctrl
                .exec_verb(hal, Verb::new(cad, nid, verb::GET_CONNECT_LIST, 0)?)
                .await?;
            push(form.entry(word, 0).nid);
            return Ok(());
        }
        let mut prev: u8 = 0;
        let mut null_count = 0;
        let mut word = 0u32;
        for i in 0..form.len {
            if i % form.per_word == 0 {
                word = ctrl
                    .exec_verb(
                        hal,
                        Verb::new(cad, nid, verb::GET_CONNECT_LIST, u16::from(i))?,
                    )
                    .await?;
            }
            let e = form.entry(word, i % form.per_word);
            if e.nid == 0 {
                null_count += 1;
                if null_count > 1 {
                    // "invalid CONNECT_LIST verb ... no second chance"
                    log!(
                        hal,
                        Debug,
                        "codec #{}: invalid CONNECT_LIST verb {:#x}[{}]:{:#x}",
                        cad,
                        nid,
                        i,
                        word
                    );
                    w.n_conns = 0;
                    return Ok(());
                }
            }
            if e.range {
                // "ranges between the previous and this one"
                if prev == 0 || prev >= e.nid {
                    log!(
                        hal,
                        Warn,
                        "codec #{}: invalid dep_range_val {:#x}:{:#x}",
                        cad,
                        prev,
                        e.nid
                    );
                    continue;
                }
                for n in prev + 1..=e.nid {
                    push(n);
                }
            } else {
                push(e.nid);
            }
            prev = e.nid;
        }
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod testcodec {
    //! A hand-built QEMU `hda-duplex` for the pure tests.
    use super::*;

    pub(crate) const QEMU_PCM: u32 = (1 << 17) | 0x1fc;
    pub(crate) const QEMU_AMP: u32 = (1 << 31) | 0x4a | (0x4a << 8) | (3 << 16);

    pub(crate) fn qemu_duplex() -> Codec<8> {
        let mut c = Codec::<8>::empty(0);
        c.vendor_id = 0x1af4_0022;
        c.subsystem_id = 0x1af4_0022;
        c.revision_id = 0x0010_0101;
        c.afg = Some(1);
        c.afg_caps = AfgCaps(0x808);
        c.fg_pcm = PcmCaps(QEMU_PCM);
        c.fg_stream = StreamCaps(1);
        c.start_nid = 2;
        c.num_nodes = 4;
        // dac
        let mut dac =
            Codec::<8>::make_widget(2, WidgetCaps((1 << 4) | (1 << 3) | (1 << 2) | 1), &[]);
        dac.amp_out = AmpCaps(QEMU_AMP);
        dac.pcm = PcmCaps(QEMU_PCM);
        dac.stream = StreamCaps(1);
        c.push_widget(dac).unwrap();
        // out pin
        let mut out = Codec::<8>::make_widget(3, WidgetCaps((4 << 20) | (1 << 8) | 1), &[2]);
        out.pin_caps = PinCaps(1 << 4);
        out.pin_cfg = PinConfig(0x0000_4010);
        c.push_widget(out).unwrap();
        // adc
        let mut adc = Codec::<8>::make_widget(
            4,
            WidgetCaps((1 << 20) | (1 << 8) | (1 << 4) | (1 << 3) | (1 << 1) | 1),
            &[5],
        );
        adc.amp_in = AmpCaps(QEMU_AMP);
        adc.pcm = PcmCaps(QEMU_PCM);
        adc.stream = StreamCaps(1);
        c.push_widget(adc).unwrap();
        // in pin
        let mut inp = Codec::<8>::make_widget(5, WidgetCaps((4 << 20) | 1), &[]);
        inp.pin_caps = PinCaps(1 << 5);
        inp.pin_cfg = PinConfig(0x0080_5020);
        c.push_widget(inp).unwrap();
        c
    }
}

#[cfg(test)]
mod tests {
    use super::testcodec::qemu_duplex;
    use super::*;

    #[test]
    fn tree_queries() {
        let c = qemu_duplex();
        assert_eq!(c.widgets().len(), 4);
        assert_eq!(c.widget_type(2), Some(WidgetType::AudioOut));
        assert_eq!(c.widget_type(3), Some(WidgetType::Pin));
        assert_eq!(c.widget_type(1), None);
        assert_eq!(c.conns(3), &[2]);
        assert_eq!(c.conns(4), &[5]);
        assert_eq!(c.conn_index(3, 2, false), Some(0));
        assert_eq!(c.conn_index(3, 5, true), None);
        assert_eq!(c.amp_caps(2, AmpDir::Output).get(AmpCaps::OFFSET), 0x4a);
        assert_eq!(c.amp_caps(3, AmpDir::Output), AmpCaps(0));
        assert_eq!(c.vendor_name(), Some("QEMU"));
        assert!(!c.is_jack_detectable(3));
        assert!(c.is_input_pin(5) && !c.is_input_pin(3));
        let mut c2 = c;
        assert!(c2.set_pin_cfg(3, PinConfig(0x0121_1010)));
        assert!(!c2.set_pin_cfg(2, PinConfig(0)));
        assert_eq!(c2.pin_cfg(3).device(), crate::wire::JackDevice::HpOut);
        assert_eq!(c.fg(), Some(1));
    }

    #[test]
    fn recursive_conn_index() {
        // DAC 2 -> mixer 3 -> selector 4 -> pin 5
        let mut c = Codec::<8>::empty(0);
        c.start_nid = 2;
        c.push_widget(Codec::<8>::make_widget(2, WidgetCaps(0), &[]))
            .unwrap();
        c.push_widget(Codec::<8>::make_widget(
            3,
            WidgetCaps((2 << 20) | (1 << 8)),
            &[2, 6],
        ))
        .unwrap();
        c.push_widget(Codec::<8>::make_widget(
            4,
            WidgetCaps((3 << 20) | (1 << 8)),
            &[3],
        ))
        .unwrap();
        c.push_widget(Codec::<8>::make_widget(
            5,
            WidgetCaps((4 << 20) | (1 << 8)),
            &[4],
        ))
        .unwrap();
        c.push_widget(Codec::<8>::make_widget(6, WidgetCaps(0), &[]))
            .unwrap();
        assert_eq!(c.conn_index(5, 2, true), Some(0));
        assert_eq!(c.conn_index(5, 2, false), None);
        assert_eq!(c.conn_index(5, 6, true), Some(0));
        assert_eq!(c.conn_index(3, 6, false), Some(1));
        assert_eq!(c.conn_index(5, 7, true), None);
        let w = Codec::<8>::make_widget(9, WidgetCaps(0), &[1; 20]);
        assert!(w.conns_truncated);
        assert_eq!(w.conns().len(), MAX_CONNS);
    }
}
