//! Per-picture settings and common SFR / NAL record preparation.
//!
//! See mfc_enc_ctrl.c, mfc_core_reg_api.c and mfc_core_nal_q.c.
use crate::{
    Decoder, Encoder, Features, HdrPlus, Invalid, Result, Stream, Surface,
    encoder::{self, Coding, Control, Qp, patch, write_words},
    nal::{self, Entry, decode as d, encode as e},
    params::{bit, need},
    regs as r,
};
use hw::{Mmio, Segment};
use video::{Arena, Codec, Rate, Size, Span};

/// Optional insertion request for E_FRAME_INSERTION.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum Insert {
    /// Follow normal picture selection.
    #[default]
    Auto = 0,
    /// Force an intra picture.
    Intra = 1,
    /// Insert a non-coded picture.
    NotCoded = 2,
    /// Force an instantaneous decoder refresh.
    Idr = 3,
}

/// Region map stored after the input surface within the same DMA ticket.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Roi {
    /// Byte offset of the first map entry, aligned to 16 bytes.
    pub offset: u32,
    /// Lower region quantizer.
    pub lower: u8,
    /// Upper region quantizer.
    pub upper: u8,
}

impl Roi {
    /// Map size in bytes, from mfc_alloc_enc_roi_buffer.
    pub fn bytes(codec: Codec, size: Size) -> Result<u32> {
        if size.pixels() == 0 {
            return Err(Invalid::Geometry.into());
        }
        let w = u32::from(size.width).div_ceil(16);
        let h = u32::from(size.height).div_ceil(16);
        Ok(match codec {
            Codec::H264 => (w * (h + 1) / 2).next_multiple_of(16) * 2,
            Codec::Vp9 => size.blocks(64).map_err(Invalid::Video)? * 4,
            Codec::Hevc => size.blocks(32).map_err(Invalid::Video)?,
            _ => w * h,
        })
    }

    fn fields(self, encoder: &Encoder, surface: Surface, slot: Segment) -> Result<[u32; 2]> {
        let bytes = Self::bytes(encoder.coding.codec(), encoder.visible.size)?;
        if self.offset < surface.bytes() || self.lower > self.upper {
            return Err(Invalid::Parameters.into());
        }
        let map = Arena::new(slot)
            .map_err(Invalid::Video)?
            .resolve(Span::new(self.offset, bytes))
            .map_err(Invalid::Video)?;
        if !map.addr.is_aligned(16) {
            return Err(Invalid::Buffer.into());
        }
        Ok([
            1 | u32::from(self.lower) << 8 | u32::from(self.upper) << 16,
            map.addr.0 as u32,
        ])
    }
}

/// Controls for one encoded picture. Period, rate and bounds persist in firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Changes {
    /// Force this picture type.
    pub insert: Insert,
    /// New intra period in frames.
    pub period: Option<u32>,
    /// New nominal frame rate.
    pub rate: Option<Rate>,
    /// New bits per second.
    pub bitrate: Option<u32>,
    /// Per-class QP bounds.
    pub bounds: Option<[Qp; 3]>,
    /// Per-picture quantizer in dynamic fixed-QP mode.
    pub quantizer: Option<i16>,
    /// Intra ratio in CBR limit mode.
    pub intra_ratio: Option<u8>,
    /// Active temporal layer count and corresponding bitrates.
    pub layers: Option<(u8, [u32; 7])>,
    /// AVC long-term store and use indices.
    pub long_term: Option<[u8; 2]>,
    /// Luma sum for weighted prediction.
    pub weight: u32,
    /// Minimum bit count for this picture.
    pub minimum_bits: Option<u32>,
    /// Timestamp delta in encoder clock ticks.
    pub delta: Option<u16>,
    /// Region of interest map in the source ticket.
    pub roi: Option<Roi>,
    /// Single-window HDR10+ data.
    pub hdr: Option<HdrPlus>,
}

impl Changes {
    fn apply(
        &self,
        entry: &mut Entry,
        enc: &Encoder,
        features: Features,
        surface: Surface,
        input: Option<Segment>,
    ) -> Result<()> {
        let codec = enc.coding.codec();
        let w = &mut entry.0;
        let mut flags = 0;
        if self.insert == Insert::Idr {
            need(features, Features::IDR_FLAG)?;
        }
        w[e::FRAME_INSERTION] = self.insert as u32;
        if let Some(n) = self.period {
            let gop = encoder::Gop {
                period: n,
                anchors: false,
                b: enc.gop.b,
            }
            .words(enc.layers.count != 0)?;
            w[e::GOP_CONFIG] = gop[0];
            w[e::GOP_CONFIG2] = gop[1];
            flags |= 1;
        }
        if let Some(rate) = self.rate {
            w[e::RC_FRAME_RATE] = encoder::frame_rate(codec, rate)?;
            flags |= 1 << 1;
        }
        if let Some(bitrate) = self.bitrate {
            if bitrate == 0 || enc.target.control == Control::Quantizers {
                return Err(Invalid::Parameters.into());
            }
            w[e::RC_BIT_RATE] = bitrate;
            flags |= 1 << 2;
        }
        let qp = self.bounds.unwrap_or(enc.qp);
        let dynamic = self.quantizer.unwrap_or(enc.qp[0].value);
        if self.quantizer.is_some() && !enc.target.dynamic_qp {
            return Err(Invalid::Parameters.into());
        }
        let params = encoder::quantizers(codec, qp, dynamic)?;
        if self.bounds.is_some() {
            w[e::RC_QP_BOUND] = params[0];
            w[e::RC_QP_BOUND_PB] = params[1];
            flags |= 1 << 4;
        }
        if enc.target.dynamic_qp {
            w[e::FIXED_PICTURE_QP] = params[2];
        }
        if let Some(ratio) = self.intra_ratio {
            if !matches!(enc.target.control, Control::LimitIntra(_)) {
                return Err(Invalid::Parameters.into());
            }
            w[e::RC_MODE] = u32::from(ratio) << 8;
            flags |= 1 << 13;
        }
        if let Some((count, rates)) = self.layers {
            let mut layers = enc.layers;
            if count == 0 || count > layers.maximum.unwrap_or(layers.count) {
                return Err(Invalid::Parameters.into());
            }
            layers.count = count;
            layers.bitrate = Some(rates);
            w[e::NUM_T_LAYER] = layers.word(codec)?;
            w[e::HIERARCHICAL_BIT_RATE_LAYER..][..7].copy_from_slice(&rates);
            flags |= 1 << 10 | 1 << 2;
            if layers.priority.is_some() {
                w[e::H264_HD_SVC_EXTENSION0..][..2].copy_from_slice(&layers.priority());
                flags |= 1 << 12;
            }
        }
        if let Some([store, use_mask]) = self.long_term {
            if !matches!(enc.coding,Coding::Avc(v) if v.long_term!=0) || store > 7 || use_mask > 15
            {
                return Err(Invalid::Parameters.into());
            }
            let a = u32::from(store);
            let b = u32::from(use_mask);
            w[e::H264_NAL_CONTROL] = a & 3 | (b & 3) << 2 | a << 8 | b << 11;
        }
        if let Coding::Hevc(v) = enc.coding {
            w[e::HEVC_NAL_CONTROL] = v.long_term.map_or(0, |[store, use_mask]| {
                u32::from(store) | u32::from(use_mask) << 2
            });
        }
        if let Some(h) = self.hdr {
            if codec != Codec::Hevc || !enc.format.pixel.ten_bit() {
                return Err(Invalid::Metadata.into());
            }
            need(features, Features::DYNAMIC_HDR)?;
            w[e::HEVC_NAL_CONTROL] |= 1 << 6;
            w[e::ST_2094_40_SEI..][..30].copy_from_slice(&h.words()?);
        }
        if let Some(roi) = self.roi {
            let [ctrl, addr] = roi.fields(enc, surface, input.ok_or(Invalid::Buffer)?)?;
            w[e::RC_ROI_CTRL] = ctrl;
            w[e::ROI_BUFFER_ADDR] = addr;
        }
        if let Some(bits) = self.minimum_bits {
            need(features, Features::MIN_BITS)?;
            w[e::BIT_COUNT_ENABLE] = 1;
            w[e::MIN_BIT_COUNT] = bits;
        }
        if let Some(delta) = self.delta {
            need(features, Features::TIME_DELTA)?;
            w[e::TIME_STAMP_DELTA] = u32::from(delta);
        }
        w[e::MSLICE_MODE..][..3].copy_from_slice(&enc.slices.words(enc.visible.size)?);
        w[e::WEIGHT] = self.weight;
        w[e::PARAM_CHANGE] = flags;
        Ok(())
    }
}

impl Entry {
    pub(crate) fn decoder(
        &mut self,
        dec: Decoder,
        surface: Surface,
        stream: Option<Stream>,
        output: Option<(u64, Segment)>,
        scratch: Segment,
        new_layout: bool,
    ) -> Result<()> {
        let w = &mut self.0;
        if let Some(c) = stream {
            w[d::CPB_BUFFER_ADDR..][..4].copy_from_slice(&[c.base, c.size, c.offset, c.bytes]);
        }
        if let Some((mask, slot)) = output {
            let planes = surface.addresses(slot)?;
            let flags = [(mask >> 32) as u32, mask as u32];
            w[d::AVAILABLE_DPB_FLAG_UPPER..][..2].copy_from_slice(&flags);
            w[d::DYNAMIC_DPB_FLAG_UPPER..][..2].copy_from_slice(&flags);
            w[d::FRAME_ADDR..][..3].copy_from_slice(&planes.data);
            for (i, p) in surface.planes().iter().enumerate() {
                w[d::FRAME_SIZE + i] = p.bytes;
                w[d::FRAME_STRIDE_SIZE + i] = p.stride;
                if i < 2 {
                    w[d::FRAME_2BIT_SIZE + i] = p.aux_bytes;
                    w[d::FRAME_2BIT_STRIDE_SIZE + i] = p.aux_stride;
                }
            }
        }
        w[d::NAL_START_OPTIONS] = bit(new_layout, 1) | bit(new_layout, 2) | bit(dec.black_bar, 3);
        w[d::SCRATCH_BUF_ADDR] = scratch.addr.0 as u32;
        w[d::SCRATCH_BUF_SIZE] = scratch.len;
        Ok(())
    }

    pub(crate) fn encoder(
        &mut self,
        enc: &Encoder,
        surface: Surface,
        input: Option<Segment>,
        stream: Stream,
        changes: Option<&Changes>,
        features: Features,
    ) -> Result<()> {
        let w = &mut self.0;
        if let Some(slot) = input {
            let a = surface.addresses(slot)?;
            w[e::FRAME_ADDR..][..3].copy_from_slice(&a.data);
            w[e::FRAME_2BIT_ADDR..][..2].copy_from_slice(&a.auxiliary);
            for (i, p) in surface.planes().iter().enumerate() {
                w[e::SOURCE_PLANE_STRIDE + i] = p.stride;
                if i < 2 {
                    w[e::SOURCE_PLANE_2BIT_STRIDE + i] = p.aux_stride;
                }
            }
        }
        w[e::STREAM_BUFFER_ADDR..][..3].copy_from_slice(&[stream.base, stream.size, stream.offset]);
        changes
            .unwrap_or(&Changes::default())
            .apply(self, enc, features, surface, input)
    }

    pub(crate) fn direct_decoder(&self, m: &impl Mmio, slice: bool) {
        let w = &self.0;
        m.write(r::D_CPB_BUFFER_ADDR, w[d::CPB_BUFFER_ADDR]);
        m.write(r::D_CPB_BUFFER_SIZE, w[d::CPB_BUFFER_SIZE]);
        m.write(r::D_CPB_BUFFER_OFFSET, w[d::CPB_BUFFER_OFFSET]);
        m.write(r::D_STREAM_DATA_SIZE, w[d::STREAM_DATA_SIZE]);
        let mask =
            u64::from(w[d::DYNAMIC_DPB_FLAG_LOWER]) | u64::from(w[d::DYNAMIC_DPB_FLAG_UPPER]) << 32;
        if mask != 0 {
            let index = mask.trailing_zeros() as usize;
            for (i, base) in [
                r::D_FIRST_PLANE_DPB0,
                r::D_SECOND_PLANE_DPB0,
                r::D_THIRD_PLANE_DPB0,
            ]
            .into_iter()
            .enumerate()
            {
                m.write(base.at(index, 4), w[d::FRAME_ADDR + i]);
            }
        }
        write_words(
            m,
            r::D_DYNAMIC_DPB_FLAG_UPPER,
            &w[d::DYNAMIC_DPB_FLAG_UPPER..][..2],
        );
        write_words(
            m,
            r::D_AVAILABLE_DPB_FLAG_UPPER,
            &w[d::AVAILABLE_DPB_FLAG_UPPER..][..2],
        );
        m.write(r::D_NAL_START_OPTIONS, w[d::NAL_START_OPTIONS]);
        m.write(r::D_SLICE_IF_ENABLE, u32::from(slice));
        m.write(r::D_PICTURE_TAG, w[nal::PICTURE_TAG]);
    }

    pub(crate) fn direct_encoder(&self, m: &impl Mmio, enc: &Encoder, features: Features) {
        let w = &self.0;
        write_words(m, r::E_SOURCE_FIRST_ADDR, &w[e::FRAME_ADDR..][..3]);
        write_words(
            m,
            r::E_SOURCE_FIRST_2BIT_ADDR,
            &w[e::FRAME_2BIT_ADDR..][..2],
        );
        write_words(m, r::E_STREAM_BUFFER_ADDR, &w[e::STREAM_BUFFER_ADDR..][..2]);
        m.write(r::E_STREAM_BUFFER_OFFSET, w[e::STREAM_BUFFER_OFFSET]);
        m.write(r::E_PICTURE_TAG, w[nal::PICTURE_TAG]);
        m.write(r::E_FRAME_INSERTION, w[e::FRAME_INSERTION]);
        m.write(r::E_ROI_BUFFER_ADDR, w[e::ROI_BUFFER_ADDR]);
        patch(m, r::E_RC_ROI_CTRL, 0xff_ff01, w[e::RC_ROI_CTRL]);
        m.write(r::E_WEIGHT_FOR_WEIGHTED_PREDICTION, w[e::WEIGHT]);
        let flags = w[e::PARAM_CHANGE];
        if flags & 1 != 0 {
            patch(m, r::E_GOP_CONFIG, 0xffff, w[e::GOP_CONFIG] & 0xffff);
            patch(m, r::E_GOP_CONFIG2, 0x3fff, w[e::GOP_CONFIG2]);
        }
        if flags & 2 != 0 {
            m.write(r::E_RC_FRAME_RATE, w[e::RC_FRAME_RATE]);
        }
        if w[e::RC_BIT_RATE] != 0 {
            m.write(r::E_RC_BIT_RATE, w[e::RC_BIT_RATE]);
        }
        if flags & 16 != 0 {
            write_words(m, r::E_RC_QP_BOUND, &w[e::RC_QP_BOUND..][..2]);
        }
        if flags & (1 << 10) != 0 {
            patch(m, r::E_NUM_T_LAYER, 0x107, w[e::NUM_T_LAYER] & 0x107);
            write_words(
                m,
                r::E_HIERARCHICAL_BIT_RATE_LAYER0,
                &w[e::HIERARCHICAL_BIT_RATE_LAYER..][..7],
            );
        }
        if flags & (1 << 12) != 0 {
            write_words(
                m,
                r::E_H264_HD_SVC_EXTENSION_0,
                &w[e::H264_HD_SVC_EXTENSION0..][..2],
            );
        }
        if flags & (1 << 13) != 0 {
            patch(m, r::E_RC_MODE, 0xff00, w[e::RC_MODE]);
        }
        if enc.target.dynamic_qp {
            patch(
                m,
                r::E_FIXED_PICTURE_QP,
                0xff00_0000,
                w[e::FIXED_PICTURE_QP] & 0xff00_0000,
            );
        }
        if features.contains(Features::MIN_BITS) {
            patch(m, r::E_BIT_COUNT_ENABLE, 1, w[e::BIT_COUNT_ENABLE]);
            m.write(r::E_MIN_BIT_COUNT, w[e::MIN_BIT_COUNT]);
        }
        if features.contains(Features::TIME_DELTA) {
            patch(m, r::E_TIME_STAMP_DELTA, 0xffff, w[e::TIME_STAMP_DELTA]);
        }
        if matches!(enc.coding, Coding::Avc(_)) {
            m.write(r::E_H264_NAL_CONTROL, w[e::H264_NAL_CONTROL]);
        }
        if matches!(enc.coding, Coding::Hevc(_)) {
            m.write(r::E_HEVC_NAL_CONTROL, w[e::HEVC_NAL_CONTROL]);
            if w[e::HEVC_NAL_CONTROL] & (1 << 6) != 0 {
                write_words(m, r::E_ST_2094_40_SEI_0, &w[e::ST_2094_40_SEI..][..30]);
            }
        }
        write_words(m, r::E_MSLICE_MODE, &w[e::MSLICE_MODE..][..3]);
        m.write(r::E_PARAM_CHANGE, flags);
    }
}
