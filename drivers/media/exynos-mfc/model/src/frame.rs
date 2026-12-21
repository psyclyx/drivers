//! Frame scheduler and descriptor engine. Numeric word positions below
//! are counted independently from the structures in mfc_data_struct.h.
use crate::{
    Checked, Context, Decode, Emit, Encode, Kind, MfcModel, Reason, Show, Surface, Transfer, r,
};
use exynos_mfc::nal::Entry;
use sim::Ctx;
use video::Mode;

fn words<const N: usize>(w: &[u32], i: usize) -> [u32; N] {
    core::array::from_fn(|j| w[i + j])
}

impl MfcModel {
    pub(crate) fn collect_request(&self, ctx: &Context) -> Checked<Entry> {
        let mode = ctx.mode;
        let id = ctx.number;
        let mut entry = Entry::new(mode.decoding(), 0, u32::from(id));
        let w = &mut entry.0;
        if mode.decoding() {
            w[3] = self.word(r::D_PICTURE_TAG);
            w[4] = self.word(r::D_CPB_BUFFER_ADDR);
            w[5] = self.word(r::D_CPB_BUFFER_SIZE);
            w[6] = self.word(r::D_CPB_BUFFER_OFFSET);
            w[7] = self.word(r::D_STREAM_DATA_SIZE);
            w[8..10].copy_from_slice(&self.read::<2>(r::D_AVAILABLE_DPB_FLAG_UPPER));
            w[10..12].copy_from_slice(&self.read::<2>(r::D_DYNAMIC_DPB_FLAG_UPPER));
            let i = dpb(w)?;
            for (p, reg) in [
                r::D_FIRST_PLANE_DPB0,
                r::D_SECOND_PLANE_DPB0,
                r::D_THIRD_PLANE_DPB0,
            ]
            .into_iter()
            .enumerate()
            {
                w[12 + p] = self.word(reg.at(i, 4));
            }
            // The firmware restores saved layout words on a context switch
            // or wake. These fields are supplied only during initialization.
            w[15..18].copy_from_slice(&ctx.sizes);
            w[18] = self.word(r::D_NAL_START_OPTIONS);
            w[19..22].copy_from_slice(&ctx.strides);
            w[22..24].copy_from_slice(&ctx.aux);
            w[24..26].copy_from_slice(&ctx.aux_strides);
            w[26] = ctx.scratch.0;
            w[27] = ctx.scratch.1;
        } else {
            w[3] = self.word(r::E_PICTURE_TAG);
            w[4..7].copy_from_slice(&self.read::<3>(r::E_SOURCE_FIRST_ADDR));
            w[7] = self.word(r::E_STREAM_BUFFER_ADDR);
            w[8] = self.word(r::E_STREAM_BUFFER_SIZE);
            w[9] = self.word(r::E_STREAM_BUFFER_OFFSET);
            w[10] = self.word(r::E_RC_ROI_CTRL);
            w[11] = self.word(r::E_ROI_BUFFER_ADDR);
            w[12] = self.word(r::E_PARAM_CHANGE);
            w[20] = self.word(r::E_FRAME_INSERTION);
            w[45..47].copy_from_slice(&self.read::<2>(r::E_SOURCE_FIRST_2BIT_ADDR));
        }
        Ok(entry)
    }

    pub(crate) fn write_result(&mut self, mode: Mode, response: &Entry) {
        let w = &response.0;
        if mode.decoding() {
            self.write(r::D_DISPLAY_FRAME_WIDTH, &w[6..16]);
            self.write(r::D_DISPLAY_ASPECT_RATIO, &w[16..18]);
            self.set(r::D_DECODED_NAL_SIZE, w[18]);
            self.write(r::D_USED_DPB_FLAG_UPPER, &w[19..21]);
            self.set(r::D_SEI_AVAIL, w[21]);
            self.write(r::D_FRAME_PACK_ARRGMENT_ID, &w[22..25]);
            self.set(r::D_DISPLAY_RECOVERY_SEI_INFO, w[25]);
            self.set(r::D_H264_INFO, w[26]);
            self.write(r::D_DISPLAY_FIRST_PLANE_CRC, &w[27..30]);
            self.write(r::D_DISPLAY_FIRST_PLANE_2BIT_CRC, &w[30..32]);
            self.write(r::D_DECODED_FRAME_WIDTH, &w[32..42]);
            self.set(r::D_DECODED_RECOVERY_SEI_INFO, w[42]);
            self.write(r::D_DECODED_FIRST_PLANE_CRC, &w[43..46]);
            self.write(r::D_DECODED_FIRST_PLANE_2BIT_CRC, &w[46..48]);
            self.write(r::D_RET_PICTURE_TAG_TOP, &[w[4], w[48], w[5], w[49]]);
            self.set(r::D_CHROMA_FORMAT, w[50]);
            self.set(r::D_HEVC_INFO, w[52]);
            self.set(r::D_VIDEO_SIGNAL_TYPE, w[54]);
            self.set(r::D_CONTENT_LIGHT_LEVEL_INFO_SEI, w[55]);
            self.write(r::D_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_0, &w[56..58]);
            self.write(r::D_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_2, &w[58..62]);
            self.write(r::D_ST_2094_40_SEI_0, &w[64..94]);
            self.set(r::D_VP9_INFO, w[94]);
            self.set(r::METADATA_STATUS, w[102]);
            self.write(r::D_METADATA_ADDR_SEI_NAL, &w[107..109]);
        } else {
            self.set(r::E_RET_PICTURE_TAG, w[4]);
            self.write(r::E_ENCODED_SOURCE_FIRST_ADDR, &w[5..8]);
            self.write(r::E_STREAM_SIZE, &w[10..12]);
            self.set(r::E_NAL_DONE_INFO, w[12]);
            self.write(r::E_RECON_LUMA_DPB_ADDR, &w[13..15]);
            self.set(r::E_PICTURE_COUNT, w[15]);
            self.write(r::E_SUM_SKIP_MB, &w[18..21]);
        }
    }

    pub(crate) fn frame(
        &mut self,
        cx: &mut Ctx,
        ctx: &mut Context,
        entry: &Entry,
        queued: Option<u32>,
        last: bool,
    ) -> Checked<(Entry, Reason)> {
        if !ctx.initialized {
            return Err("uninitialized frame request");
        }
        let mut response = Entry::new(ctx.mode.decoding(), entry.0[1], u32::from(ctx.number));
        let reason = if ctx.mode.decoding() {
            self.decode_frame(cx, ctx, &entry.0, &mut response.0, queued, last)?
        } else {
            self.encode_frame(cx, ctx, &entry.0, &mut response.0, queued, last)?
        };
        Ok((response, reason))
    }

    fn decode_frame(
        &mut self,
        cx: &mut Ctx,
        ctx: &mut Context,
        w: &[u32],
        out: &mut [u32],
        queued: Option<u32>,
        last: bool,
    ) -> Checked<Reason> {
        let i = dpb(w)?;
        if i >= ctx.dpbs as usize || w[26] != ctx.scratch.0 || w[27] != ctx.scratch.1 {
            return Err("invalid picture layout");
        }
        let planes = words(w, 12);
        let input = self.cpb(cx, words(w, 4))?;
        if input.is_empty() && !last {
            return Err("missing frame data");
        }
        self.transfers.push(Transfer {
            number: ctx.number,
            mode: ctx.mode,
            queued,
            tag: w[3],
            planes,
            stream: w[4],
            input,
            index: Some(i as u8),
            changes: 0,
            roi: 0,
        });
        let script = self.decodes.pop_front().unwrap_or_else(|| Decode {
            show: if last {
                if ctx.held.is_empty() {
                    Show::Empty
                } else {
                    Show::Only
                }
            } else {
                Show::Current
            },
            ..Decode::default()
        });
        let current = Surface {
            planes,
            tag: w[3],
            kind: script.kind,
        };
        let write = matches!(script.show, Show::Current | Show::Hold | Show::Previous);
        if write {
            for (j, bytes) in script.planes.iter().enumerate() {
                let size = w[15 + j];
                if size < ctx.sizes[j] || bytes.len() > size as usize {
                    return Err("decoded output overflow");
                }
                if size != 0 {
                    if w[19 + j] == 0 {
                        return Err("missing plane stride");
                    }
                    self.dma(planes[j], size as usize)?;
                    self.payload(cx, planes[j], bytes)?;
                }
                if j < 2 && w[22 + j] != 0 {
                    let aux = planes[j]
                        .checked_add(size)
                        .ok_or("auxiliary plane overflow")?;
                    self.dma(aux, w[22 + j] as usize)?;
                }
            }
            ctx.references[i] = Some(current);
            out[35..38].copy_from_slice(&planes);
            out[38] = script.kind as u32;
        }
        let (step, display) = match script.show {
            Show::Current => (1, Some(current)),
            Show::Hold => {
                ctx.held.push_back(current);
                (0, None)
            }
            Show::Previous => {
                let shown = ctx.held.pop_front().ok_or("missing previous picture")?;
                ctx.held.push_back(current);
                (1, Some(shown))
            }
            Show::Only => (2, Some(ctx.held.pop_front().ok_or("display queue empty")?)),
            Show::Repeat(index) => {
                let shown = ctx
                    .references
                    .get(usize::from(index))
                    .copied()
                    .flatten()
                    .ok_or("reference missing")?;
                (1, Some(shown))
            }
            Show::Skip => (0, None),
            Show::Empty => {
                ctx.flush();
                (3, None)
            }
            Show::Change => (1 << 4, None),
            Show::Resize(seq) => {
                self.report_header(seq)?;
                ctx.sequence = seq;
                ctx.flush();
                (6 << 8, None)
            }
        };
        let s = ctx.sequence;
        let c = s.visible;
        if !c.fits(s.coded) {
            return Err("bad decode crop");
        }
        let profile = u32::from(s.profile)
            | u32::from(s.luma_bits.saturating_sub(8)) << 16
            | u32::from(s.chroma_bits.saturating_sub(8)) << 19;
        for pos in [6, 32] {
            out[pos] = u32::from(s.coded.width);
            out[pos + 1] = u32::from(s.coded.height);
            out[pos + 7] =
                u32::from(c.left) | u32::from(s.coded.width - c.left - c.size.width) << 16;
            out[pos + 8] =
                u32::from(c.top) | u32::from(s.coded.height - c.top - c.size.height) << 16;
            out[pos + 9] = profile;
        }
        out[8] = step | script.flags | u32::from(s.compressed) << 19;
        out[34] = (step & 7) | script.report.decoded_flags;
        out[26] = script.report.h264;
        if let Some(shown) = display {
            out[4] = shown.tag;
            out[48] = shown.tag;
            out[9..12].copy_from_slice(&shown.planes);
            out[12] = shown.kind as u32;
        }
        out[18] = if step < 2 {
            script.consumed.unwrap_or(w[7])
        } else {
            0
        };
        out[19] = (script.used >> 32) as u32;
        out[20] = script.used as u32;
        out[50] = u32::from(s.chroma);
        out[52] = script.hevc;
        out[54] = script.signal;
        if let Some(hdr) = script.hdr {
            out[21] |= 8;
            out[64..94].copy_from_slice(&hdr);
        }
        let report = script.report;
        if let Some(words) = report.light {
            out[21] |= 6;
            out[55..62].copy_from_slice(&words);
        }
        if let Some(words) = report.packing {
            out[21] |= 1;
            out[22..25].copy_from_slice(&words);
        }
        out[27..32].copy_from_slice(&report.display);
        out[43..48].copy_from_slice(&report.decoded);
        if queued.is_none() {
            self.set(r::D_AV1_INFO, report.av1);
            if let Some(words) = report.grain {
                self.write(r::D_FILM_GRAIN_0, &words);
                out[21] |= 16;
            }
            if let Some(words) = report.bars {
                self.write(r::D_BLACK_BAR_START_POS, &words);
                out[8] |= 1 << 13;
            }
        }
        out[95] = 240;
        out[96] = 200;
        if !script.raw.is_empty() {
            if ctx.metadata.0 == 0 || script.raw.len() > 1016 {
                return Err("invalid raw SEI length");
            }
            let offset = i as u32 * 1024;
            if offset + 1024 > ctx.metadata.1 {
                return Err("SEI slot outside mapping");
            }
            let base = ctx
                .metadata
                .0
                .checked_add(offset)
                .ok_or("SEI address overflow")?;
            let bus = self.dma(base, 1024)?;
            cx.write_u32_le(bus, 4);
            cx.write_u32_le(bus.offset(4), script.raw.len() as u32);
            cx.write(bus.offset(8), &script.raw);
            out[102] = 8;
            out[107] = base;
            out[108] = 8 + script.raw.len() as u32;
        }
        for (index, v) in ctx.references.iter_mut().enumerate() {
            if script.used & (1 << index) == 0 {
                *v = None;
            }
        }
        Ok(if last && step == 3 {
            Reason::SequenceEnd
        } else {
            Reason::Frame
        })
    }

    fn encode_frame(
        &mut self,
        cx: &mut Ctx,
        ctx: &mut Context,
        w: &[u32],
        out: &mut [u32],
        queued: Option<u32>,
        last: bool,
    ) -> Checked<Reason> {
        let planes = words(w, 4);
        let input = if last {
            if planes != [0; 3] {
                return Err("drain with source");
            }
            Vec::new()
        } else {
            for &addr in &planes[1..] {
                if addr != 0 {
                    self.dma(addr, 1)?;
                }
            }
            for &addr in &w[45..47] {
                if addr != 0 {
                    self.dma(addr, 1)?;
                }
            }
            if w[10] & 1 != 0 {
                self.dma(w[11], 1)?;
            }
            self.bytes(
                cx,
                planes[0],
                u32::try_from(self.cfg.sample).map_err(|_| "sample too large")?,
            )?
        };
        self.transfers.push(Transfer {
            number: ctx.number,
            mode: ctx.mode,
            queued,
            tag: w[3],
            planes,
            stream: w[7],
            input,
            index: None,
            changes: w[12],
            roi: w[11],
        });
        if ctx.streamed && !last {
            let index = if self.word(r::CODEC_CONTROL) & 6 == 6 {
                self.word(r::E_SOURCE_VOTF_BUF_INDEX)
            } else {
                self.side(r::HWFC_INDEX)
            };
            if w[3] != index {
                return Err("wrong transport job ID");
            }
        }
        let script = self.encodes.pop_front().unwrap_or_else(|| Encode {
            bytes: if last && ctx.held.is_empty() {
                Vec::new()
            } else {
                w[3].to_le_bytes().to_vec()
            },
            ..Encode::default()
        });
        let current = Surface {
            planes,
            tag: w[3],
            kind: if matches!(w[20], 1 | 3) {
                Kind::I
            } else {
                script.kind
            },
        };
        let source = if last {
            ctx.held.pop_front()
        } else {
            match script.emit {
                Emit::Current => Some(current),
                Emit::Hold => {
                    ctx.held.push_back(current);
                    None
                }
                Emit::Previous => {
                    let prev = ctx.held.pop_front().ok_or("no delayed source")?;
                    ctx.held.push_back(current);
                    Some(prev)
                }
            }
        };
        if let Some(src) = source {
            out[4] = src.tag;
            out[5..8].copy_from_slice(&src.planes);
            out[11] = src.kind as u32;
            self.stream(cx, ctx.streamed, words(w, 7), &script.bytes)?;
            out[10] = script.bytes.len() as u32;
            ctx.count = ctx.count.wrapping_add(1);
        } else {
            out[11] = u32::MAX;
        }
        out[8] = w[7];
        out[9] = w[9];
        out[12] = script.info;
        out[13] = self.word(r::E_LUMA_DPB);
        out[14] = self.word(r::E_CHROMA_DPB);
        out[15] = ctx.count;
        out[16] = 180;
        out[17] = 160;
        Ok(if last && ctx.held.is_empty() {
            Reason::SequenceEnd
        } else {
            Reason::Frame
        })
    }
}

fn dpb(w: &[u32]) -> Checked<usize> {
    let dynamic = (u64::from(w[10]) << 32) | u64::from(w[11]);
    if !dynamic.is_power_of_two() || w[8..10] != w[10..12] {
        return Err("invalid DPB flags");
    }
    Ok(dynamic.trailing_zeros() as usize)
}
