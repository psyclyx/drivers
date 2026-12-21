//! Firmware command and ring protocol, independent of the driver state machine.
use crate::{Checked, Command, Context, MfcModel, Reason, Sequence, Status, Work, r, wire};
use exynos_mfc::nal::{self, Entry};
use hw::{BusAddr, Reg};
use sim::Ctx;
use video::{Codec, Size};

impl MfcModel {
    pub(crate) fn dma(&self, address: u32, bytes: usize) -> Checked<BusAddr> {
        if address == 0 || bytes == 0 {
            return Err("empty DMA request");
        }
        if self.cfg.security.is_some() && !self.monitor.engine() {
            return Err("secure DMA without engine ownership");
        }
        let base = u64::from(address);
        self.areas
            .iter()
            .find_map(|(area, physical)| {
                let s = area.segment();
                (s.addr.0 <= base && base <= s.end() && bytes as u64 <= s.end() - base)
                    .then(|| physical.addr.offset(base - s.addr.0))
            })
            .ok_or("DMA outside registered mapping")
    }
    pub(crate) fn bytes(&self, cx: &Ctx, address: u32, n: u32) -> Checked<Vec<u8>> {
        if n == 0 {
            return Ok(Vec::new());
        }
        let n = n as usize;
        if n > self.cfg.max_transfer {
            return Err("input transfer limit");
        }
        let mut input = vec![0; n];
        cx.read(self.dma(address, n)?, &mut input);
        Ok(input)
    }
    pub(crate) fn payload(&self, cx: &mut Ctx, address: u32, bytes: &[u8]) -> Checked<()> {
        if bytes.is_empty() {
            return Ok(());
        }
        if bytes.len() > self.cfg.max_transfer {
            return Err("output transfer limit");
        }
        cx.write(self.dma(address, bytes.len())?, bytes);
        Ok(())
    }
    fn validate(&self, address: Reg<u32>, size: Reg<u32>) -> Checked<BusAddr> {
        self.dma(self.word(address), self.word(size) as usize)
    }
    fn boot(&mut self, cx: &Ctx) -> Checked<()> {
        let reg = if self.cfg.split_base {
            r::RISC_NONSECURE_BASE_ADDR
        } else {
            r::RISC_BASE_ADDRESS
        };
        let address = if let Some(security) = self.cfg.security {
            if !self.monitor.engine() || !self.monitor.firmware() {
                return Err("unprotected firmware transfer");
            }
            security.firmware
        } else {
            self.word(reg)
        };
        let image = self.dma(address, wire::FIRMWARE_BYTES as usize)?;
        if !image.is_aligned(4096) || self.word(r::MFC_OFF) != 0 {
            return Err("invalid boot mapping");
        }
        self.image = Some(cx.read_u32_le(image));
        self.booted = true;
        self.reply(Reason::Firmware, Status(0));
        Ok(())
    }

    fn system(&mut self, cx: &mut Ctx) -> Checked<()> {
        let area = self.validate(r::CONTEXT_MEM_ADDR, r::CONTEXT_MEM_SIZE)?;
        if self.word(r::CONTEXT_MEM_SIZE) < wire::SYSTEM_BYTES || !area.is_aligned(4096) {
            return Err("invalid system context");
        }
        cx.write_u32_le(area, 0x5359_5354);
        self.set(r::MFC_VERSION, self.cfg.firmware.ip);
        self.set(r::FW_VERSION, self.cfg.firmware.build);
        self.initialized = true;
        Ok(())
    }
    fn open(&mut self, cx: &mut Ctx) -> Checked<()> {
        let protected_metadata = self.cfg.security.is_some_and(|s| s.metadata);
        if (self.word(r::CODEC_CONTROL) & 16 != 0) != protected_metadata {
            return Err("wrong metadata domain");
        }
        if self.cfg.security.is_some() && self.word(r::CODEC_TYPE) & (1 << 16) == 0 {
            return Err("secure context clear disabled");
        }
        let area = self.validate(r::CONTEXT_MEM_ADDR, r::CONTEXT_MEM_SIZE)?;
        let mode = wire::mode(self.word(r::CODEC_TYPE) as u16).ok_or("unknown codec")?;
        let bytes = wire::context_bytes(mode).map_err(|_| "unsupported context")?;
        if self.word(r::CONTEXT_MEM_SIZE) < bytes || !area.is_aligned(4096) {
            return Err("undersized codec context");
        }
        let id = (0..wire::MAX_INSTANCES as u16)
            .find(|i| !self.contexts.contains_key(i))
            .ok_or("context exhaustion")?;
        let streamed = self.word(r::CODEC_CONTROL) & 6 != 0;
        let ctx = Context::new(
            mode,
            self.word(r::CONTEXT_MEM_ADDR),
            streamed,
            self.cfg.sequence,
            id,
        );
        self.contexts.insert(id, ctx);
        cx.write_u32_le(area, 0x4354_0000 | u32::from(id));
        self.set(r::RET_INSTANCE_ID, u32::from(id));
        Ok(())
    }

    pub(crate) fn report_header(&mut self, s: Sequence) -> Checked<()> {
        if !s.visible.fits(s.coded) {
            return Err("bad scripted crop");
        }
        let c = s.visible;
        let h = u32::from(c.left) | u32::from(s.coded.width - c.left - c.size.width) << 16;
        let v = u32::from(c.top) | u32::from(s.coded.height - c.top - c.size.height) << 16;
        self.write(
            r::D_DISPLAY_FRAME_WIDTH,
            &[u32::from(s.coded.width), u32::from(s.coded.height)],
        );
        self.write(r::D_DISPLAY_CROP_INFO1, &[h, v]);
        self.set(r::D_MIN_NUM_DPB, u32::from(s.pictures));
        self.set(r::D_MIN_NUM_MV, u32::from(s.vectors));
        self.set(r::D_MIN_SCRATCH_BUFFER_SIZE, s.scratch);
        self.write(r::D_MIN_FIRST_PLANE_DPB_SIZE, &s.minimum.data);
        self.write(r::D_MIN_FIRST_PLANE_2BIT_DPB_SIZE, &s.minimum.auxiliary);
        let profile = u32::from(s.profile)
            | u32::from(s.luma_bits.saturating_sub(8)) << 16
            | u32::from(s.chroma_bits.saturating_sub(8)) << 19;
        self.set(r::D_DECODED_PICTURE_PROFILE, profile);
        self.set(r::D_CHROMA_FORMAT, u32::from(s.chroma));
        self.set(r::D_DISPLAY_STATUS, u32::from(s.compressed) << 19);
        Ok(())
    }

    pub(crate) fn stream(
        &mut self,
        cx: &mut Ctx,
        streamed: bool,
        slot: [u32; 3],
        bytes: &[u8],
    ) -> Checked<()> {
        let [addr, n, offset] = slot;
        if offset > n || bytes.len() as u64 > u64::from(n - offset) {
            return Err("encoder output overflow");
        }
        if streamed {
            if addr != 0 {
                return Err("mux output with memory target");
            }
            self.transport.push(bytes.to_owned());
        } else {
            if !addr.is_multiple_of(16) || !n.is_multiple_of(512) {
                return Err("bad output alignment");
            }
            self.dma(addr, n as usize)?;
            self.payload(
                cx,
                addr.checked_add(offset).ok_or("output address overflow")?,
                bytes,
            )?;
        }
        Ok(())
    }
    pub(crate) fn cpb(&self, cx: &Ctx, slot: [u32; 4]) -> Checked<Vec<u8>> {
        let [addr, size, offset, len] = slot;
        if size == 0 && addr == 0 && len == 0 {
            return Ok(Vec::new());
        }
        self.dma(addr, size as usize)?;
        if offset > size || len > size - offset {
            return Err("decoder CPB overflow");
        }
        self.bytes(
            cx,
            addr.checked_add(offset).ok_or("input address overflow")?,
            len,
        )
    }
    fn header_command(&mut self, cx: &mut Ctx, ctx: &mut Context) -> Checked<()> {
        let (h, status) = self.headers.pop_front().unwrap_or_default();
        let mut s = h.sequence.unwrap_or(self.cfg.sequence);
        if ctx.mode.decoding() {
            if !matches!(
                ctx.mode.codec,
                Codec::H264 | Codec::H264Mvc | Codec::Hevc | Codec::Bpg | Codec::Av1
            ) {
                s.vectors = 0;
            }
            let addr = self.word(r::D_CPB_BUFFER_ADDR);
            let slot = [
                addr,
                self.word(r::D_CPB_BUFFER_SIZE),
                self.word(r::D_CPB_BUFFER_OFFSET),
                self.word(r::D_STREAM_DATA_SIZE),
            ];
            let input = self.cpb(cx, slot)?;
            if input.is_empty() {
                return Err("missing compressed header");
            }
            if ctx.mode.codec == Codec::Fimv1 {
                let size = Size::new(
                    self.word(r::D_SET_FRAME_WIDTH),
                    self.word(r::D_SET_FRAME_HEIGHT),
                )
                .map_err(|_| "missing external frame size")?;
                s.coded = size;
                s.visible = video::Crop::full(size);
            }
            self.report_header(s)?;
            if status.interlaced {
                self.set(r::D_DISPLAY_STATUS, self.word(r::D_DISPLAY_STATUS) | 8);
            }
            self.set(r::D_H264_INFO, status.h264);
            self.set(r::D_VIDEO_SIGNAL_TYPE, status.signal);
            if ctx.mode.codec == Codec::Fimv1 {
                self.set(r::D_DISPLAY_FRAME_WIDTH, 0);
                self.set(r::D_DISPLAY_FRAME_HEIGHT, 0);
            }
            self.set(r::D_DECODED_NAL_SIZE, h.consumed.unwrap_or(slot[3]));
        } else {
            let width = self.word(r::E_CROPPED_FRAME_WIDTH);
            let height = self.word(r::E_CROPPED_FRAME_HEIGHT);
            let size = Size::new(width, height).map_err(|_| "missing encoder crop")?;
            s.coded = size;
            s.visible = video::Crop::full(size);
            let viewport = self.word(r::E_ENC_OPTIONS);
            if ctx.streamed != (viewport & (1 << 6) != 0) {
                return Err("inconsistent mux setup");
            }
            if self.word(r::E_RC_FRAME_RATE).trailing_zeros() >= 16
                || self.word(r::E_SOURCE_FIRST_STRIDE) == 0
            {
                return Err("missing sequence parameters");
            }
            let slot = [
                self.word(r::E_STREAM_BUFFER_ADDR),
                self.word(r::E_STREAM_BUFFER_SIZE),
                self.word(r::E_STREAM_BUFFER_OFFSET),
            ];
            self.stream(cx, ctx.streamed, slot, &h.bytes)?;
            self.set(r::E_STREAM_SIZE, h.bytes.len() as u32);
            self.set(r::E_NUM_DPB, u32::from(s.pictures));
            self.set(r::E_MIN_SCRATCH_BUFFER_SIZE, s.scratch);
            self.set(r::E_MIN_LUMA_DPB_SIZE, s.minimum.data[0]);
            self.set(r::E_MIN_CHROMA_DPB_SIZE, s.minimum.data[1]);
        }
        ctx.sequence = s;
        ctx.parsed = true;
        Ok(())
    }

    fn initialize(&self, ctx: &mut Context) -> Checked<()> {
        if !ctx.parsed {
            return Err("missing sequence");
        }
        let decode = ctx.mode.decoding();
        let scratch = if decode {
            (
                self.word(r::D_SCRATCH_BUFFER_ADDR),
                self.word(r::D_SCRATCH_BUFFER_SIZE),
            )
        } else {
            (
                self.word(r::E_SCRATCH_BUFFER_ADDR),
                self.word(r::E_SCRATCH_BUFFER_SIZE),
            )
        };
        if scratch.1 < ctx.sequence.scratch || !scratch.0.is_multiple_of(256) {
            return Err("invalid scratch allocation");
        }
        if scratch.1 > 0 {
            self.dma(scratch.0, scratch.1 as usize)?;
        }
        ctx.scratch = scratch;
        if decode {
            ctx.dpbs = self.word(r::D_NUM_DPB);
            if ctx.dpbs < u32::from(ctx.sequence.pictures)
                || ctx.dpbs > 64
                || self.word(r::D_INIT_BUFFER_OPTIONS) & 8 == 0
            {
                return Err("bad dynamic DPB initialization");
            }
            ctx.sizes = self.read(r::D_FIRST_PLANE_DPB_SIZE);
            ctx.strides = self.read(r::D_FIRST_PLANE_DPB_STRIDE_SIZE);
            ctx.aux = self.read(r::D_FIRST_PLANE_2BIT_DPB_SIZE);
            ctx.aux_strides = self.read(r::D_FIRST_PLANE_2BIT_DPB_STRIDE_SIZE);
            for (i, &n) in ctx.sizes.iter().enumerate() {
                // Minima describe the storage mode at parse time. A ten-bit
                // layout or a switch away from SBWC can change at INIT.
                let linear = self.word(r::PIXEL_FORMAT) & 0x200 == 0;
                let rows = u32::from(ctx.sequence.coded.height).next_multiple_of(16)
                    / if i == 0 || ctx.sequence.chroma == 2 {
                        1
                    } else {
                        2
                    };
                let linear_plane = u64::from(ctx.strides[i]) * u64::from(rows);
                let enforce_min = ctx.sequence.luma_bits == 8
                    && ctx.sequence.chroma_bits == 8
                    && !(linear && ctx.sequence.compressed)
                    && (!linear || u64::from(n) != linear_plane);
                if enforce_min && n < ctx.sequence.minimum.data[i]
                    || n != 0 && (ctx.strides[i] == 0 || linear && u64::from(n) < linear_plane)
                {
                    return Err("undersized DPB plane");
                }
            }
            let vectors = self.word(r::D_NUM_MV);
            if vectors < u32::from(ctx.sequence.vectors) || vectors > 56 {
                return Err("bad MV count");
            }
            for i in 0..vectors as usize {
                self.dma(
                    self.word(r::D_MV_BUFFER0.at(i, 4)),
                    self.word(r::D_MV_BUFFER_SIZE) as usize,
                )?;
            }
            if matches!(ctx.mode.codec, Codec::Vp9 | Codec::Av1) {
                self.validate(r::D_STATIC_BUFFER_ADDR, r::D_STATIC_BUFFER_SIZE)?;
            }
            ctx.metadata = (
                self.word(r::D_METADATA_BUFFER_ADDR),
                self.word(r::D_METADATA_BUFFER_SIZE),
            );
            if ctx.metadata.1 != 0 {
                self.dma(ctx.metadata.0, ctx.metadata.1 as usize)?;
            }
        } else {
            if ctx.sequence.pictures > r::RECON_COUNT {
                return Err("too many reconstructed pictures");
            }
            for i in 0..usize::from(ctx.sequence.pictures) {
                for (reg, min) in [
                    (r::E_LUMA_DPB, ctx.sequence.minimum.data[0]),
                    (r::E_CHROMA_DPB, ctx.sequence.minimum.data[1]),
                    (r::E_ME_BUFFER, 1),
                ] {
                    self.dma(self.word(reg.at(i, 4)), min.max(1) as usize)?;
                }
            }
        }
        ctx.initialized = true;
        Ok(())
    }

    fn direct(&mut self, cx: &mut Ctx, command: Command) -> Checked<Reason> {
        let id = u16::try_from(self.word(r::INSTANCE_ID)).map_err(|_| "invalid instance")?;
        let mut ctx = self.contexts.remove(&id).ok_or("unknown context")?;
        if cx.read_u32_le(self.dma(ctx.base, 4)?) != (0x4354_0000 | u32::from(id)) {
            return Err("lost context");
        }
        let reason = match command {
            Command::Header => {
                self.header_command(cx, &mut ctx)?;
                Reason::Header
            }
            Command::InitBuffers => {
                self.initialize(&mut ctx)?;
                Reason::InitBuffers
            }
            Command::Frame | Command::Last => {
                if self.word(r::TIMEOUT_VALUE) == 0 {
                    return Err("missing watchdog");
                }
                if ctx.mode.decoding() && self.word(r::D_NAL_START_OPTIONS) & 6 != 0 {
                    self.initialize(&mut ctx)?;
                }
                let entry = self.collect_request(&ctx)?;
                let (response, reason) =
                    self.frame(cx, &mut ctx, &entry, None, command == Command::Last)?;
                self.write_result(ctx.mode, &response);
                reason
            }
            Command::FlushPictures => {
                ctx.flush();
                Reason::FlushPictures
            }
            Command::Abort => {
                ctx.flush();
                Reason::Abort
            }
            Command::Close => return Ok(Reason::Close),
            _ => return Err("unexpected instance command"),
        };
        self.contexts.insert(id, ctx);
        Ok(reason)
    }
    fn ring_address(&self, input: bool, count: u32) -> Checked<BusAddr> {
        let (addr, size) = if input {
            (r::NAL_QUEUE_INPUT_ADDR, r::NAL_QUEUE_INPUT_SIZE)
        } else {
            (r::NAL_QUEUE_OUTPUT_ADDR, r::NAL_QUEUE_OUTPUT_SIZE)
        };
        if self.word(size) != nal::SIZE {
            return Err("invalid NAL queue size");
        }
        let base = self.dma(self.word(addr), nal::BUFFER)?;
        if !base.is_aligned(512) {
            return Err("unaligned NAL queue");
        }
        Ok(base.offset(u64::from(count % 128) * 512))
    }

    fn start_queue(&mut self, cx: &Ctx) -> Checked<()> {
        self.ring_address(true, 0)?;
        self.ring_address(false, 0)?;
        self.queued = true;
        self.set(r::FIRMWARE_STATUS_INFO, 2);
        if self.word(r::NAL_QUEUE_INPUT_COUNT) != self.word(r::NAL_QUEUE_INPUT_EXE_COUNT) {
            self.schedule(cx, Work::Queue);
        }
        Ok(())
    }
    fn queued_frame(&mut self, cx: &mut Ctx, command: u32) -> Checked<()> {
        let mut bytes = [0; 512];
        cx.read(self.ring_address(true, command)?, &mut bytes);
        let packet = Entry::read(&bytes, 0).map_err(|_| "unreadable entry")?;
        let w = &packet.0;
        let id = u16::try_from(w[2]).map_err(|_| "invalid queue context")?;
        let mut ctx = self.contexts.remove(&id).ok_or("missing queue context")?;
        if w[0]
            != if ctx.mode.decoding() {
                0xaaaa_aaaa
            } else {
                0xbbbb_bbbb
            }
            || w[1] != command
        {
            return Err("invalid NAL marker or command count");
        }
        let mut reply = if let Some(code) = self.faults.error.take() {
            let mut r = Entry::new(ctx.mode.decoding(), command, u32::from(id));
            r.0[3] = code;
            r
        } else {
            self.frame(cx, &mut ctx, &packet, Some(command), false)?.0
        };
        self.contexts.insert(id, ctx);
        if let Some((i, v)) = self.faults.entry.take()
            && let Some(word) = reply.0.get_mut(i)
        {
            *word = v;
        }
        let n = self.word(r::NAL_QUEUE_OUTPUT_COUNT);
        cx.write(self.ring_address(false, n)?, &reply.bytes());
        self.set(r::NAL_QUEUE_OUTPUT_COUNT, n.wrapping_add(1));
        Ok(())
    }
    fn batch(&mut self, cx: &mut Ctx) -> Checked<()> {
        let posted = self.word(r::NAL_QUEUE_INPUT_COUNT);
        let executed = self.word(r::NAL_QUEUE_INPUT_EXE_COUNT);
        let diff = posted.wrapping_sub(executed);
        if diff == 0 || diff > 128 {
            return Err("NAL input count overflow");
        }
        let n = diff.min(u32::from(self.cfg.batch.max(1)));
        let reverse = n >= 2 && core::mem::take(&mut self.faults.reverse);
        for i in 0..n {
            let pos = if reverse && i < 2 { 1 - i } else { i };
            self.queued_frame(cx, executed.wrapping_add(pos))?;
        }
        self.set(r::NAL_QUEUE_INPUT_EXE_COUNT, executed.wrapping_add(n));
        self.reply(Reason::QueueDone, Status(0));
        if diff > n {
            self.schedule(cx, Work::Queue);
        }
        Ok(())
    }

    pub(crate) fn run(&mut self, cx: &mut Ctx, work: Work) -> Checked<()> {
        let raw = match work {
            Work::Boot => return self.boot(cx),
            Work::Queue if self.queued => return self.batch(cx),
            Work::Queue => return Err("NAL engine disabled"),
            Work::Command(code) => code,
        };
        if !self.booted {
            return Err("RISC disabled");
        }
        let command = Command::from_raw(raw & 0xffff).ok_or("bad host opcode")?;
        if let Some(code) = self.faults.error.take() {
            self.reply(Reason::Error, Status(code));
            return Ok(());
        }
        let reason = match command {
            Command::SysInit => {
                self.system(cx)?;
                Reason::SysInit
            }
            Command::Wakeup if self.sleeping => {
                self.sleeping = false;
                Reason::Wakeup
            }
            _ if !self.initialized || self.sleeping => return Err("inactive firmware"),
            Command::Sleep => {
                self.sleeping = true;
                Reason::Sleep
            }
            Command::Open => {
                self.open(cx)?;
                Reason::Open
            }
            Command::FlushCache => Reason::FlushCache,
            Command::StartQueue => return self.start_queue(cx),
            Command::StopQueue if self.queued => {
                self.queued = false;
                Reason::QueueStopped
            }
            _ => self.direct(cx, command)?,
        };
        self.reply(reason, Status(0));
        Ok(())
    }
}
