//! Boot: check the loader's work, publish the interface.

use super::{Global, Group, Layout, Mcu, State, at};
use crate::{
    Injection, SectionFault, Violation,
    cache::Unit,
    chip::Chip,
    image::{Image, Section, flags},
};
use hw::BusAddr;
use mali_csf::{
    iface::{
        CSF_GROUP_CONTROL_OFFSET, CSF_MCU_SHARED_REGION_START, CSF_STREAM_CONTROL_OFFSET, CSG_ACK,
        CsgReq, GLB_ACK, GLB_GROUP_NUM, GLB_GROUP_STRIDE, GLB_INPUT_VA, GLB_OUTPUT_VA, GLB_REQ,
        GLB_VERSION, GROUP_INPUT_VA, GROUP_OUTPUT_VA, GROUP_PROTM_SUSPEND_SIZE, GROUP_STREAM_NUM,
        GROUP_STREAM_STRIDE, GROUP_SUSPEND_SIZE, GlbReq, GlbVersion, STREAM_FEATURES,
        STREAM_INPUT_VA, STREAM_OUTPUT_VA, StreamFeatures,
    },
    regs::JobIrq,
};
use sim::Ctx;

impl Mcu {
    pub(super) fn boot(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let now = cx.now();
        for (pa, len) in core::mem::take(&mut chip.freed) {
            if let Some((slot, pa)) = chip.mmu.reaches(cx, pa, len) {
                chip.note(Violation::FreedWhileMapped { slot, pa });
            }
        }
        let image = Image::parse(&chip.cfg.firmware).expect("the configured image is valid");
        for section in &image.sections {
            if section.flags & flags::PROTECTED != 0 {
                continue;
            }
            if let Err((va, why)) = self.check_section(chip, cx, section) {
                chip.note(Violation::FirmwareSection { va, why });
                self.state = State::Booting(None);
                if why == SectionFault::Unmapped {
                    // The access that finds out. It raises the page fault.
                    let _ = chip.read(cx, 0, Unit::Mcu, va.into(), &mut [0]);
                }
                return;
            }
        }
        self.read_layout(chip, cx);
        let (input, output) = self.layout.global;
        let cold = !core::mem::replace(&mut self.warm, false);
        if cold {
            Self::dirty_data(chip, cx, &image);
        }
        self.groups = (0..self.layout.groups.len())
            .map(|_| Group::default())
            .collect();
        self.global = Global::default();
        (self.idle_since, self.idle_told) = (None, false);
        self.enter(chip, now, State::Running);
        if GlbReq(Self::read32(chip, cx, at(input, GLB_REQ))).is_set(GlbReq::HALT) {
            // Still told to halt.
            self.halt(chip, cx);
            return;
        }
        if chip.has(Injection::SilentBoot) {
            self.state = State::Booting(None);
            return;
        }
        self.publish(chip, cx, GlbVersion(image.version));
        self.find_slots_empty(chip, cx);
        // Levels start low, and the timers are forgotten.
        let levels = GlbReq::IDLE_ENABLE.mask() | GlbReq::COUNTER_ENABLE.mask();
        let ack = Self::glance(chip, cx, at(output, GLB_ACK)) & !levels;
        Self::write32(chip, cx, at(output, GLB_ACK), ack);
        self.boots += 1;
        chip.job.raise(now, JobIrq::GLOBAL_IF.mask());
    }

    /// Compare what the MCU sees with what a loader should have put there.
    fn check_section(
        &self,
        chip: &mut Chip,
        cx: &mut Ctx,
        s: &Section,
    ) -> Result<(), (u32, SectionFault)> {
        let cached = s.flags & flags::CACHE_MASK == flags::CACHED;
        let kept = self.warm && s.flags & flags::WRITE != 0;
        let zeroed = s.flags & flags::ZERO != 0;
        for va in (s.start..s.end).step_by(0x1000) {
            let bad = |why| Err((va, why));
            let Some(t) = chip.mmu.look(cx, &chip.cfg, 0, va.into()) else {
                return bad(SectionFault::Unmapped);
            };
            if t.cached && !cached {
                return bad(SectionFault::Cacheability);
            }
            let write = s.flags & flags::WRITE != 0;
            let exec = s.flags & flags::EXEC != 0;
            if write && !t.writable || exec && !t.exec {
                return bad(SectionFault::Permission);
            }
            if cx.unclean(BusAddr(t.pa), 0x1000) {
                return bad(SectionFault::Unclean);
            }
            let mut page = vec![0; 0x1000];
            if chip.read(cx, 0, Unit::Mcu, va.into(), &mut page).is_err() {
                return bad(SectionFault::Unmapped);
            }
            let from = ((va - s.start) as usize).min(s.data.len());
            let data = &s.data[from..s.data.len().min(from + 0x1000)];
            let tail = &page[data.len()..];
            let good = page.starts_with(data) && (!zeroed || tail.iter().all(|b| *b == 0));
            if !kept && !good {
                return bad(SectionFault::Content);
            }
        }
        Ok(())
    }

    /// Firmware changes its data as it runs. Only a reload, or an orderly
    /// halt, makes it bootable again.
    fn dirty_data(chip: &mut Chip, cx: &mut Ctx, image: &Image) {
        let own = flags::WRITE | flags::SHARED | flags::PROTECTED;
        let data = image
            .sections
            .iter()
            .find(|s| s.flags & own == flags::WRITE);
        let Some(section) = data else { return };
        if let Some(t) = chip.mmu.look(cx, &chip.cfg, 0, section.start.into()) {
            let v = cx.read_u32_le(BusAddr(t.pa));
            cx.write_u32_le(BusAddr(t.pa), !v);
        }
    }

    fn read_layout(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        let base = CSF_MCU_SHARED_REGION_START;
        let mut get = |va: u32| Self::read32(chip, cx, va);
        let mut groups = Vec::new();
        let (count, stride) = (
            get(at(base, GLB_GROUP_NUM)),
            get(at(base, GLB_GROUP_STRIDE)),
        );
        for g in 0..count {
            let control = base + CSF_GROUP_CONTROL_OFFSET as u32 + g * stride;
            let blocks = (
                get(at(control, GROUP_INPUT_VA)),
                get(at(control, GROUP_OUTPUT_VA)),
            );
            let stride = get(at(control, GROUP_STREAM_STRIDE));
            let streams = (0..get(at(control, GROUP_STREAM_NUM)))
                .map(|q| {
                    let stream = control + CSF_STREAM_CONTROL_OFFSET as u32 + q * stride;
                    (
                        get(at(stream, STREAM_INPUT_VA)),
                        get(at(stream, STREAM_OUTPUT_VA)),
                    )
                })
                .collect();
            groups.push((blocks, streams));
        }
        let global = (get(at(base, GLB_INPUT_VA)), get(at(base, GLB_OUTPUT_VA)));
        self.layout = Layout { global, groups };
    }

    /// Fill in what the image leaves zero.
    fn publish(&self, chip: &mut Chip, cx: &mut Ctx, version: GlbVersion) {
        let base = CSF_MCU_SHARED_REGION_START;
        let features = StreamFeatures(0)
            .with(
                StreamFeatures::WORK_REGISTERS,
                u32::from(chip.cfg.work_registers) - 1,
            )
            .with(StreamFeatures::SCOREBOARDS, chip.cfg.scoreboards.into())
            .with(StreamFeatures::COMPUTE, 1)
            .with(StreamFeatures::FRAGMENT, 1)
            .with(StreamFeatures::TILER, 1);
        let group_stride = Self::read32(chip, cx, at(base, GLB_GROUP_STRIDE));
        let sizes = (chip.cfg.suspend_size, chip.cfg.protm_suspend_size);
        for (g, (_, streams)) in self.layout.groups.iter().enumerate() {
            let control = base + CSF_GROUP_CONTROL_OFFSET as u32 + g as u32 * group_stride;
            Self::write32(chip, cx, at(control, GROUP_SUSPEND_SIZE), sizes.0);
            Self::write32(chip, cx, at(control, GROUP_PROTM_SUSPEND_SIZE), sizes.1);
            let stride = Self::read32(chip, cx, at(control, GROUP_STREAM_STRIDE));
            for q in 0..streams.len() as u32 {
                let stream = control + CSF_STREAM_CONTROL_OFFSET as u32 + q * stride;
                Self::write32(chip, cx, at(stream, STREAM_FEATURES), features.raw());
            }
        }
        Self::write32(chip, cx, at(base, GLB_VERSION), version.raw());
    }

    /// After a halt the acknowledged states are still there. No group is.
    fn find_slots_empty(&mut self, chip: &mut Chip, cx: &mut Ctx) {
        for g in 0..self.groups.len() {
            let output = self.layout.groups[g].0.1;
            let ack = CsgReq(Self::glance(chip, cx, at(output, CSG_ACK)));
            self.groups[g].state = ack.get(CsgReq::STATE);
            if self.groups[g].on_slot() {
                self.groups[g].state = CsgReq::STATE_TERMINATE;
                self.write_state(chip, cx, g, CsgReq::STATE_TERMINATE);
            }
        }
    }
}
