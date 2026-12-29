//! Where the pieces of the firmware interface are.
//!
//! The control blocks at the start of the shared section say where every
//! input and output block lies. All of that is written by the firmware, so
//! [`discover`] checks each address before the driver uses it: inside the
//! shared section, aligned, and with no cache line written by both sides.
//! The last matters because the CPU's cache is not coherent: writing back a
//! line for one field would overwrite the firmware's newest value of its
//! neighbour. Real images keep the two sides on separate pages.
//!
//! linux: `panthor_fw_init_ifaces()`, `panthor_init_csg_iface()`,
//! `panthor_init_cs_iface()`, `iface_fw_to_cpu_addr()`; kbase
//! `parse_capabilities()`

use crate::iface::{self, GlbVersion, StreamFeatures};
use hw::Reg;

/// No two writers may share this many bytes. The largest line an arm64
/// system may have. linux: `ARCH_DMA_MINALIGN`
pub(crate) const LINE: u32 = 128;

/// Why the interface was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Broken {
    /// The firmware left the version zero: it did not come up.
    Version,
    /// Group count out of range.
    Groups(u32),
    /// Queue count out of range.
    Queues(u32),
    /// A block outside the shared section, or misaligned.
    Address(u32),
    /// A cache line that both sides write.
    SharedLine(u32),
    /// Groups or queues that differ from each other.
    Uneven,
    /// Suspend buffers that do not fit the MCU's shared range.
    SuspendSize(u32),
}

/// Offsets of the two blocks of one interface, from the shared section's
/// start.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Blocks {
    /// Written by the host.
    pub input: u32,
    /// Written by the firmware.
    pub output: u32,
}

/// The interface, for up to `N` groups of up to `Q` queues. A firmware
/// with more has the rest left alone.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout<const N: usize, const Q: usize> {
    /// Interface version.
    pub version: GlbVersion,
    /// Group slots this driver uses.
    pub groups: u8,
    /// Queues per group this driver uses.
    pub queues: u8,
    /// What every queue can do.
    pub features: StreamFeatures,
    /// Bytes of a suspend buffer.
    pub suspend_size: u32,
    pub(crate) glb: Blocks,
    pub(crate) csg: [Blocks; N],
    pub(crate) cs: [[Blocks; Q]; N],
}

/// Bytes of each block this driver touches.
pub(crate) const GLB: (u32, u32) = (0x98, 0x28);
pub(crate) const CSG: (u32, u32) = (0x68, 0x20);
pub(crate) const CS: (u32, u32) = (0x58, 0xd8);
/// More than any plausible saved state, and small enough that every group
/// slot's fits the shared range.
const MAX_SUSPEND: u32 = 8 << 20;

const fn within(at: u32, len: u32, size: u32) -> bool {
    match at.checked_add(len) {
        Some(end) => end <= size,
        None => false,
    }
}

/// Turn an MCU address into an offset, checked.
const fn offset(va: u32, len: u32, size: u32) -> Result<u32, Broken> {
    let at = va.wrapping_sub(iface::CSF_MCU_SHARED_REGION_START);
    if va >= iface::CSF_MCU_SHARED_REGION_START && at.is_multiple_of(8) && within(at, len, size) {
        Ok(at)
    } else {
        Err(Broken::Address(va))
    }
}

/// The control words at `at`, which must lie in the section.
struct Control<'a, F> {
    read: &'a F,
    at: u32,
}

impl<F: Fn(u32) -> u32> Control<'_, F> {
    fn get<T: hw::bits::Register<Raw = u32>>(&self, reg: Reg<T>) -> T {
        T::from_raw((self.read)(self.at + reg.offset as u32))
    }
}

fn blocks(input: u32, output: u32, len: (u32, u32), size: u32) -> Result<Blocks, Broken> {
    Ok(Blocks {
        input: offset(input, len.0, size)?,
        output: offset(output, len.1, size)?,
    })
}

const fn lines_meet(a: (u32, u32), b: (u32, u32)) -> bool {
    let (first, last) = (a.0 / LINE, (a.0 + a.1 - 1) / LINE);
    let (from, to) = (b.0 / LINE, (b.0 + b.1 - 1) / LINE);
    first <= to && from <= last
}

/// Read and check the interface of a shared section of `size` bytes.
/// `read` returns the word at an offset, a multiple of four below `size`.
pub(crate) fn discover<const N: usize, const Q: usize>(
    size: u32,
    read: impl Fn(u32) -> u32,
) -> Result<Layout<N, Q>, Broken> {
    let layout = locate(size, read)?;
    separate(&layout)?;
    Ok(layout)
}

/// Find every block; each lies in the section and is aligned.
pub(crate) fn locate<const N: usize, const Q: usize>(
    size: u32,
    read: impl Fn(u32) -> u32,
) -> Result<Layout<N, Q>, Broken> {
    const { assert!(N > 0 && N <= iface::MAX_CSGS && Q > 0 && Q <= iface::MAX_CS_PER_CSG) };
    let start = iface::CSF_MCU_SHARED_REGION_START;
    let control = |at: u32, len: u32| {
        if at.is_multiple_of(4) && within(at, len, size) {
            Ok(Control { read: &read, at })
        } else {
            Err(Broken::Address(start.wrapping_add(at)))
        }
    };
    let glb = control(0, 0x20)?;
    let version = glb.get(iface::GLB_VERSION);
    if version.raw() == 0 {
        return Err(Broken::Version);
    }
    let groups = glb.get(iface::GLB_GROUP_NUM);
    if groups < iface::MIN_CSGS as u32 || groups > iface::MAX_CSGS as u32 {
        return Err(Broken::Groups(groups));
    }
    let stride = glb.get(iface::GLB_GROUP_STRIDE);
    let mut out = Layout {
        version,
        groups: groups.min(N as u32) as u8,
        queues: 0,
        features: StreamFeatures(0),
        suspend_size: 0,
        glb: blocks(
            glb.get(iface::GLB_INPUT_VA),
            glb.get(iface::GLB_OUTPUT_VA),
            GLB,
            size,
        )?,
        csg: [Blocks::default(); N],
        cs: [[Blocks::default(); Q]; N],
    };
    let mut first = None;
    for g in 0..u32::from(out.groups) {
        let at = stride
            .checked_mul(g)
            .and_then(|o| o.checked_add(iface::CSF_GROUP_CONTROL_OFFSET as u32))
            .ok_or(Broken::Address(stride))?;
        let csg = control(at, 0x1c)?;
        let queues = csg.get(iface::GROUP_STREAM_NUM);
        if queues < iface::MIN_CS_PER_CSG as u32 || queues > iface::MAX_CS_PER_CSG as u32 {
            return Err(Broken::Queues(queues));
        }
        let same = (
            csg.get(iface::GROUP_FEATURES),
            csg.get(iface::GROUP_SUSPEND_SIZE),
            csg.get(iface::GROUP_PROTM_SUSPEND_SIZE),
            queues,
        );
        if *first.get_or_insert(same) != same {
            return Err(Broken::Uneven);
        }
        out.queues = queues.min(Q as u32) as u8;
        out.suspend_size = same.1;
        out.csg[g as usize] = blocks(
            csg.get(iface::GROUP_INPUT_VA),
            csg.get(iface::GROUP_OUTPUT_VA),
            CSG,
            size,
        )?;
        let stride = csg.get(iface::GROUP_STREAM_STRIDE);
        for s in 0..u32::from(out.queues) {
            let at = stride
                .checked_mul(s)
                .and_then(|o| o.checked_add(at + iface::CSF_STREAM_CONTROL_OFFSET as u32))
                .ok_or(Broken::Address(stride))?;
            let cs = control(at, 0xc)?;
            let features = cs.get(iface::STREAM_FEATURES);
            if g == 0 && s == 0 {
                out.features = features;
            } else if out.features != features {
                return Err(Broken::Uneven);
            }
            out.cs[g as usize][s as usize] = blocks(
                cs.get(iface::STREAM_INPUT_VA),
                cs.get(iface::STREAM_OUTPUT_VA),
                CS,
                size,
            )?;
        }
    }
    if out.suspend_size == 0 || out.suspend_size > MAX_SUSPEND {
        return Err(Broken::SuspendSize(out.suspend_size));
    }
    Ok(out)
}

/// No line is written by the host and by the firmware.
pub(crate) fn separate<const N: usize, const Q: usize>(l: &Layout<N, Q>) -> Result<(), Broken> {
    let used = || {
        let groups = &l.csg[..l.groups.into()];
        let queues = l.cs[..l.groups.into()]
            .iter()
            .flat_map(|q| &q[..l.queues.into()]);
        core::iter::once((l.glb, GLB))
            .chain(groups.iter().map(|b| (*b, CSG)))
            .chain(queues.map(|b| (*b, CS)))
    };
    for (host, len) in used() {
        let host = (host.input, len.0);
        // The control blocks are the firmware's too, and start the section.
        if host.0 < iface::CSF_GROUP_CONTROL_OFFSET as u32 {
            return Err(Broken::SharedLine(host.0));
        }
        if used().any(|(fw, len)| lines_meet(host, (fw.output, len.1))) {
            return Err(Broken::SharedLine(host.0));
        }
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// The layout of a public 11.8 image, with what the firmware fills in.
    pub(crate) fn sample() -> Vec<u32> {
        let mut w = std::vec![0u32; 0x1_0000 / 4];
        let start = iface::CSF_MCU_SHARED_REGION_START;
        let mut set = |at: u32, v: u32| w[at as usize / 4] = v;
        set(0x00, 0x0208_0000);
        set(0x08, start + 0x2000);
        set(0x0c, start + 0x6000);
        set(0x10, 8);
        set(0x14, 0xa0);
        for g in 0..8 {
            let at = 0x1000 + g * 0xa0;
            set(at + 0x04, start + 0x3000 + g * 0x80);
            set(at + 0x08, start + 0x7000 + g * 0x40);
            set(at + 0x0c, 0x1_0000);
            set(at + 0x10, 0x1_0000);
            set(at + 0x14, 8);
            set(at + 0x18, 0xc);
            for s in 0..8 {
                let n = g * 8 + s;
                set(at + 0x40 + s * 0xc, 0x7_085f);
                set(at + 0x44 + s * 0xc, start + 0x3400 + n * 0x80);
                set(at + 0x48 + s * 0xc, start + 0x7200 + n * 0x100);
            }
        }
        w
    }

    fn look(w: &[u32]) -> Result<Layout<8, 8>, Broken> {
        discover(w.len() as u32 * 4, |at| w[at as usize / 4])
    }

    #[test]
    fn a_real_layout_is_accepted() {
        let l = look(&sample()).unwrap();
        assert_eq!((l.groups, l.queues), (8, 8));
        assert_eq!(l.suspend_size, 0x1_0000);
        assert_eq!(l.features.get(StreamFeatures::WORK_REGISTERS), 0x5f);
        assert_eq!(l.cs[7][7].output, 0x7200 + 63 * 0x100);
        // Less room than the firmware offers is fine.
        let w = sample();
        let small = discover::<3, 2>(0x1_0000, |at| w[at as usize / 4]).unwrap();
        assert_eq!((small.groups, small.queues), (3, 2));
    }

    #[test]
    fn broken_layouts_are_refused() {
        let with = |at: usize, v: u32| {
            let mut w = sample();
            w[at / 4] = v;
            look(&w)
        };
        assert_eq!(with(0, 0), Err(Broken::Version));
        for n in [0, 2, 32, u32::MAX] {
            assert_eq!(with(0x10, n), Err(Broken::Groups(n)));
        }
        assert_eq!(with(0x1014, 7), Err(Broken::Queues(7)));
        assert_eq!(with(0x1014, 33), Err(Broken::Queues(33)));
        assert_eq!(with(0x10a0 + 0x0c, 0x2_0000), Err(Broken::Uneven));
        for va in [0, 0x0400_fff8, 0x0401_0000, 0x0400_2004, u32::MAX] {
            assert_eq!(with(0x08, va), Err(Broken::Address(va)));
        }
        assert!(matches!(with(0x14, u32::MAX), Err(Broken::Address(_))));
        // Host blocks next to firmware blocks, and over the control blocks.
        let near = iface::CSF_MCU_SHARED_REGION_START + 0x7020;
        assert_eq!(with(0x1004, near), Err(Broken::SharedLine(0x7020)));
        let over = iface::CSF_MCU_SHARED_REGION_START + 0x100;
        assert_eq!(with(0x1004, over), Err(Broken::SharedLine(0x100)));
    }

    proptest! {
        /// Whatever the firmware writes, nothing outside the section is read,
        /// and an accepted layout stays inside it.
        #[test]
        fn never_leaves_the_section(
            pages in 2u32..17,
            changes in prop::collection::vec((0usize..0x700, any::<u32>(), 0u8..3), 0..6),
        ) {
            let size = pages * 0x1000;
            let mut w = sample();
            for (i, v, kind) in changes {
                let v = match kind {
                    0 => v,
                    1 => iface::CSF_MCU_SHARED_REGION_START + (v & 0x1_fffc),
                    _ => v & 0xff,
                };
                w[i] = v;
            }
            let found = discover::<8, 8>(size, |at| {
                assert!(at % 4 == 0 && at < size);
                w[at as usize / 4]
            });
            if let Ok(l) = found {
                for g in 0..l.groups as usize {
                    prop_assert!(l.csg[g].input + CSG.0 <= size);
                    prop_assert!(l.csg[g].output + CSG.1 <= size);
                    for c in &l.cs[g][..l.queues as usize] {
                        prop_assert!(c.input + CS.0 <= size && c.output + CS.1 <= size);
                    }
                }
            }
        }
    }
}
