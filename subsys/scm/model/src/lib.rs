//! Scripted command transport for secure service clients.
#![forbid(unsafe_code)]
pub mod aperture;
pub mod display;
pub mod endpoint;
pub mod gic;
use hw::BusAddr;
use scm::{Reply, Request, Scm, memory::Region};
use sim::Bus;
use std::collections::VecDeque;
/// Records calls. With an empty script a command succeeds with zeroes.
#[derive(Default)]
pub struct Model {
    /// All issued commands in order.
    pub calls: Vec<Request>,
    /// Pending results.
    pub replies: VecDeque<Result<Reply, hw::Kind>>,
    gone: bool,
}
impl Model {
    /// Queue a response with only the first word set.
    pub fn status(&mut self, value: u64) {
        self.replies.push_back(Ok(Reply([value, 0, 0])));
    }
    /// Simulate loss of the monitor.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
}
impl Scm for Model {
    type Error = hw::Kind;
    fn call<H: hw::Hal + ?Sized>(
        &mut self,
        _: &H,
        r: &Request,
    ) -> impl core::future::Future<Output = Result<Reply, hw::Kind>> {
        self.calls.push(*r);
        core::future::ready(if self.gone {
            Err(hw::Kind::Gone)
        } else {
            self.replies.pop_front().unwrap_or(Ok(Reply::default()))
        })
    }
}

/// VM assignment decoded from DMA.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Assignment {
    /// Physical range.
    pub region: Region,
    /// Source VM mask.
    pub owners: u64,
    /// Target VM IDs and permissions.
    pub grants: Vec<(u32, u32)>,
}
impl Assignment {
    /// Decode a single-region assignment from the device's view of DMA.
    /// Asserts the command, argument sizes and legal source list.
    #[must_use]
    pub fn read(bus: &Bus, request: &Request) -> Self {
        assert_eq!(request.words()[1], 16);
        Self::batch(bus, request).pop().unwrap()
    }
    /// Decode every region in an assignment. Assert the argument kinds,
    /// reserved fields, context metadata and complete VM lists.
    #[must_use]
    pub fn batch(bus: &Bus, request: &Request) -> Vec<Self> {
        assert_eq!(request.command, scm::service::ASSIGN);
        assert_eq!(request.arginfo(), 0x1117);
        assert_eq!(request.words()[6], 0);
        let args = request.words();
        assert_eq!(request.count(), 7);
        assert!(args[1] != 0 && args[1].is_multiple_of(16));
        assert!((4..=64 * 4).contains(&args[3]) && args[3].is_multiple_of(4));
        assert!((24..=64 * 24).contains(&args[5]) && args[5].is_multiple_of(24));
        let mut owners = 0;
        for i in (0..args[3]).step_by(4) {
            let source = bus.read_u32_le(BusAddr(args[2] + i));
            assert!(source < 64);
            assert_eq!(owners & (1 << source), 0);
            owners |= 1 << source;
        }
        let mut targets = 0u64;
        let grants: Vec<_> = (0..args[5])
            .step_by(24)
            .map(|i| {
                let dest = bus.read_u32_le(BusAddr(args[4] + i));
                let perm = bus.read_u32_le(BusAddr(args[4] + i + 4));
                assert!(dest < 64 && (1..=7).contains(&perm));
                assert_eq!(targets & (1 << dest), 0);
                targets |= 1 << dest;
                assert_eq!(bus.read_u64_le(BusAddr(args[4] + i + 8)), 0);
                assert_eq!(bus.read_u64_le(BusAddr(args[4] + i + 16)), 0);
                (dest, perm)
            })
            .collect();
        (0..args[1])
            .step_by(16)
            .map(|i| {
                let region = Region {
                    base: bus.read_u64_le(BusAddr(args[0] + i)),
                    size: bus.read_u64_le(BusAddr(args[0] + i + 8)),
                };
                assert!(region.end().is_some());
                Self {
                    region,
                    owners,
                    grants: grants.clone(),
                }
            })
            .collect()
    }
}
