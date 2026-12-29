//! The embedding kernel chooses callable services and callback signatures.
//! linux: qcomtee_object_get_service, qcomtee_get_qtee_feature_list.
use crate::{Error, Invalid, Result, error::POLICY};
use core::time::Duration;
use hw::Bound;
use qtee::{Class, Counts, FEATURE_VERSION, Object, Operation};

/// Accepted class for one reference received from the trusted world.
/// A null reference is valid in either class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Received {
    /// An already exported local object.
    Local,
    /// A remote object whose allowed methods belong to the specified UID.
    Remote(u32),
}
/// Exact signature for an authorized kernel client or server operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Method<'a> {
    /// Non-reserved method number.
    pub operation: Operation,
    /// Input buffers, output buffers, input references and output references.
    pub counts: Counts,
    /// Received references in order. Outputs for trusted services,
    /// inputs for callbacks to kernel servers.
    pub received: &'a [Received],
}
/// Service class that may be opened by the kernel environment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Service<'a> {
    /// Firmware service identifier.
    pub uid: u32,
    /// Authorized method signatures, excluding reference management.
    pub methods: &'a [Method<'a>],
}
/// Server hosted by the kernel for this client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Server<'a> {
    /// Server number at or above [`Object::CALLBACK`].
    pub id: u16,
    /// Methods accepted from the trusted service.
    pub methods: &'a [Method<'a>],
}
/// Standard feature-version service.
pub const FEATURE: Service<'static> = Service {
    uid: FEATURE_VERSION,
    methods: &[Method {
        operation: Operation::VERSION,
        counts: Counts::packed(0x11),
        received: &[],
    }],
};
/// Bounded retry and optional kernel sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Minimum interval and total deadline after explicit rejections.
    pub busy: Bound,
    /// Largest permitted sleep callback. Zero disables this extension.
    pub sleep: Duration,
}
impl Timeouts {
    /// Downstream retry interval and callback profile.
    pub const LINUX: Self = Self {
        busy: scm::qtee::BUSY,
        sleep: Duration::ZERO,
    };
    /// SM8850 waits up to 200 rounds of 30 ms for a busy monitor.
    /// linux: drivers/firmware/qcom/si_core/qcom_scm_invoke.c.
    pub const SM8850: Self = Self {
        busy: Bound::new(hw::time::ms(200 * 30), hw::time::ms(30)),
        ..Self::LINUX
    };
}
/// Immutable kernel policy and buffer partition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Explicit set of permitted service classes.
    pub services: &'a [Service<'a>],
    /// Optional kernel callback servers.
    pub servers: &'a [Server<'a>],
    /// Byte offset of the outbound callback buffer.
    pub split: usize,
    /// Maximum callback and listener handoffs in one invocation.
    pub rounds: u16,
    /// Select the legacy direct invocation service.
    pub legacy: bool,
    /// Busy and sleep limits.
    pub timeouts: Timeouts,
}
impl Config<'static> {
    /// A feature-version client using a 4-KiB direct buffer. The caller
    /// chooses the round bound because the vendor loop has no finite cap.
    pub const fn kernel(rounds: u16) -> Self {
        Self {
            services: &[FEATURE],
            servers: &[],
            split: 4096,
            rounds,
            legacy: false,
            timeouts: Timeouts::LINUX,
        }
    }
}
impl<'a> Config<'a> {
    pub(crate) fn service(self, uid: u32) -> Result<Service<'a>> {
        self.services
            .iter()
            .find(|s| s.uid == uid)
            .copied()
            .ok_or(POLICY)
    }
    pub(crate) fn server(self, id: u16) -> Result<Server<'a>> {
        self.servers
            .iter()
            .find(|s| s.id == id)
            .copied()
            .ok_or(POLICY)
    }
    fn signatures(self, methods: &[Method<'_>], class: Class) -> Result<()> {
        for (i, m) in methods.iter().enumerate() {
            if m.operation.reference()
                || m.received.len() != m.counts.count(class)
                || methods[..i]
                    .iter()
                    .any(|prev| prev.operation == m.operation)
            {
                return Err(POLICY);
            }
            for r in m.received {
                if let Received::Remote(uid) = r {
                    self.service(*uid)?;
                }
            }
        }
        Ok(())
    }
    pub(crate) fn validate(self) -> Result<()> {
        if !self.timeouts.busy.limit.is_zero() && self.timeouts.busy.poll.is_zero() {
            return Err(Error::Invalid(Invalid::Config));
        }
        for (i, s) in self.services.iter().enumerate() {
            if s.uid == 0 || self.services[..i].iter().any(|other| other.uid == s.uid) {
                return Err(POLICY);
            }
            self.signatures(s.methods, Class::Returned)?;
        }
        for (i, s) in self.servers.iter().enumerate() {
            if s.id < Object::CALLBACK || self.servers[..i].iter().any(|other| other.id == s.id) {
                return Err(POLICY);
            }
            self.signatures(s.methods, Class::Object)?;
        }
        Ok(())
    }
}
