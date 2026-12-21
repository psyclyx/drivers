//! Synthetic persistent configuration store and segment acknowledgements.
use crate::{Engine, Events, refuse};
use qmi::{
    Message, ServiceResult,
    packed::Sequence,
    pdc as c,
    radio::{Empty, Octets},
};

/// Configuration service with one image and its selected identifier.
#[derive(Default)]
pub struct Configs {
    /// Uploaded bytes, synthetic inputs only.
    pub image: Vec<u8>,
    /// Loaded identifier.
    pub id: Vec<u8>,
    /// Currently selected image.
    pub selected: bool,
    /// Whether activation was requested.
    pub active: bool,
    /// Report a frame reset with the next segment.
    pub reset: bool,
    /// Corrupt the next reported remaining byte count.
    pub mismatch: bool,
    /// Service result of the next segment indication.
    pub error: u16,
    /// Return limits in the direct reply instead of an asynchronous report.
    pub inline: bool,
    kind: u32,
    total: u32,
}
impl Engine for Configs {
    type Client = qcom_modem::Configs;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        e: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst;
            c::Reset => |_| Empty,
            c::Register => |_| Empty,
            c::GetSelected => |v| {
                e.post(
                    c::Selection,
                    c::Selected {
                        result: 0,
                        token: v.token,
                        active: self.active.then_some(Octets(&self.id)),
                        pending: self.selected.then_some(Octets(&self.id)),
                    },
                )?;
                c::Token { token: v.token }
            },
            c::SetSelected => |v| {
                if self.id != v.config.id.0 || self.kind != v.config.kind {
                    return refuse(dst, msg.header, qmi::code::INVALID_ID);
                }
                self.selected = true;
                e.post(
                    c::SelectionDone,
                    c::Completion {
                        result: 0,
                        token: v.token,
                    },
                )?;
                c::Token { token: v.token }
            },
            c::ListConfigs => |v| {
                let entries = [c::Id {
                    kind: self.kind,
                    id: Octets(&self.id),
                }];
                let present = !self.id.is_empty() && v.kind.is_none_or(|k| k == self.kind);
                e.post(
                    c::Directory,
                    c::List {
                        result: 0,
                        token: v.token,
                        configs: Some(Sequence::new(if present { &entries } else { &[] })),
                    },
                )?;
                Empty
            },
            c::Delete => |v| {
                if self.active || v.kind != self.kind || v.id.is_some_and(|id| id.0 != self.id) {
                    return refuse(dst, msg.header, qmi::code::INCOMPATIBLE_STATE);
                }
                self.id.clear();
                self.image.clear();
                self.selected = false;
                e.post(
                    c::Deleted,
                    c::Completion {
                        result: 0,
                        token: v.token,
                    },
                )?;
                c::Token { token: v.token }
            },
            c::Load => |v| {
                if self.image.len() == self.total as usize
                    || self.id != v.frame.config.id.0
                    || self.kind != v.frame.config.kind
                {
                    v.frame.config.id.0.clone_into(&mut self.id);
                    self.kind = v.frame.config.kind;
                    self.image.clear();
                    self.total = v.frame.size;
                }
                if self.total != v.frame.size
                    || self.image.len() + v.frame.data.0.len() > self.total as usize
                {
                    return refuse(dst, msg.header, qmi::code::MALFORMED_MSG);
                }
                let result = core::mem::take(&mut self.error);
                let reset = core::mem::take(&mut self.reset);
                if reset {
                    self.image.clear();
                } else if result == 0 {
                    self.image.extend_from_slice(v.frame.data.0);
                }
                let received = self.image.len() as u32;
                let remaining =
                    (self.total - received) ^ u32::from(core::mem::take(&mut self.mismatch));
                e.post(
                    c::Loaded,
                    c::Progress {
                        result,
                        token: v.token,
                        received: Some(received),
                        remaining: Some(remaining),
                        reset: Some(u8::from(reset)),
                    },
                )?;
                c::Token { token: v.token }
            },
            c::Activate => |v| {
                if !self.selected {
                    return refuse(dst, msg.header, qmi::code::INCOMPATIBLE_STATE);
                }
                self.active = true;
                e.post(
                    c::Activated,
                    c::Completion {
                        result: 0,
                        token: v.token,
                    },
                )?;
                c::Token { token: v.token }
            },
            c::GetInfo => |v| {
                e.post(
                    c::Metadata,
                    c::Info {
                        result: 0,
                        token: v.token,
                        size: Some(self.image.len() as u32),
                        description: Some(Octets(b"sample")),
                        version: Some(1),
                    },
                )?;
                Empty
            },
            c::GetLimits => |v| {
                let token = v.token;
                let max = Some(1 << 32);
                let current = Some(self.image.len() as u64);
                if self.inline {
                    c::Limits {
                        token,
                        max,
                        current,
                    }
                } else {
                    e.post(
                        c::Storage,
                        c::Capacity {
                            result: 0,
                            token,
                            max,
                            current,
                        },
                    )?;
                    c::Limits {
                        token,
                        ..Default::default()
                    }
                }
            },
            c::GetDefaults => |v| {
                e.post(
                    c::DefaultInfo,
                    c::DefaultConfig {
                        result: 0,
                        token: v.token,
                        version: Some(1),
                        size: Some(32),
                        description: None,
                    },
                )?;
                c::Defaults {
                    token: v.token,
                    ..Default::default()
                }
            },
            c::Deactivate => |v| {
                self.active = false;
                e.post(
                    c::Deactivated,
                    c::Completion {
                        result: 0,
                        token: v.token,
                    },
                )?;
                c::Token { token: v.token }
            },
        )
    }
}
