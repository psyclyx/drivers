//! Validate assignments and phase order before changing a channel.
use crate::{Config, Invalid, Result};
use hw::{DmaBuffer, Mmio};
use qcom_gsi::{ChannelKind, Group, QueueState};

/// Snapshot of the event order and channel-to-event binding. No
/// addresses or descriptors are copied into the controller.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) struct Plan {
    pub channels: u32,
    pub events: u32,
    pub consumers: u64,
    pub coalescing: u64,
    pub rx: u8,
    pub total: u8,
    order: [u8; 32],
    binding: [u8; 32],
}

impl Plan {
    fn add(&mut self, channel: u8, event: u8) -> Result<()> {
        if channel >= 32 || event >= 32 || self.channels & (1 << channel) != 0 {
            return Err(Invalid::Channel.into());
        }
        self.channels |= 1 << channel;
        self.binding[usize::from(channel)] = event;
        Ok(())
    }
    fn push(&mut self, event: u8, producer: bool, coal: u64) -> Result<()> {
        if event >= 32 || self.total >= 32 || self.events & (1 << event) != 0 {
            return Err(Invalid::Channel.into());
        }
        if !producer {
            if self.rx != self.total || coal != 0 && self.total != 0 {
                return Err(Invalid::Direction.into());
            }
            self.rx += 1;
        }
        self.coalescing |= coal;
        self.events |= 1 << event;
        self.order[usize::from(self.total)] = event;
        self.total += 1;
        Ok(())
    }
    pub(super) fn new<M: Mmio, D: DmaBuffer>(
        config: &Config<'_>,
        groups: &[Group<'_, '_, M, D>],
    ) -> Result<Self> {
        let mut plan = Self::default();
        let mut commands = false;
        for group in groups {
            let event = group.event().id;
            let producer = group
                .members()
                .next()
                .ok_or(Invalid::Channel)?
                .kind
                .producer();
            let mut coal = 0;
            for channel in group.members() {
                let pipe = config
                    .pipes
                    .iter()
                    .find(|p| p.ee() == 0 && !p.bridged() && p.channel == channel.id)
                    .ok_or(Invalid::Channel)?;
                if channel.kind.producer() != producer || pipe.transmit() != producer {
                    return Err(Invalid::Direction.into());
                }
                if (pipe.id == config.command) != (channel.kind == ChannelKind::Command)
                    || pipe.id == config.lan && channel.kind != ChannelKind::Receive
                {
                    return Err(Invalid::Channel.into());
                }
                plan.add(channel.id, event)?;
                commands |= channel.kind == ChannelKind::Command;
                if !producer {
                    plan.consumers |= pipe.wide();
                }
                if channel.kind.coalesces() {
                    coal |= pipe.wide();
                }
            }
            plan.push(event, producer, coal)?;
        }
        if !commands || plan.consumers & (1 << (config.lan & 63)) == 0 {
            return Err(Invalid::Channel.into());
        }
        Ok(plan)
    }
    pub(super) fn states<M: Mmio, D: DmaBuffer>(
        &self,
        groups: &[Group<'_, '_, M, D>],
        paused: u8,
        started: u8,
        resuming: bool,
    ) -> Result<()> {
        if groups.len() != usize::from(self.total) || paused > self.total || started > paused {
            return Err(Invalid::State.into());
        }
        for (i, group) in groups.iter().enumerate() {
            if !allowed(i as u8, paused, started, resuming, group.state()) {
                return Err(Invalid::State.into());
            }
        }
        Ok(())
    }
}
fn allowed(index: u8, paused: u8, started: u8, resuming: bool, state: QueueState) -> bool {
    if index < started {
        return state == QueueState::Running;
    }
    if index < paused {
        return state == QueueState::Paused
            || resuming && index == started && state == QueueState::Starting;
    }
    state == QueueState::Running || !resuming && index == paused && state == QueueState::Pausing
}

#[cfg(kani)]
#[kani::proof]
fn one_owner() {
    let mut p = Plan::default();
    let id = kani::any();
    let event = kani::any();
    if p.add(id, event).is_ok() {
        assert!(id < 32 && event < 32);
        assert_eq!(p.channels, 1 << id);
        assert!(p.add(id, kani::any()).is_err());
        assert_eq!(p.binding[usize::from(id)], event);
    }
}
#[cfg(kani)]
#[kani::proof]
fn retained_order() {
    let mut plan = Plan::default();
    let first = kani::any();
    let second = kani::any();
    let tx = kani::any();
    if plan.push(first, tx, 0).is_ok() {
        assert!(plan.push(second, false, 2).is_err());
        if plan.push(second, false, 0).is_ok() {
            assert!(!tx && first != second);
            assert_eq!(plan.rx, 2);
            assert_eq!(plan.order[1], second);
        }
    }
}
#[cfg(kani)]
#[kani::proof]
fn resume_prefix() {
    let i = kani::any();
    let n = kani::any();
    let active = kani::any();
    kani::assume(active <= n);
    assert_eq!(
        allowed(i, n, active, true, QueueState::Starting),
        i == active && i < n
    );
    assert_eq!(
        allowed(i, n, active, true, QueueState::Paused),
        i >= active && i < n
    );
    assert_eq!(allowed(i, n, 0, false, QueueState::Pausing), i == n);
}
