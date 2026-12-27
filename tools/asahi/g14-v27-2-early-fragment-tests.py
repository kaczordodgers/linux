#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for G14 firmware 27.2 early second-render fragment publication and recovery.

Extracts and compiles the production G14 27.2 render publication, retirement, recovery,
barrier encoding, and teardown code directly from:
  - drivers/gpu/drm/asahi/g14_v27_2.rs
  - drivers/gpu/drm/asahi/g14_v27_2_render.rs
  - drivers/gpu/drm/asahi/g14_v27_2_abi.rs
  - drivers/gpu/drm/asahi/g16/recovery/logic.rs

Covers order, barrier wire words, retirement, coalesced-notification recheck, fault in
the first render while the second is published (same-round drain, barrier stall into a
second recovery round naming either the own target or predecessor wait target, second
tiler fault while first fragment runs, and unrecognized-stamp fail-stop), and teardown
(stop and sleep_prepare). Also recovery with the parameter off and the timer-only control.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'


def extract_item(source, signature, attributes=False):
    assert source.count(signature) == 1, (
        f'expected 1 occurrence of {signature!r}, got {source.count(signature)}'
    )
    sig_start = source.index(signature)
    start = sig_start
    if attributes:
        while True:
            line = source.rfind('\n', 0, start - 1) + 1
            stripped = source[line:start].strip()
            if not (stripped.startswith('#[') or stripped.startswith('///') or stripped.startswith('//')):
                break
            start = line
    begin = source.index('{', sig_start)
    depth, end = 1, begin + 1
    while depth:
        ch = source[end]
        if ch == '{':
            depth += 1
        elif ch == '}':
            depth -= 1
        end += 1
    return source[start:end]


def extract_line(source, prefix):
    matches = [ln for ln in source.splitlines() if ln.strip().startswith(prefix)]
    assert len(matches) == 1, f'expected 1 line starting with {prefix!r}, got {len(matches)}'
    return matches[0]


def build_harness(mutation=None):
    g14_src = (ASAHI / 'g14_v27_2.rs').read_text()
    render_src = (ASAHI / 'g14_v27_2_render.rs').read_text()
    abi_src = (ASAHI / 'g14_v27_2_abi.rs').read_text()
    logic_src = (ASAHI / 'g16/recovery/logic.rs').read_text()

    g14_consts = '\n'.join([
        extract_line(g14_src, 'const EP_DOORBELL:'),
        extract_line(g14_src, 'const COMMAND_TIMEOUT_MS:'),
        extract_line(g14_src, 'const STOP_DRAIN_MS:'),
        extract_line(g14_src, 'const RETIRE_WAIT_US:'),
        extract_line(g14_src, 'const RESOURCE_RETRY_MS:'),
        extract_line(g14_src, 'const PHASE1_WAIT_MS:'),
        extract_line(g14_src, 'const HANDSHAKE_MS:'),
        extract_line(g14_src, 'const RECOVERY_DRAIN_MS:'),
        extract_line(g14_src, 'const FURTHER_RECOVERIES:'),
        extract_line(g14_src, 'const EVENT_HISTORY:'),
        extract_line(g14_src, 'const RECOVERY_BUDGET_MS:'),
        extract_line(g14_src, 'const RENDER_DATA_MASTERS:'),
    ])
    helpers = '\n'.join([
        extract_item(g14_src, 'fn vm_failed(packet: &Packet) -> bool {'),
        extract_item(g14_src, 'fn latch_guilty(packet: &Packet, error: Error) {'),
        extract_item(g14_src, 'struct FirmwareWait {'),
        extract_item(g14_src, 'impl FirmwareWait {'),
        extract_item(g14_src, 'enum FragmentFlight {', attributes=True),
        extract_item(g14_src, 'enum StoppedDrain {', attributes=True),
        extract_item(g14_src, 'struct Blamed {'),
        extract_item(g14_src, 'enum PublishError {'),
        extract_item(g14_src, 'impl From<Error> for PublishError {'),
        extract_item(g14_src, 'impl From<kernel::alloc::AllocError> for PublishError {'),
    ])

    render_barrier_code = '\n'.join([
        extract_line(render_src, 'pub(crate) const INITBUF_AT:'),
        extract_line(render_src, 'pub(crate) const OWN_BARRIER_AT:'),
        extract_line(render_src, 'pub(crate) const OWN_BARRIER_SIZE:'),
        extract_line(render_src, 'pub(crate) const FS_BARRIER_AT:'),
        extract_item(render_src, 'fn put32(b: &mut [u8], at: usize, v: u32) {'),
        extract_item(render_src, 'fn put64(b: &mut [u8], at: usize, v: u64) {'),
        extract_item(render_src, 'pub(crate) fn encode_barrier('),
        extract_item(render_src, 'pub(crate) fn encode_own_barrier('),
    ])

    abi_code = '\n'.join([
        extract_line(abi_src, 'pub(crate) const QUARANTINE_LIMIT:'),
        extract_line(abi_src, 'pub(crate) const USAGE_IDLE_NS:'),
        extract_line(abi_src, 'pub(crate) const PENDING_AGE_TURNS:'),
        extract_item(abi_src, 'pub(crate) enum QueueError {', attributes=True),
        extract_item(abi_src, 'pub(crate) fn queue_head('),
        extract_item(abi_src, 'pub(crate) fn render_cursor_reached('),
        extract_item(abi_src, 'pub(crate) const fn stopped_tiler('),
        extract_item(abi_src, 'pub(crate) struct SnapshotDetail {', attributes=True),
        extract_item(abi_src, 'pub(crate) const fn snapshot_detail('),
        extract_item(abi_src, 'pub(crate) enum Stopped {', attributes=True),
        extract_item(abi_src, 'pub(crate) struct Attribution {', attributes=True),
        extract_item(abi_src, 'impl Attribution {'),
        extract_item(abi_src, 'pub(crate) fn stopped_compute('),
        extract_item(abi_src, 'pub(crate) enum TimeoutAction {', attributes=True),
        extract_item(abi_src, 'pub(crate) const fn command_timeout_action('),
        extract_item(abi_src, 'pub(crate) fn compute_recheck_ns('),
        extract_item(abi_src, 'pub(crate) const fn new_round('),
        extract_item(abi_src, 'pub(crate) struct RecoveryLedger {', attributes=True),
        extract_item(abi_src, 'impl RecoveryLedger {'),
        extract_item(abi_src, 'pub(crate) const fn quarantine_fits('),
        extract_item(abi_src, 'pub(crate) const fn guard_releasable('),
        extract_item(abi_src, 'pub(crate) enum PoolAdmission {', attributes=True),
        extract_item(abi_src, 'pub(crate) const fn pool_admission('),
        extract_item(abi_src, 'pub(crate) const fn pending_rank('),
        extract_item(abi_src, 'pub(crate) const fn clpc_ceiling('),
        extract_item(abi_src, 'pub(crate) fn compute_tail_ready('),
    ])

    logic_code = '\n'.join([
        extract_line(logic_src, 'pub(crate) const WINDOW_NS:'),
        extract_line(logic_src, 'pub(crate) const WINDOW_LIMIT:'),
        extract_item(logic_src, 'pub(crate) enum RecoveryAction {', attributes=True),
        extract_item(logic_src, 'pub(crate) struct SnapshotEntry {', attributes=True),
        extract_item(logic_src, 'impl SnapshotEntry {'),
        extract_item(logic_src, 'pub(crate) fn action('),
        extract_item(logic_src, 'pub(crate) fn admit('),
    ])

    state_impl = extract_item(g14_src, 'impl State {\n    /// Stop publishing')
    rt_impl = extract_item(g14_src, 'impl Runtime {')
    rt_methods = {
        'healthy': extract_item(rt_impl, '    pub(crate) fn healthy(&self) -> bool {'),
        'submit': extract_item(rt_impl, '    pub(crate) fn submit(self: &Arc<Self>, packet: Arc<Packet>) -> Result {'),
        'withdraw': extract_item(rt_impl, '    pub(crate) fn withdraw(&self, packet: &Arc<Packet>) {'),
        'fail_all': extract_item(rt_impl, '    fn fail_all(&self, state: &mut State, error: Error) {'),
        'acknowledge': extract_item(rt_impl, '    fn acknowledge(&self, state: &mut State) {'),
        'free_slots': extract_item(rt_impl, '    fn free_slots(&self, state: &mut State, count: usize) -> Result<Option<[usize; 2]>> {'),
        'try_bind_vm': extract_item(rt_impl, '    fn try_bind_vm(&self, vm: &mmu::Vm) -> core::result::Result<mmu::VmBind, PublishError> {'),
        'handle_bind_busy': extract_item(rt_impl, '    fn handle_bind_busy(&self, state: &mut State, packet: &Arc<Packet>) -> bool {'),
        'handle_ring_busy': extract_item(rt_impl, '    fn handle_ring_busy(&self, state: &mut State, packet: &Arc<Packet>, paired: bool) -> bool {'),
        'early_second_fragment': extract_item(rt_impl, '    fn early_second_fragment() -> u32 {'),
        'pump': extract_item(rt_impl, '    fn pump(&self, state: &mut State) {'),
        'publish_compute': extract_item(rt_impl, '    fn publish_compute('),
        'publish_render': extract_item(rt_impl, '    fn publish_render('),
        'retire_slot': extract_item(rt_impl, '    fn retire_slot(&self, state: &mut State, slot: usize) {'),
        'retire_render': extract_item(rt_impl, '    fn retire_render(&self, state: &mut State) -> Result {'),
        'retire_render_head': extract_item(rt_impl, '    fn retire_render_head('),
        'fail_doomed': extract_item(rt_impl, '    fn fail_doomed('),
        'keep': extract_item(rt_impl, '    fn keep<T>('),
        'reserve_kept': extract_item(rt_impl, '    fn reserve_kept('),
        'blame': extract_item(rt_impl, '    fn blame('),
        'log_silent_hang': extract_item(rt_impl, '    fn log_silent_hang('),
        'log_render_recovery': extract_item(rt_impl, '    fn log_render_recovery('),
        'doomed_retired': extract_item(rt_impl, '    fn doomed_retired('),
        'wait_recovery': extract_item(rt_impl, '    fn wait_recovery('),
        'recover': extract_item(rt_impl, '    fn recover('),
        'advance': extract_item(rt_impl, '    fn advance(&self, state: &mut State) -> Result {'),
        'process_events': extract_item(rt_impl, '    fn process_events(&self, state: &mut State) -> Result {'),
        'service': extract_item(rt_impl, '    fn service(&self) {'),
        'service_locked': extract_item(rt_impl, '    fn service_locked(&self, state: &mut State) {'),
        'sleep_prepare': extract_item(rt_impl, '    pub(crate) fn sleep_prepare(&self, deep: bool) -> Result {'),
        'sleep_complete': extract_item(rt_impl, '    pub(crate) fn sleep_complete(&self) {'),
        'stop': extract_item(rt_impl, '    pub(crate) fn stop(&self) {'),
    }

    _old_ts = """        let user_timestamps = packet.render_timestamp_addresses(index);
        let mut timestamps = [[0; 2]; 2];
        for dm in [TILER, FRAGMENT] {
            if user_timestamps[dm] != [0; 2] {
                timestamps[dm] = g14_v27_2_abi::redirect_render_stamps(
                    user_timestamps[dm], state.render_stamps.take(slots[dm])?);
            }
        }
"""
    assert _old_ts in rt_methods['publish_render']
    rt_methods['publish_render'] = rt_methods['publish_render'].replace(
        _old_ts, '        let timestamps = packet.render_timestamp_addresses(index);\n', 1)
    _old_pub = """            if flight.doomed.is_none() {
                self.publish_render_stamps(state, &flight);
            }
"""
    assert _old_pub in rt_methods['retire_render_head']
    rt_methods['retire_render_head'] = rt_methods['retire_render_head'].replace(_old_pub, '', 1)

    if mutation == 'no-fs-barrier':
        old = '&fs_work[usize::from(early_predecessor.is_none())..]'
        assert old in rt_methods['publish_render']
        rt_methods['publish_render'] = rt_methods['publish_render'].replace(old, '&fs_work[1..]', 1)
    elif mutation == 'wait-all-doomed-renders':
        old = """            StoppedDrain::Render(targets) => {
                for dm in [TILER, FRAGMENT] {
                    if let Some(target) = targets[dm] {
                        if !state.root.render_retired(dm, target)? {
                            return Ok(false);
                        }
                    }
                }
                Ok(true)
            }"""
        assert old in rt_methods['doomed_retired']
        rt_methods['doomed_retired'] = rt_methods['doomed_retired'].replace(
            old,
            """            StoppedDrain::Render(_) => {
                for flight in state.rendering.iter().filter(|f| f.doomed.is_some()) {
                    if !state.root.render_retired(TILER, flight.tiler_target)? {
                        return Ok(false);
                    }
                    if let FragmentFlight::Published(target) = flight.fragment {
                        if !state.root.render_retired(FRAGMENT, target)? {
                            return Ok(false);
                        }
                    }
                }
                Ok(true)
            }""",
            1,
        )
    elif mutation == 'no-predecessor-stamp-match':
        old = """                                    && flight.predecessor_fragment_stamp
                                        .is_some_and(|prev| prev.raw() == entry.target)"""
        assert old in rt_methods['recover']
        rt_methods['recover'] = rt_methods['recover'].replace(old, '                                    && false', 1)
    elif mutation == 'early-with-user-timestamps':
        old = 'let early = if no_timestamps { Self::early_second_fragment() } else { 0 };'
        assert old in rt_methods['pump']
        rt_methods['pump'] = rt_methods['pump'].replace(
            old, 'let _ = no_timestamps; let early = Self::early_second_fragment();', 1
        )
    elif mutation == 'no-render-recheck':
        old1 = '        if recheck_live && self.healthy() {'
        old2 = '            && state.rendering.iter().any(|flight| flight.recheck)'
        assert old1 in rt_methods['publish_render'] and old2 in rt_methods['service_locked']
        rt_methods['publish_render'] = rt_methods['publish_render'].replace(old1, '        if false {', 1)
        rt_methods['service_locked'] = rt_methods['service_locked'].replace(old2, '            && false', 1)
    elif mutation == 'narrow-drain-when-off':
        old = 'stopped: if early {'
        assert old in rt_methods['blame']
        rt_methods['blame'] = rt_methods['blame'].replace(old, 'stopped: if true {', 1)
    elif mutation is not None:
        raise ValueError(f'unknown mutation: {mutation}')

    rt_body = '\n'.join(rt_methods.values())

    return f'''
#![allow(warnings)]
use core::ops::Sub;
use core::sync::atomic::{{AtomicBool, AtomicI64, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering}};
use std::collections::VecDeque;
use std::sync::{{Arc, Condvar as StdCondvar, Mutex as StdMutex, MutexGuard as StdMutexGuard}};
use std::time::Duration;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Error(pub i32);
pub type Result<T = ()> = core::result::Result<T, Error>;

pub const EIO: Error = Error(-5);
pub const EAGAIN: Error = Error(-11);
pub const ENOMEM: Error = Error(-12);
pub const EBUSY: Error = Error(-16);
pub const ENODEV: Error = Error(-19);
pub const EINVAL: Error = Error(-22);
pub const ENOSPC: Error = Error(-28);
pub const EPROTO: Error = Error(-71);
pub const ETIMEDOUT: Error = Error(-110);

pub struct GfpKernel;
pub const GFP_KERNEL: GfpKernel = GfpKernel;

static FAKE_NOW_NS: AtomicI64 = AtomicI64::new(0);
fn reset_clock() {{ FAKE_NOW_NS.store(0, Ordering::SeqCst); }}
fn advance_clock_ms(ms: i64) {{ FAKE_NOW_NS.fetch_add(ms * 1_000_000, Ordering::SeqCst); }}

pub static ONCE_LOGS: AtomicUsize = AtomicUsize::new(0);

pub mod kernel {{
    use super::*;
    macro_rules! do_once_lite {{
        ($($e:tt)*) => {{ {{ crate::ONCE_LOGS.fetch_add(1, Ordering::SeqCst); $($e)* }} }};
    }}
    pub(crate) use do_once_lite;
    pub mod time {{
        use super::*;
        #[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
        pub struct Delta(pub i64);
        impl Delta {{
            pub fn from_millis(ms: i64) -> Self {{ Self(ms * 1_000_000) }}
            pub fn from_micros(us: i64) -> Self {{ Self(us * 1_000) }}
            pub fn from_nanos(ns: i64) -> Self {{ Self(ns) }}
            pub fn as_nanos(self) -> i64 {{ self.0 }}
            pub fn as_millis(self) -> i64 {{ self.0 / 1_000_000 }}
        }}
        #[derive(Copy, Clone, Debug)]
        pub struct Monotonic;
        pub trait ClockId {{ fn ktime_get() -> i64; }}
        impl ClockId for Monotonic {{
            fn ktime_get() -> i64 {{ FAKE_NOW_NS.load(Ordering::SeqCst) }}
        }}
        #[derive(Copy, Clone, Debug)]
        pub struct Instant<C>(pub i64, core::marker::PhantomData<C>);
        impl<C: ClockId> Instant<C> {{
            pub fn now() -> Self {{ Self(C::ktime_get(), core::marker::PhantomData) }}
            pub fn elapsed(&self) -> Delta {{ Delta(C::ktime_get() - self.0) }}
        }}
        impl<C> Sub for Instant<C> {{
            type Output = Delta;
            fn sub(self, rhs: Self) -> Delta {{ Delta(self.0 - rhs.0) }}
        }}
        pub mod delay {{
            use super::*;
            pub fn fsleep(d: Delta) {{
                FAKE_NOW_NS.fetch_add(d.0.max(0), Ordering::SeqCst);
            }}
        }}
    }}
    pub mod alloc {{
        pub struct AllocError;
        impl From<AllocError> for super::Error {{ fn from(_: AllocError) -> Self {{ super::ENOMEM }} }}
        pub mod kvec {{ pub struct PushError<T>(pub T); }}
    }}
    pub mod device {{
        pub struct Device;
        impl Device {{ pub fn as_ref(&self) -> &Self {{ self }} }}
    }}
    pub mod error {{
        pub fn to_result(v: i32) -> super::Result {{
            if v == 0 {{ Ok(()) }} else {{ Err(super::Error(v)) }}
        }}
    }}
    pub mod bindings {{
        pub struct delayed_work {{ pub work: () }}
        pub unsafe fn flush_delayed_work(_: *mut ()) {{}}
        pub unsafe fn apple_rtkit_poweroff(_: *mut core::ffi::c_void) -> i32 {{ 0 }}
    }}
    macro_rules! container_of {{ ($p:expr, $t:path, $f:ident) => {{ $p }}; }}
    pub(crate) use container_of;
}}

use kernel::device;
use kernel::time::delay::fsleep;
use kernel::time::{{ClockId, Delta, Instant, Monotonic}};

#[derive(Default)]
pub struct KVec<T>(Vec<T>);
impl<T> KVec<T> {{
    pub fn new() -> Self {{ Self(Vec::new()) }}
    pub fn with_capacity(cap: usize, _: GfpKernel) -> Result<Self> {{ Ok(Self(Vec::with_capacity(cap))) }}
    pub fn is_empty(&self) -> bool {{ self.0.is_empty() }}
    pub fn len(&self) -> usize {{ self.0.len() }}
    pub fn push(&mut self, v: T, _: GfpKernel) -> Result {{ self.0.push(v); Ok(()) }}
    pub fn reserve(&mut self, n: usize, _: GfpKernel) -> Result {{ self.0.reserve(n); Ok(()) }}
    pub fn push_within_capacity(&mut self, v: T) -> core::result::Result<(), kernel::alloc::kvec::PushError<T>> {{
        if self.0.len() == self.0.capacity() {{ return Err(kernel::alloc::kvec::PushError(v)); }}
        self.0.push(v);
        Ok(())
    }}
    pub fn pop(&mut self) -> Option<T> {{ self.0.pop() }}
    pub fn remove(&mut self, i: usize) -> Result<T> {{
        if i >= self.0.len() {{ return Err(EINVAL); }}
        Ok(self.0.remove(i))
    }}
    pub fn first(&self) -> Option<&T> {{ self.0.first() }}
    pub fn first_mut(&mut self) -> Option<&mut T> {{ self.0.first_mut() }}
    pub fn last(&self) -> Option<&T> {{ self.0.last() }}
    pub fn get(&self, i: usize) -> Option<&T> {{ self.0.get(i) }}
    pub fn iter(&self) -> core::slice::Iter<'_, T> {{ self.0.iter() }}
    pub fn iter_mut(&mut self) -> core::slice::IterMut<'_, T> {{ self.0.iter_mut() }}
    pub fn as_mut_slice(&mut self) -> &mut [T] {{ self.0.as_mut_slice() }}
}}
impl<T> core::ops::Index<usize> for KVec<T> {{
    type Output = T;
    fn index(&self, i: usize) -> &T {{ &self.0[i] }}
}}
impl<T> core::ops::IndexMut<usize> for KVec<T> {{
    fn index_mut(&mut self, i: usize) -> &mut T {{ &mut self.0[i] }}
}}

pub struct Mutex<T>(StdMutex<T>);
impl<T> Mutex<T> {{
    pub fn new(v: T) -> Self {{ Self(StdMutex::new(v)) }}
    pub fn lock(&self) -> StdMutexGuard<'_, T> {{ self.0.lock().unwrap() }}
}}

pub enum CondVarTimeoutResult {{ Woken {{ jiffies: u64 }}, TimedOut }}
pub struct CondVar(StdCondvar);
impl CondVar {{
    pub fn new() -> Self {{ Self(StdCondvar::new()) }}
    pub fn notify_all(&self) {{ self.0.notify_all(); }}
    pub fn wait_timeout<T>(&self, guard: &mut StdMutexGuard<'_, T>, jiffies: u64) -> CondVarTimeoutResult {{
        let _ = guard;
        advance_clock_ms(jiffies as i64);
        CondVarTimeoutResult::TimedOut
    }}
}}
fn msecs_to_jiffies(ms: u32) -> u64 {{ ms as u64 }}

macro_rules! dev_err {{ ($($t:tt)*) => {{{{}}}}; }}
macro_rules! dev_warn {{ ($($t:tt)*) => {{{{}}}}; }}
macro_rules! dev_info {{ ($($t:tt)*) => {{{{}}}}; }}
macro_rules! dev_dbg {{ ($($t:tt)*) => {{{{}}}}; }}

struct DelayedWork;
impl DelayedWork {{ fn raw_as_work(_: &Self) -> *mut () {{ core::ptr::null_mut() }} }}
struct Work;
impl Work {{ fn raw_get(p: *mut ()) -> *mut () {{ p }} }}
macro_rules! container_of {{ ($p:expr, $t:path, $f:ident) => {{ $p }}; }}

mod module_parameters {{
    use super::*;
    pub struct Param(pub AtomicU32);
    impl Param {{
        pub fn value(&self) -> u32 {{ self.0.load(Ordering::SeqCst) }}
        pub fn set(&self, v: u32) {{ self.0.store(v, Ordering::SeqCst); }}
    }}
    #[allow(non_upper_case_globals)]
    pub static g14_early_second_fragment: Param = Param(AtomicU32::new(0));
}}

mod g14_v27_2_abi {{
    use core::result::Result;
    {abi_code}
    #[derive(Copy, Clone, Default)]
    pub(crate) struct AutoPmState;
    impl AutoPmState {{
        pub(crate) fn clear_for_transition(&mut self, f: impl FnOnce() -> super::Result) -> super::Result {{ f() }}
    }}
    #[derive(Copy, Clone, Default)]
    pub(crate) struct TickWatch;
    impl TickWatch {{
        pub(crate) fn restart(&mut self, _: u32) {{}}
    }}
}}
use g14_v27_2_abi::Stopped;

mod recovery_logic {{
    {logic_code}
}}
use recovery_logic::{{RecoveryAction, SnapshotEntry}};

mod event {{
    #[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
    pub struct EventValue(pub u32);
    impl EventValue {{
        pub fn raw(self) -> u32 {{ self.0 }}
        pub fn next(&self) -> Self {{ Self(self.0.wrapping_add(0x100)) }}
    }}
}}

mod uapi {{
    pub const drm_asahi_render_flags_DRM_ASAHI_RENDER_FRAGMENT_BARRIERS: u32 = 1 << 20;
}}

mod mmu {{
    use super::*;
    pub struct VmStatus {{
        pub failed: AtomicU32,
        pub guilty: AtomicU32,
        pub last_err: StdMutex<Option<Error>>,
    }}
    impl VmStatus {{
        pub fn new() -> Arc<Self> {{
            Arc::new(Self {{
                failed: AtomicU32::new(0),
                guilty: AtomicU32::new(0),
                last_err: StdMutex::new(None),
            }})
        }}
        pub fn get(&self) -> u32 {{ self.failed.load(Ordering::SeqCst) }}
        pub fn record(&self, err: Error) {{
            self.failed.fetch_add(1, Ordering::SeqCst);
            *self.last_err.lock().unwrap() = Some(err);
        }}
        pub fn note_recovery_guilty(&self) {{
            self.guilty.fetch_add(1, Ordering::SeqCst);
        }}
    }}
    #[derive(Clone)]
    pub struct Vm {{ pub id: u32, pub status: Arc<VmStatus> }}
    impl Vm {{
        pub fn new(id: u32) -> Self {{ Self {{ id, status: VmStatus::new() }} }}
        pub fn status(&self) -> Option<&Arc<VmStatus>> {{ Some(&self.status) }}
    }}
    pub struct VmBind(pub u32);
    impl VmBind {{ pub fn slot(&self) -> u32 {{ self.0 }} }}
    pub struct Uat;
    impl Uat {{
        pub fn try_bind(&self, vm: &Vm) -> Result<VmBind> {{ Ok(VmBind(vm.id)) }}
    }}
}}

mod gpu {{
    use super::*;
    pub const POOL_SLOTS: usize = 48;
    pub const TILER: usize = 0;
    pub const FRAGMENT: usize = 1;
    pub const COMPUTE_KICK: u64 = 1;
    pub const DEVICE_CONTROL_KICK: u64 = 2;
    pub const RECOVERY_SNAPSHOT_ENTRIES: usize = 4;

    pub fn stopped_tiler(flags: u32) -> bool {{ g14_v27_2_abi::stopped_tiler(flags) }}

    #[derive(Copy, Clone, Debug)]
    pub struct QueueInfo {{
        pub queue: u64,
        pub slot: u32,
        pub stamp: u64,
        pub fw_stamp: u64,
        pub compute_state: u64,
    }}

    pub struct ComputeJob {{
        pub context: u32,
        pub sequence: u64,
        pub cdm_base: u64,
        pub cdm_end: u64,
        pub usc_base: u64,
        pub preempt: u64,
        pub timestamps: [u64; 2],
        pub helper: crate::m3::agx_compute::Helper,
        pub sampler_heap: u64,
        pub sampler_count: u16,
    }}

    #[derive(Clone)]
    pub enum FirmwareEvent {{
        Fault,
        Timeout {{ slot: i32 }},
        Grow(GrowRequest),
        ChannelError,
        Notification,
    }}
    #[derive(Clone, Copy)]
    pub struct GrowRequest {{
        pub vm: u32,
        pub buffer: u32,
        pub halt_count: u64,
    }}

    pub struct CommandPool {{
        pub cmds: Vec<[u8; 0x1000]>,
        pub published_slots: Vec<usize>,
        pub retired_slots: Vec<usize>,
        pub registered_mask: u64,
    }}
    impl CommandPool {{
        pub fn new() -> Self {{
            Self {{
                cmds: vec![[0u8; 0x1000]; POOL_SLOTS],
                published_slots: Vec::new(),
                retired_slots: Vec::new(),
                registered_mask: 0,
            }}
        }}
        pub fn encode(&mut self, slot: usize, _q: &QueueInfo, _s: u32, _j: &ComputeJob) -> Result<u64> {{
            Ok(0x10_0000 + (slot as u64) * 0x1000)
        }}
        pub fn encode_with(
            &mut self, slot: usize, _ctx: u32, _seq: u64, _stamp: u32,
            f: impl FnOnce(&mut [u8], &mut [u8], crate::render::Common) -> Result,
        ) -> Result<u64> {{
            self.cmds[slot].fill(0);
            let mut stream = [0u8; 0x400];
            f(&mut self.cmds[slot], &mut stream, crate::render::Common)?;
            Ok(0x10_0000 + (slot as u64) * 0x1000)
        }}
        pub fn mark_published(&mut self, slot: usize) {{ self.published_slots.push(slot); }}
        pub fn retire(&self, _slot: usize) -> Result<bool> {{ Ok(true) }}
        pub fn registered(&self, slot: usize) -> Result<bool> {{ Ok((self.registered_mask & (1 << slot)) != 0) }}
        pub fn describe(&self, _slot: usize) -> Result<(u32, u32, u32)> {{ Ok((0, 0, 0)) }}
    }}

    pub struct Submission {{
        tgt: u32,
        dm: usize,
        work: Vec<u64>,
        commit_head: Arc<AtomicU32>,
        commit_log: Arc<StdMutex<Vec<(usize, Vec<u64>)>>>,
        announced: Arc<AtomicBool>,
    }}
    impl Submission {{
        pub fn target(&self) -> u32 {{ self.tgt }}
        pub fn publish(self) {{
            self.commit_head.store(self.tgt, Ordering::SeqCst);
            self.announced.store(true, Ordering::SeqCst);
            self.commit_log.lock().unwrap().push((self.dm, self.work));
        }}
    }}

    #[derive(Clone)]
    pub struct RecoveryScript {{
        pub generation: u64,
        pub snapshot: [(u32, u32); 4],
        pub retire_on_resume: [Option<u32>; 2],
        pub stamp_on_resume: [Option<u32>; 2],
    }}

    pub struct RootV27_2 {{
        pub capacity: u32,
        pub render_heads: [Arc<AtomicU32>; 2],
        pub render_retired: [Arc<AtomicU32>; 2],
        pub render_stamps: [Arc<AtomicU32>; 2],
        pub render_announced: [Arc<AtomicBool>; 2],
        pub published_work: Arc<StdMutex<Vec<(usize, Vec<u64>)>>>,
        pub check_render_calls: StdMutex<Vec<bool>>,
        pub stage_render_err: [Option<Error>; 2],
        pub events: StdMutex<VecDeque<(u32, u32, FirmwareEvent)>>,
        pub recovery_phase: AtomicU32,
        pub halt_count: AtomicU64,
        pub snapshot: StdMutex<[(u32, u32); 4]>,
        pub script: StdMutex<VecDeque<RecoveryScript>>,
        pub active_script: StdMutex<Option<RecoveryScript>>,
        pub rounds_answered: AtomicU32,
    }}

    impl RootV27_2 {{
        pub fn new() -> Self {{
            Self {{
                capacity: 64,
                render_heads: [Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0))],
                render_retired: [Arc::new(AtomicU32::new(0)), Arc::new(AtomicU32::new(0))],
                render_stamps: [Arc::new(AtomicU32::new(0x100)), Arc::new(AtomicU32::new(0x100))],
                render_announced: [Arc::new(AtomicBool::new(false)), Arc::new(AtomicBool::new(false))],
                published_work: Arc::new(StdMutex::new(Vec::new())),
                check_render_calls: StdMutex::new(Vec::new()),
                stage_render_err: [None, None],
                events: StdMutex::new(VecDeque::new()),
                recovery_phase: AtomicU32::new(0),
                halt_count: AtomicU64::new(0),
                snapshot: StdMutex::new([(0, 0); 4]),
                script: StdMutex::new(VecDeque::new()),
                active_script: StdMutex::new(None),
                rounds_answered: AtomicU32::new(0),
            }}
        }}

        pub fn trigger_recovery(&self, event: FirmwareEvent, s: RecoveryScript) {{
            self.halt_count.store(s.generation, Ordering::SeqCst);
            *self.snapshot.lock().unwrap() = s.snapshot;
            *self.active_script.lock().unwrap() = Some(s);
            self.recovery_phase.store(1, Ordering::SeqCst);
            let kind = match event {{ FirmwareEvent::Fault => 0, FirmwareEvent::Timeout {{ .. }} => 4, _ => 1 }};
            self.events.lock().unwrap().push_back((0, kind, event));
        }}

        pub fn queue(&self) -> (QueueInfo, event::EventValue) {{
            (QueueInfo {{ queue: 0x3000, slot: 0, stamp: 0x4000, fw_stamp: 0x5000, compute_state: 0 }}, event::EventValue(0x100))
        }}
        pub fn progress(&self) -> Result<(u32, u32)> {{ Ok((0, 0)) }}
        pub fn check_compute(&self) -> Result {{ Ok(()) }}
        pub fn check_render(&self, extra_fragment_barrier: bool) -> Result {{
            self.check_render_calls.lock().unwrap().push(extra_fragment_barrier);
            Ok(())
        }}
        pub fn stage_compute(&self, _cmd: u64) -> Result<Submission> {{ Err(ENODEV) }}
        pub fn render_queue(&self, dm: usize) -> (QueueInfo, event::EventValue) {{
            (
                QueueInfo {{
                    queue: 0x6000 + (dm as u64) * 0x1000,
                    slot: 10 + dm as u32,
                    stamp: 0x8000 + (dm as u64) * 0x100,
                    fw_stamp: 0xfa00_7000_0000 + (dm as u64) * 0x100,
                    compute_state: 0,
                }},
                event::EventValue(self.render_stamps[dm].load(Ordering::SeqCst)),
            )
        }}
        pub fn render_queue_announced(&self, dm: usize) -> bool {{
            self.render_announced[dm].load(Ordering::Acquire)
        }}
        pub fn render_kick(dm: usize) -> u64 {{ 10 + dm as u64 }}
        pub fn stage_render(&self, dm: usize, work: &[u64]) -> Result<Submission> {{
            if let Some(err) = self.stage_render_err[dm] {{
                return Err(err);
            }}
            let old = self.render_heads[dm].load(Ordering::SeqCst);
            let retired = self.render_retired[dm].load(Ordering::SeqCst);
            let tgt = g14_v27_2_abi::queue_head(self.capacity, old, retired, work.len() as u32)
                .map_err(|e| match e {{ g14_v27_2_abi::QueueError::Full => EBUSY, _ => EIO }})?;
            Ok(Submission {{
                tgt,
                dm,
                work: work.to_vec(),
                commit_head: self.render_heads[dm].clone(),
                commit_log: self.published_work.clone(),
                announced: self.render_announced[dm].clone(),
            }})
        }}
        pub fn render_retired(&self, dm: usize, target: u32) -> Result<bool> {{
            let head = self.render_heads[dm].load(Ordering::SeqCst);
            let retired = self.render_retired[dm].load(Ordering::SeqCst);
            g14_v27_2_abi::render_cursor_reached(self.capacity, head, retired, target).map_err(|_| EIO)
        }}
        pub fn render_done(&self, dm: usize, target: u32, stamp: event::EventValue) -> Result<bool> {{
            Ok(self.render_retired(dm, target)?
                && event::EventValue(self.render_stamps[dm].load(Ordering::SeqCst)) >= stamp)
        }}
        pub fn complete_render(&self, dm: usize, target: u32, stamp: u32) {{
            self.render_stamps[dm].store(stamp, Ordering::SeqCst);
            self.render_retired[dm].store(target, Ordering::SeqCst);
        }}
        pub fn drain(&self) -> Result {{ Ok(()) }}
        pub fn peek_event(&self) -> Result<Option<(u32, u32, FirmwareEvent)>> {{
            Ok(self.events.lock().unwrap().front().cloned())
        }}
        pub fn consume_event(&self, _cursor: u32) -> Result {{
            let _ = self.events.lock().unwrap().pop_front();
            Ok(())
        }}
        pub fn recovery_phase(&self) -> Result<u32> {{ Ok(self.recovery_phase.load(Ordering::SeqCst)) }}
        pub fn halt_count(&self) -> Result<u64> {{ Ok(self.halt_count.load(Ordering::SeqCst)) }}
        pub fn recovery_entry(&self, i: usize) -> Result<(u32, u32)> {{
            Ok(self.snapshot.lock().unwrap()[i])
        }}
        pub fn answer_recovery(&self, phase: u32) -> Result {{
            if phase == 2 {{
                self.recovery_phase.store(3, Ordering::SeqCst);
            }} else if phase == 0 {{
                self.recovery_phase.store(0, Ordering::SeqCst);
                self.rounds_answered.fetch_add(1, Ordering::SeqCst);
                if let Some(s) = self.active_script.lock().unwrap().take() {{
                    for dm in [TILER, FRAGMENT] {{
                        if let Some(r) = s.retire_on_resume[dm] {{
                            self.render_retired[dm].store(r, Ordering::SeqCst);
                        }}
                        if let Some(st) = s.stamp_on_resume[dm] {{
                            self.render_stamps[dm].store(st, Ordering::SeqCst);
                        }}
                    }}
                }}
            }}
            Ok(())
        }}
        pub fn reserve_control_reply(&self) -> Result<Option<ControlReply>> {{ Ok(None) }}
        pub fn top_pstate(&self) -> u32 {{ 6 }}
        pub fn set_perf_ceiling(&self, _s: u32) -> Result {{ Ok(()) }}
        pub fn tick_sequence(&self) -> Result<u32> {{ Ok(0) }}
        pub fn log_timeout(&self, _dev: &device::Device) {{}}
        pub fn log_render_recovery(&self, _dev: &device::Device, _stamps: [u32; 2]) {{}}
        pub fn firmware_running(&self) -> Result<u32> {{ Ok(0) }}
    }}

    pub struct ControlReply;
    impl ControlReply {{
        pub fn grow(self, _r: GrowRequest, _g: bool) -> Result {{ Ok(()) }}
    }}

    pub struct GpuManagerG14V13_5 {{ pub uat: mmu::Uat }}
    impl GpuManagerG14V13_5 {{
        pub fn kernel_uat(&self) -> &mmu::Uat {{ &self.uat }}
        pub fn fault_log_ratelimit(&self) -> (bool, u32) {{ (false, 0) }}
    }}
}}
use gpu::{{CommandPool, ComputeJob, FirmwareEvent, GpuManagerG14V13_5, QueueInfo, RecoveryScript, RootV27_2, FRAGMENT, POOL_SLOTS, TILER}};

mod render {{
    use super::*;
    {render_barrier_code}

    pub struct Common;
    #[derive(Clone, Copy)]
    pub enum BufferOp {{ Rebuild, Grow }}
    pub struct Prep {{
        pub buffer_op: Option<BufferOp>,
        pub tpc_cleared: Arc<AtomicUsize>,
    }}
    impl Prep {{
        pub fn slot(&self) -> u32 {{ 0 }}
        pub unsafe fn clear_tpc(&self) -> Result {{
            self.tpc_cleared.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }}
    }}
    pub struct QueueRender {{
        pub last_served: AtomicU64,
        pub tpc_clears: Arc<AtomicUsize>,
    }}
    impl QueueRender {{
        pub fn new() -> Arc<Self> {{
            Arc::new(Self {{ last_served: AtomicU64::new(0), tpc_clears: Arc::new(AtomicUsize::new(0)) }})
        }}
        pub fn last_served(&self) -> u64 {{ self.last_served.load(Ordering::Relaxed) }}
        pub fn note_served(&self, turn: u64) {{ self.last_served.store(turn, Ordering::Relaxed); }}
        pub fn prepare(&self, _cmd: &crate::m3::agx_uapi::UapiRenderCommand, _usc: u64, _busy: bool) -> Result<Option<Prep>> {{
            Ok(Some(Prep {{ buffer_op: None, tpc_cleared: self.tpc_clears.clone() }}))
        }}
        pub fn published(&self) {{}}
        pub fn grow(&self) -> Result<bool> {{ Ok(false) }}
        pub fn log_recovery(&self, _dev: &device::Device, _p: &Prep) {{}}
    }}
    pub fn encode_vertex(
        _cmd: &mut [u8], _stream: &mut [u8], _common: &Common, _tiler: &QueueInfo,
        _state: u64, _command: &crate::m3::agx_uapi::UapiRenderCommand, _scene: &Prep,
        _fs_stamp: u32, _fs_slot: u32, _ts: [u64; 2], _att: &(),
    ) -> Result {{ Ok(()) }}
    pub fn encode_buffer_op(_rec: &mut [u8], _common: &Common, _scene: &Prep, _op: BufferOp) {{}}
    pub fn encode_fragment(
        _cmd: &mut [u8], _stream: &mut [u8], _common: &Common, _frag: &QueueInfo,
        _state: u64, _command: &crate::m3::agx_uapi::UapiRenderCommand, _scene: &Prep,
        _ts: [u64; 2], _att: &(),
    ) -> Result {{ Ok(()) }}
}}

mod m3 {{
    pub mod agx_compute {{
        #[derive(Copy, Clone, Default)]
        pub struct Helper;
        #[derive(Copy, Clone, Default)]
        pub struct Control {{
            pub base: u64, pub end: u64, pub usc_base: u64,
            pub helper: Helper, pub sampler_heap: u64, pub sampler_count: u16,
        }}
    }}
    pub mod agx_uapi {{
        #[derive(Copy, Clone, Default)]
        pub struct UapiRenderCommand {{ pub flags: u32 }}
    }}
    pub mod m3_submit {{
        #[derive(Copy, Clone, Default)]
        pub struct Owner {{ pub pid: i32 }}
        impl Owner {{ pub fn process(&self) -> &'static str {{ "test" }} }}
    }}
}}

#[derive(Copy, Clone)]
enum Command {{
    Compute(m3::agx_compute::Control),
    Render {{ command: m3::agx_uapi::UapiRenderCommand, usc: u64 }},
}}

struct Packet {{
    pub vm: mmu::Vm,
    pub render_queue: Option<Arc<render::QueueRender>>,
    pub commands: Vec<Command>,
    pub urgency: u8,
    pub owner: m3::m3_submit::Owner,
    pub render_timestamps: [[u64; 2]; 2],
    pub published: AtomicBool,
    pub guard_released: AtomicBool,
    pub outcome: StdMutex<Option<Result>>,
}}
impl Packet {{
    fn render(vm: mmu::Vm, queue: Arc<render::QueueRender>, flags: u32, ts: [[u64; 2]; 2]) -> Arc<Self> {{
        Arc::new(Self {{
            vm,
            render_queue: Some(queue),
            commands: vec![Command::Render {{ command: m3::agx_uapi::UapiRenderCommand {{ flags }}, usc: 0x1000 }}],
            urgency: 0,
            owner: m3::m3_submit::Owner {{ pid: 42 }},
            render_timestamps: ts,
            published: AtomicBool::new(false),
            guard_released: AtomicBool::new(false),
            outcome: StdMutex::new(None),
        }})
    }}
    fn preempt_gpu_va(&self) -> Option<u64> {{ Some(0x1000) }}
    fn timestamp_addresses(&self, _i: usize) -> [u64; 2] {{ [0, 0] }}
    fn render_timestamp_addresses(&self, _i: usize) -> [[u64; 2]; 2] {{ self.render_timestamps }}
    fn render_attachments(&self, _i: usize) -> [(); 2] {{ [(), ()] }}
    fn mark_published(&self) {{ self.published.store(true, Ordering::SeqCst); }}
    fn release_guard(&self) {{ self.guard_released.store(true, Ordering::SeqCst); }}
    fn retired(&self) {{ *self.outcome.lock().unwrap() = Some(Ok(())); }}
    fn fail_packet(&self, err: Error) {{ *self.outcome.lock().unwrap() = Some(Err(err)); }}
    fn finish(&self, res: Result) {{ *self.outcome.lock().unwrap() = Some(res); }}
    fn outcome(&self) -> Option<Result> {{ *self.outcome.lock().unwrap() }}
}}

struct Peer {{
    pub kicks: Vec<u64>,
    pub crashed: bool,
}}
impl Peer {{
    fn new() -> Self {{ Self {{ kicks: Vec::new(), crashed: false }} }}
    fn as_mut(&mut self) -> &mut Self {{ self }}
    fn as_raw(&self) -> *mut core::ffi::c_void {{ core::ptr::null_mut() }}
    fn send_message(&mut self, _ep: u8, msg: u64) -> Result {{ self.kicks.push(msg); Ok(()) }}
    fn is_crashed(&self) -> bool {{ self.crashed }}
}}

struct AscControl;
impl AscControl {{
    fn fender(&self) -> u32 {{ 0x1 }}
    fn halt(&self) {{}}
}}
struct FaultStatus;
impl FaultStatus {{ fn log(&self, _d: &device::Device, _f: u32) {{}} }}
struct ClpcCap;
impl ClpcCap {{
    fn set_active(&self, _: bool) {{}}
    fn level(&self) -> (u32, u32) {{ (0, 6) }}
}}
struct Recheck {{
    pub armed_delays: Arc<StdMutex<Vec<i64>>>,
    pub armed_now: Arc<AtomicBool>,
}}
impl Recheck {{
    fn new() -> Self {{
        Self {{
            armed_delays: Arc::new(StdMutex::new(Vec::new())),
            armed_now: Arc::new(AtomicBool::new(false)),
        }}
    }}
    fn arm(&mut self, d: Delta) {{
        self.armed_now.store(true, Ordering::SeqCst);
        self.armed_delays.lock().unwrap().push(d.as_nanos());
    }}
    fn disarm(&mut self) {{
        self.armed_now.store(false, Ordering::SeqCst);
    }}
}}
struct Notify {{
    pub wakes: AtomicUsize,
    pub retries: AtomicUsize,
    pub messages: AtomicU64,
}}
impl Notify {{
    fn new() -> Arc<Self> {{
        Arc::new(Self {{ wakes: AtomicUsize::new(0), retries: AtomicUsize::new(0), messages: AtomicU64::new(0) }})
    }}
    fn wake(&self) {{ self.wakes.fetch_add(1, Ordering::SeqCst); }}
    fn retry(&self) {{ self.retries.fetch_add(1, Ordering::SeqCst); }}
    fn detach(&self) -> Option<()> {{ None }}
}}
struct OwnedQueue;
impl OwnedQueue {{ fn drain(&self) {{}} }}

fn pmgr_gpu_busy_get() -> Result {{ Ok(()) }}
fn pmgr_gpu_busy_put() {{}}
fn pmgr_gpu_tracking_stop() {{}}
fn pmp_floor_gpu_activity(_: bool) {{}}
fn set_gpu_auto_pm(_: &device::Device, _: bool) -> Result {{ Ok(()) }}
fn set_idle_policy(_: &RootV27_2, _: &mut Peer, _: bool) -> Result {{ Ok(()) }}
fn wait(_: &RootV27_2, _: i64, mut f: impl FnMut() -> Result<bool>) -> Result {{
    if f()? {{ Ok(()) }} else {{ Err(ETIMEDOUT) }}
}}

{g14_consts}
{helpers}

struct Pending {{
    packet: Arc<Packet>,
    index: usize,
    entered: u64,
}}
struct Inflight {{
    packet: Arc<Packet>,
    last: bool,
    publication_error: Option<Error>,
    stamp: event::EventValue,
    slot: usize,
    ordinal: u64,
    started: Instant<Monotonic>,
    doomed: Option<Error>,
    _bind: mmu::VmBind,
}}
struct RenderFlight {{
    packet: Arc<Packet>,
    index: usize,
    last: bool,
    bind: mmu::VmBind,
    scene: render::Prep,
    slots: [usize; 2],
    stamps: [event::EventValue; 2],
    predecessor_fragment_stamp: Option<event::EventValue>,
    recheck: bool,
    tiler_target: u32,
    fragment: FragmentFlight,
    started: Instant<Monotonic>,
    doomed: Option<Error>,
    publication_error: Option<Error>,
}}

struct State {{
    peer: Peer,
    root: RootV27_2,
    pool: CommandPool,
    asc: AscControl,
    fault: FaultStatus,
    queue: QueueInfo,
    last: event::EventValue,
    sequence: u64,
    next_slot: usize,
    waiting_unlink: Option<FirmwareWait>,
    waiting_control: Option<FirmwareWait>,
    waiting_bind: Option<Instant<Monotonic>>,
    waiting_ring: Option<FirmwareWait>,
    recheck: Option<Recheck>,
    published: u64,
    late: u64,
    busy: u64,
    skipped: u64,
    unacked: u64,
    deferred: u64,
    retired_total: u64,
    retired_raw: u32,
    capacity: u32,
    inflight: KVec<Inflight>,
    rendering: KVec<RenderFlight>,
    pending: KVec<Pending>,
    turn: u64,
    accepting: bool,
    submitted: u64,
    retired: u64,
    idle_off_allowed: bool,
    auto_pm: g14_v27_2_abi::AutoPmState,
    gpu_busy_held: bool,
    last_work: Option<Instant<Monotonic>>,
    tick: g14_v27_2_abi::TickWatch,
    clpc: Option<ClpcCap>,
    perf_ceiling: u32,
    firmware_error: Option<(Error, i32)>,
    recoveries: u64,
    recovery_window: u64,
    recovery_count: u32,
    ledger: g14_v27_2_abi::RecoveryLedger,
    events: [u32; EVENT_HISTORY],
    events_read: u64,
    kept: KVec<Arc<Packet>>,
    kept_compute: KVec<Inflight>,
    kept_renders: KVec<RenderFlight>,
    hardware_unreachable: bool,
}}
impl State {{
    fn queue_stamp(&self) -> u32 {{ self.root.queue().1.raw() }}
}}
{state_impl}

struct Runtime {{
    dev: device::Device,
    graph: Arc<GpuManagerG14V13_5>,
    healthy: AtomicBool,
    asleep: AtomicBool,
    deep_sleeping: AtomicBool,
    notify: Arc<Notify>,
    queue: OwnedQueue,
    state: Mutex<Option<State>>,
    idle: CondVar,
    retry: DelayedWork,
}}
impl Runtime {{
    fn new() -> (Arc<Self>, Arc<AtomicBool>, Arc<StdMutex<Vec<i64>>>) {{
        let recheck = Recheck::new();
        let armed_now = recheck.armed_now.clone();
        let armed_delays = recheck.armed_delays.clone();
        let rt = Arc::new(Self {{
            dev: device::Device,
            graph: Arc::new(GpuManagerG14V13_5 {{ uat: mmu::Uat }}),
            healthy: AtomicBool::new(true),
            asleep: AtomicBool::new(false),
            deep_sleeping: AtomicBool::new(false),
            notify: Notify::new(),
            queue: OwnedQueue,
            state: Mutex::new(Some(State {{
                peer: Peer::new(),
                root: RootV27_2::new(),
                pool: CommandPool::new(),
                asc: AscControl,
                fault: FaultStatus,
                queue: QueueInfo {{ queue: 0x3000, slot: 0, stamp: 0x4000, fw_stamp: 0x5000, compute_state: 0 }},
                last: event::EventValue(0x100),
                sequence: 0,
                next_slot: 0,
                waiting_unlink: None,
                waiting_control: None,
                waiting_bind: None,
                waiting_ring: None,
                recheck: Some(recheck),
                published: 0,
                late: 0,
                busy: 0,
                skipped: 0,
                unacked: 0,
                deferred: 0,
                retired_total: 0,
                retired_raw: 0,
                capacity: 64,
                inflight: KVec::new(),
                rendering: KVec::new(),
                pending: KVec::new(),
                turn: 0,
                accepting: true,
                submitted: 0,
                retired: 0,
                idle_off_allowed: false,
                auto_pm: g14_v27_2_abi::AutoPmState,
                gpu_busy_held: false,
                last_work: None,
                tick: g14_v27_2_abi::TickWatch::default(),
                clpc: None,
                perf_ceiling: 6,
                firmware_error: None,
                recoveries: 0,
                recovery_window: 0,
                recovery_count: 0,
                ledger: g14_v27_2_abi::RecoveryLedger::default(),
                events: [0; EVENT_HISTORY],
                events_read: 0,
                kept: KVec::with_capacity(g14_v27_2_abi::QUARANTINE_LIMIT, GFP_KERNEL).unwrap(),
                kept_compute: KVec::new(),
                kept_renders: KVec::new(),
                hardware_unreachable: false,
            }})),
            idle: CondVar::new(),
            retry: DelayedWork,
        }});
        (rt, armed_now, armed_delays)
    }}
    {rt_body}
}}

const FB: u32 = uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_FRAGMENT_BARRIERS;
const NO_TS: [[u64; 2]; 2] = [[0; 2]; 2];
const WITH_TS: [[u64; 2]; 2] = [[0x9000, 0x9008], [0x9010, 0x9018]];

fn rd32(buf: &[u8], at: usize) -> u32 {{ u32::from_le_bytes(buf[at..at + 4].try_into().unwrap()) }}
fn rd64(buf: &[u8], at: usize) -> u64 {{ u64::from_le_bytes(buf[at..at + 8].try_into().unwrap()) }}

fn setup_two_early_renders() -> (Arc<Runtime>, Arc<AtomicBool>, Arc<StdMutex<Vec<i64>>>, mmu::Vm, Arc<render::QueueRender>, Arc<Packet>, Arc<Packet>) {{
    setup_two_renders(1)
}}

fn setup_two_renders(mode: u32) -> (Arc<Runtime>, Arc<AtomicBool>, Arc<StdMutex<Vec<i64>>>, mmu::Vm, Arc<render::QueueRender>, Arc<Packet>, Arc<Packet>) {{
    reset_clock();
    module_parameters::g14_early_second_fragment.set(mode);
    let (rt, armed_now, armed_delays) = Runtime::new();
    let vm = mmu::Vm::new(1);
    let q = render::QueueRender::new();
    let r1 = Packet::render(vm.clone(), q.clone(), FB, NO_TS);
    let r2 = Packet::render(vm.clone(), q.clone(), FB, NO_TS);
    assert_eq!(rt.submit(r1.clone()), Ok(()));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let f1 = &s.rendering[0];
        s.root.complete_render(TILER, f1.tiler_target, f1.stamps[TILER].raw());
    }}
    assert_eq!(rt.submit(r2.clone()), Ok(()));
    (rt, armed_now, armed_delays, vm, q, r1, r2)
}}

fn test_default_off_defers_second_fragment() {{
    reset_clock();
    module_parameters::g14_early_second_fragment.set(0);
    let (rt, _, _) = Runtime::new();
    let vm = mmu::Vm::new(1);
    let q = render::QueueRender::new();
    let r1 = Packet::render(vm.clone(), q.clone(), FB, NO_TS);
    let r2 = Packet::render(vm.clone(), q.clone(), FB, NO_TS);
    assert_eq!(rt.submit(r1), Ok(()));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.complete_render(TILER, s.rendering[0].tiler_target, s.rendering[0].stamps[TILER].raw());
    }}
    assert_eq!(rt.submit(r2), Ok(()));
    let g = rt.state.lock();
    let s = g.as_ref().unwrap();
    assert_eq!(s.rendering.len(), 2);
    assert!(matches!(s.rendering[1].fragment, FragmentFlight::Pending(_)));
    assert_eq!(s.rendering[1].predecessor_fragment_stamp, None);
    assert_eq!(*s.root.check_render_calls.lock().unwrap(), vec![false, false]);
}}

fn test_early_publish_order_and_barrier_wire_words() {{
    let before = ONCE_LOGS.load(Ordering::SeqCst);
    let (rt, _, _, _, _, _, _) = setup_two_early_renders();
    assert_eq!(ONCE_LOGS.load(Ordering::SeqCst), before + 1, "dmesg must show early publication");
    let g = rt.state.lock();
    let s = g.as_ref().unwrap();
    assert_eq!(s.rendering.len(), 2);
    assert_eq!(*s.root.check_render_calls.lock().unwrap(), vec![false, true]);
    let f1 = &s.rendering[0];
    let f2 = &s.rendering[1];
    assert_eq!(f1.stamps[FRAGMENT].raw(), 0x200);
    assert_eq!(f2.stamps[TILER].raw(), 0x300);
    assert_eq!(f2.stamps[FRAGMENT].raw(), 0x300);
    assert_eq!(f2.predecessor_fragment_stamp, Some(f1.stamps[FRAGMENT]));
    assert!(matches!(f2.fragment, FragmentFlight::Published(5)));

    // Verify published queue records order: R1 FS (2), R1 TA (1), R2 FS (3: FS_BARRIER, OWN_BARRIER, RunFragment), R2 TA (1).
    let log = s.root.published_work.lock().unwrap();
    assert_eq!(log.len(), 4);
    assert_eq!(log[0].0, FRAGMENT);
    assert_eq!(log[0].1.len(), 2);
    assert_eq!(log[1].0, TILER);
    assert_eq!(log[1].1.len(), 1);
    assert_eq!(log[2].0, FRAGMENT);
    let fs2_va = 0x10_0000 + (f2.slots[FRAGMENT] as u64) * 0x1000;
    assert_eq!(log[2].1, vec![
        fs2_va + render::FS_BARRIER_AT as u64,
        fs2_va + render::OWN_BARRIER_AT as u64,
        fs2_va,
    ]);
    assert_eq!(log[3].0, TILER);

    // Verify exact opcode-4 wire words encoded by production render::encode_barrier().
    let cmd = &s.pool.cmds[f2.slots[FRAGMENT]];
    let (frag_info, _) = s.root.render_queue(FRAGMENT);
    let (ta_info, _) = s.root.render_queue(TILER);
    let fsb = &cmd[render::FS_BARRIER_AT..][..render::OWN_BARRIER_SIZE];
    assert_eq!(rd32(fsb, 0x00), 4);
    assert_eq!(rd64(fsb, 0x04), frag_info.fw_stamp);
    assert_eq!(rd64(fsb, 0x0c), frag_info.fw_stamp);
    assert_eq!(rd32(fsb, 0x14), f1.stamps[FRAGMENT].raw());
    assert_eq!(rd32(fsb, 0x20), frag_info.slot);
    assert_eq!(rd32(fsb, 0x24), f2.stamps[FRAGMENT].raw());

    let own = &cmd[render::OWN_BARRIER_AT..][..render::OWN_BARRIER_SIZE];
    assert_eq!(rd32(own, 0x00), 4);
    assert_eq!(rd64(own, 0x04), ta_info.fw_stamp);
    assert_eq!(rd64(own, 0x0c), ta_info.fw_stamp);
    assert_eq!(rd32(own, 0x14), f2.stamps[TILER].raw());
    assert_eq!(rd32(own, 0x20), ta_info.slot);
    assert_eq!(rd32(own, 0x24), f2.stamps[FRAGMENT].raw());
}}

fn test_predecessor_with_user_timestamps_stays_deferred() {{
    reset_clock();
    module_parameters::g14_early_second_fragment.set(1);
    let (rt, _, _) = Runtime::new();
    let vm = mmu::Vm::new(1);
    let q = render::QueueRender::new();
    let r1 = Packet::render(vm.clone(), q.clone(), FB, WITH_TS);
    let r2 = Packet::render(vm.clone(), q.clone(), FB, NO_TS);
    assert_eq!(rt.submit(r1), Ok(()));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.complete_render(TILER, s.rendering[0].tiler_target, s.rendering[0].stamps[TILER].raw());
    }}
    assert_eq!(rt.submit(r2), Ok(()));
    let g = rt.state.lock();
    let s = g.as_ref().unwrap();
    assert_eq!(s.rendering.len(), 2);
    assert!(matches!(s.rendering[1].fragment, FragmentFlight::Pending(_)),
        "predecessor with redirected user timestamps must keep successor fragment deferred");
    assert_eq!(s.rendering[1].predecessor_fragment_stamp, None);
}}

fn test_normal_retirement_and_recheck_timer() {{
    let (rt, armed_now, _, _, _, r1, r2) = setup_two_early_renders();
    // Service while both are live: recheck timer must arm for depth-2 coalesced notifications.
    rt.service();
    assert!(armed_now.load(Ordering::SeqCst), "recheck must arm while early fragment is in rendering");

    // Complete R1 fragment and R2 tiler; R2 fragment still running.
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let FragmentFlight::Published(fs1) = s.rendering[0].fragment else {{ panic!(); }};
        s.root.complete_render(FRAGMENT, fs1, s.rendering[0].stamps[FRAGMENT].raw());
        s.root.complete_render(TILER, s.rendering[1].tiler_target, s.rendering[1].stamps[TILER].raw());
    }}
    rt.service();
    assert_eq!(r1.outcome(), Some(Ok(())));
    assert_eq!(r2.outcome(), None);
    assert!(armed_now.load(Ordering::SeqCst), "recheck must stay armed while early R2 runs alone");

    // Complete R2 fragment: drains completely and disarms recheck.
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let FragmentFlight::Published(fs2) = s.rendering[0].fragment else {{ panic!(); }};
        s.root.complete_render(FRAGMENT, fs2, s.rendering[0].stamps[FRAGMENT].raw());
    }}
    rt.service();
    assert_eq!(r2.outcome(), Some(Ok(())));
    assert!(!armed_now.load(Ordering::SeqCst), "recheck must be disarmed once rendering drains");
    assert!(rt.state.lock().as_ref().unwrap().rendering.is_empty());
}}

fn test_fault_in_first_render_same_round_drain() {{
    let (rt, _, _, vm1, _, r1, r2) = setup_two_early_renders();
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let FragmentFlight::Published(fs2) = s.rendering[1].fragment else {{ panic!(); }};
        // Firmware stops R1 fragment (0x200) without writing stamp, and drains both R1 & R2.
        s.root.trigger_recovery(
            FirmwareEvent::Fault,
            RecoveryScript {{
                generation: 1,
                snapshot: [(0x1, s.rendering[0].stamps[FRAGMENT].raw()), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [Some(s.rendering[1].tiler_target), Some(fs2)],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    assert!(rt.healthy());
    assert_eq!(r1.outcome(), Some(Err(EIO)));
    assert_eq!(r2.outcome(), Some(Err(EIO)));
    assert!(!r1.guard_released.load(Ordering::SeqCst), "stopped R1 guard must stay pinned");
    assert!(!r2.guard_released.load(Ordering::SeqCst), "shared-queue R2 guard must stay pinned");
    assert!(vm1.status.get() > 0 && vm1.status.guilty.load(Ordering::SeqCst) > 0);
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        assert!(s.rendering.is_empty());
        assert_eq!(s.kept.len(), 2);
        assert_eq!(s.kept_renders.len(), 2);
    }}
    // Healthy VM still runs and completes normally after recovery.
    let vm2 = mmu::Vm::new(2);
    let q2 = render::QueueRender::new();
    let r3 = Packet::render(vm2, q2, FB, NO_TS);
    assert_eq!(rt.submit(r3.clone()), Ok(()));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let f3 = &s.rendering[0];
        let FragmentFlight::Published(fs3) = f3.fragment else {{ panic!(); }};
        s.root.complete_render(TILER, f3.tiler_target, f3.stamps[TILER].raw());
        s.root.complete_render(FRAGMENT, fs3, f3.stamps[FRAGMENT].raw());
    }}
    rt.service();
    assert_eq!(r3.outcome(), Some(Ok(())));
}}

fn test_fault_in_first_render_barrier_stall_round2(round2_names_predecessor_stamp: bool) {{
    let (rt, _, _, vm1, _, r1, r2) = setup_two_early_renders();
    let (s1, s2, ta2, fs1, fs2) = {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let FragmentFlight::Published(fs1) = s.rendering[0].fragment else {{ panic!(); }};
        let FragmentFlight::Published(fs2) = s.rendering[1].fragment else {{ panic!(); }};
        (
            s.rendering[0].stamps[FRAGMENT].raw(),
            s.rendering[1].stamps[FRAGMENT].raw(),
            s.rendering[1].tiler_target,
            fs1,
            fs2,
        )
    }};
    // Round 1: R1 fragment (S1) faults and leaves FRAGMENT WITHOUT writing S1; R2 stays stuck
    // on FS_BARRIER(S1) (retired cursor stops at fs1, NOT fs2).
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.trigger_recovery(
            FirmwareEvent::Fault,
            RecoveryScript {{
                generation: 1,
                snapshot: [(0x1, s1), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [Some(ta2), Some(fs1)],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    assert!(rt.healthy(), "Round 1 must not time out RECOVERY_DRAIN_MS waiting on R2 barrier");
    assert_eq!(r1.outcome(), Some(Err(EIO)));
    assert_eq!(r2.outcome(), None, "R2 is still blocked on FS_BARRIER in firmware");
    assert_eq!(rt.state.lock().as_ref().unwrap().rendering.len(), 1);

    // 3200 ms later (past RECOVERY_DRAIN_MS=1000ms, within COMMAND_TIMEOUT_MS=5000ms),
    // firmware watchdog times out R2's stalled FS_BARRIER in Round 2.
    advance_clock_ms(3200);
    let round2_target = if round2_names_predecessor_stamp {{ s1 }} else {{ s2 }};
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.trigger_recovery(
            FirmwareEvent::Timeout {{ slot: 11 }},
            RecoveryScript {{
                generation: 2,
                snapshot: [(0x1, round2_target), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [None, Some(fs2)],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    assert!(rt.healthy(), "Round 2 must recover R2 without fail-stopping the GPU");
    assert_eq!(r2.outcome(), Some(Err(EIO)));
    assert!(!r1.guard_released.load(Ordering::SeqCst));
    assert!(!r2.guard_released.load(Ordering::SeqCst));
    assert!(vm1.status.get() > 0);
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        assert!(s.rendering.is_empty());
        assert_eq!(s.recoveries, 2);
        assert_eq!(s.kept.len(), 2);
        assert_eq!(s.kept_renders.len(), 2);
    }}
    // Healthy VM still runs cleanly afterward.
    let vm2 = mmu::Vm::new(2);
    let q2 = render::QueueRender::new();
    let r3 = Packet::render(vm2, q2, FB, NO_TS);
    assert_eq!(rt.submit(r3.clone()), Ok(()));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let f3 = &s.rendering[0];
        let FragmentFlight::Published(fs3) = f3.fragment else {{ panic!(); }};
        s.root.complete_render(TILER, f3.tiler_target, f3.stamps[TILER].raw());
        s.root.complete_render(FRAGMENT, fs3, f3.stamps[FRAGMENT].raw());
    }}
    rt.service();
    assert_eq!(r3.outcome(), Some(Ok(())));
}}

fn test_second_tiler_fault_while_first_fragment_runs() {{
    let (rt, _, _, _, q1, r1, r2) = setup_two_early_renders();
    let (t2, s2, ta2, fs1, fs2) = {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let FragmentFlight::Published(fs1) = s.rendering[0].fragment else {{ panic!(); }};
        let FragmentFlight::Published(fs2) = s.rendering[1].fragment else {{ panic!(); }};
        (
            s.rendering[1].stamps[TILER].raw(),
            s.rendering[1].stamps[FRAGMENT].raw(),
            s.rendering[1].tiler_target,
            fs1,
            fs2,
        )
    }};
    // Round 1: R2 tiler (T2) faults (flags 0x9 = valid|tiler). Firmware drains T2, while R1 FS is still running.
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.trigger_recovery(
            FirmwareEvent::Fault,
            RecoveryScript {{
                generation: 1,
                snapshot: [(0x9, t2), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [Some(ta2), None],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    assert!(rt.healthy());
    assert_eq!(q1.tpc_clears.load(Ordering::SeqCst), 1, "stopped R2 tiler must clear TPC");
    assert_eq!(r1.outcome(), None);
    assert_eq!(r2.outcome(), None);

    // R1 fragment finishes later -> retires as doomed.
    advance_clock_ms(1500);
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.complete_render(FRAGMENT, fs1, s.rendering[0].stamps[FRAGMENT].raw());
    }}
    rt.service();
    assert_eq!(r1.outcome(), Some(Err(EIO)));
    assert_eq!(r2.outcome(), None);

    // R2 fragment times out on OWN_BARRIER(T2) in Round 2 -> drains cleanly.
    advance_clock_ms(1500);
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.trigger_recovery(
            FirmwareEvent::Timeout {{ slot: 11 }},
            RecoveryScript {{
                generation: 2,
                snapshot: [(0x1, s2), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [None, Some(fs2)],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    assert!(rt.healthy());
    assert_eq!(r2.outcome(), Some(Err(EIO)));
    assert!(rt.state.lock().as_ref().unwrap().rendering.is_empty());
}}

fn test_unrecognized_stamp_still_fail_stops() {{
    let (rt, _, _, _, _, r1, r2) = setup_two_early_renders();
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        s.root.trigger_recovery(
            FirmwareEvent::Fault,
            RecoveryScript {{
                generation: 1,
                snapshot: [(0x1, 0xdead_0000), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [None, None],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    assert!(!rt.healthy(), "unrecognized stamp must still fail-stop the runtime");
    assert_eq!(r1.outcome(), Some(Err(EIO)));
    assert_eq!(r2.outcome(), Some(Err(EIO)));
}}

fn test_teardown_and_sleep_with_two_early_renders() {{
    // Sleep prepare refuses while both early renders remain running, then succeeds once drained.
    let (rt, _, _, _, _, r1, r2) = setup_two_early_renders();
    assert_eq!(rt.sleep_prepare(false), Err(EBUSY));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let FragmentFlight::Published(fs2) = s.rendering[1].fragment else {{ panic!(); }};
        s.root.complete_render(TILER, s.rendering[1].tiler_target, s.rendering[1].stamps[TILER].raw());
        s.root.complete_render(FRAGMENT, fs2, s.rendering[1].stamps[FRAGMENT].raw());
    }}
    rt.service();
    assert_eq!(r1.outcome(), Some(Ok(())));
    assert_eq!(r2.outcome(), Some(Ok(())));
    assert_eq!(rt.sleep_prepare(false), Ok(()));
    rt.sleep_complete();

    // Stop while both early renders remain stalled fails both with ENODEV, drops recheck,
    // and leaves both guards pinned (never freed while firmware may still access them).
    let (rt, armed_now, _, _, _, r1, r2) = setup_two_early_renders();
    rt.service();
    assert!(armed_now.load(Ordering::SeqCst));
    rt.stop();
    assert!(!rt.healthy());
    assert_eq!(r1.outcome(), Some(Err(ENODEV)));
    assert_eq!(r2.outcome(), Some(Err(ENODEV)));
    assert!(!r1.guard_released.load(Ordering::SeqCst));
    assert!(!r2.guard_released.load(Ordering::SeqCst));
}}

fn one_render_with_stopped_tiler(fragment_leaves: bool) -> (Arc<Runtime>, Arc<AtomicBool>, Arc<Packet>) {{
    reset_clock();
    module_parameters::g14_early_second_fragment.set(0);
    let (rt, armed_now, _) = Runtime::new();
    let r1 = Packet::render(mmu::Vm::new(1), render::QueueRender::new(), FB, NO_TS);
    assert_eq!(rt.submit(r1.clone()), Ok(()));
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        let ta1 = s.rendering[0].tiler_target;
        let FragmentFlight::Published(fs1) = s.rendering[0].fragment else {{ panic!(); }};
        s.root.trigger_recovery(
            FirmwareEvent::Fault,
            RecoveryScript {{
                generation: 1,
                snapshot: [(0x9, s.rendering[0].stamps[TILER].raw()), (0, 0), (0, 0), (0, 0)],
                retire_on_resume: [Some(ta1), fragment_leaves.then_some(fs1)],
                stamp_on_resume: [None, None],
            }},
        );
    }}
    rt.service();
    (rt, armed_now, r1)
}}

fn test_off_recovery_waits_for_the_whole_render() {{
    // Without an early fragment the drain waits for both stages of every doomed render.
    let (rt, armed_now, r1) = one_render_with_stopped_tiler(true);
    assert!(rt.healthy());
    assert_eq!(r1.outcome(), Some(Err(EIO)));
    assert!(!armed_now.load(Ordering::SeqCst), "off: recovery must not arm the recheck timer");

    let (rt, armed_now, r1) = one_render_with_stopped_tiler(false);
    assert!(!rt.healthy(), "off: a fragment that never leaves must fail the drain");
    assert_eq!(r1.outcome(), Some(Err(ETIMEDOUT)));
    assert!(!armed_now.load(Ordering::SeqCst));
}}

fn test_timer_only_control() {{
    let before = ONCE_LOGS.load(Ordering::SeqCst);
    let (rt, armed_now, _, _, _, r1, r2) = setup_two_renders(2);
    {{
        let g = rt.state.lock();
        let s = g.as_ref().unwrap();
        assert!(matches!(s.rendering[1].fragment, FragmentFlight::Pending(_)));
        assert_eq!(s.rendering[1].predecessor_fragment_stamp, None);
        assert_eq!(*s.root.check_render_calls.lock().unwrap(), vec![false, false]);
        assert!(armed_now.load(Ordering::SeqCst), "2: publication must arm the recheck timer");
    }}
    rt.service();
    assert!(armed_now.load(Ordering::SeqCst), "2: service must keep the recheck timer armed");
    for packet in [&r1, &r2] {{
        {{
            let g = rt.state.lock();
            let s = g.as_ref().unwrap();
            let f = &s.rendering[0];
            let FragmentFlight::Published(fs) = f.fragment else {{ panic!("fragment not published"); }};
            s.root.complete_render(TILER, f.tiler_target, f.stamps[TILER].raw());
            s.root.complete_render(FRAGMENT, fs, f.stamps[FRAGMENT].raw());
        }}
        rt.service();
        assert_eq!(packet.outcome(), Some(Ok(())));
    }}
    assert!(!armed_now.load(Ordering::SeqCst));
    assert_eq!(ONCE_LOGS.load(Ordering::SeqCst), before, "2 publishes nothing early");
}}

fn main() {{
    test_default_off_defers_second_fragment();
    test_early_publish_order_and_barrier_wire_words();
    test_predecessor_with_user_timestamps_stays_deferred();
    test_normal_retirement_and_recheck_timer();
    test_fault_in_first_render_same_round_drain();
    test_fault_in_first_render_barrier_stall_round2(false);
    test_fault_in_first_render_barrier_stall_round2(true);
    test_second_tiler_fault_while_first_fragment_runs();
    test_unrecognized_stamp_still_fail_stops();
    test_teardown_and_sleep_with_two_early_renders();
    test_off_recovery_waits_for_the_whole_render();
    test_timer_only_control();
    println!("g14-v27-2-early-fragment-tests: all 12 cases passed");
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', default=None)
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    src = build_harness(mutation=args.mutation)
    with tempfile.TemporaryDirectory(prefix='g14-early-frag-') as td:
        out_dir = Path(args.out) if args.out else Path(td)
        out_dir.mkdir(parents=True, exist_ok=True)
        rs_path = out_dir / 'harness.rs'
        bin_path = out_dir / 'harness'
        rs_path.write_text(src)
        cc = subprocess.run(
            ['rustc', '--edition=2021', '-O', str(rs_path), '-o', str(bin_path)],
            capture_output=True, text=True,
        )
        if cc.returncode != 0:
            sys.stderr.write(cc.stderr)
            sys.exit(cc.returncode)
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        sys.exit(run.returncode)


if __name__ == '__main__':
    main()
