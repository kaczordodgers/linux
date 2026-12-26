#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the AOP's sleep entry and its undo against a firmware that answers late.

Takes AfkOrder, afk_endpoint_index(), sleep_switch(), sleep_enter() and
sleep_undo() from drivers/soc/apple/aop.rs. The mock firmware handles its
messages in order, as the mailbox delivers them, and can hold one answer back
past the timeout or have no room for one message. After every refused sleep,
and after every sleep and wake, each started endpoint has to run again, and an
endpoint that never got the stop must not be sent a start.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
AOP = ROOT / 'drivers/soc/apple/aop.rs'

FUNCTIONS = ('    fn sleep_switch(', '    fn crashed_skip(', '    fn sleep_undo(', '    fn sleep_enter(')
CONSTS = ('AFK_ENDPOINT_START', 'AFK_ENDPOINT_COUNT', 'AFK_MSG_START', 'AFK_MSG_SLEEP',
          'AFK_SLEEP_TIMEOUT_MS', 'AOP_S2R_ENDPOINTS', 'AOP_S2R_AP_IDLE')


STOP_SENT = '''        if msg == AFK_MSG_SLEEP {
            self.sleep_stopped
                .store(self.sleep_stopped.load(Relaxed) | (1 << index), Relaxed);
        }
'''
ANSWERED = '''            .wait_timeout(AFK_SLEEP_TIMEOUT_MS)
            .ok_or(ETIMEDOUT)
'''
RESET = '        self.ep_sleep[index].reset();\n'
# Each moves the note that an endpoint was stopped to where it is wrong.
MUTATIONS = {
    'note-after-answer': (ANSWERED, ANSWERED.rstrip() + '?;\n' + STOP_SENT + '        Ok(())\n'),
    'note-before-send': (RESET, RESET + STOP_SENT),
}


def replace_once(source, old, new):
    if source.count(old) != 1:
        raise SystemExit(f'mutation target not found once: {old!r}')
    return source.replace(old, new)


def block(source, marker):
    start = source.index(marker)
    end = source.index('{', start) + 1
    depth = 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def const(source, name):
    start = source.index(f'\nconst {name}:') + 1
    return source[start:source.index(';', start) + 1]


def program(source, mutation=None):
    if mutation:
        source = replace_once(source, STOP_SENT, '')
        source = replace_once(source, *MUTATIONS[mutation])
    parts = [STUBS]
    parts += [const(source, name) for name in CONSTS]
    parts += [block(source, marker) for marker in (
        "struct AfkOrder<'a> {", "impl<'a> AfkOrder<'a> {", "impl Iterator for AfkOrder<'_> {",
        'fn afk_endpoint_index(')]
    parts.append('impl AopData {\n' + '\n'.join(block(source, f) for f in FUNCTIONS) + '\n}\n')
    parts.append(CHECKS)
    return '\n'.join(parts)


STUBS = r'''
#![allow(dead_code, unused_macros, non_camel_case_types)]
use std::cell::{Cell, RefCell};
use std::sync::atomic::Ordering::{self, Acquire, Relaxed, Release};
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Error(i32);
const EINVAL: Error = Error(-22);
const ENODEV: Error = Error(-19);
const ETIMEDOUT: Error = Error(-110);
type Result<T = ()> = std::result::Result<T, Error>;
macro_rules! dev_err { ($dev:expr, $($arg:tt)+) => {{ let _ = (&$dev, format!($($arg)+)); }}; }
macro_rules! dev_warn { ($($t:tt)*) => { dev_err!($($t)*) }; }
macro_rules! dev_info { ($($t:tt)*) => { dev_err!($($t)*) }; }
macro_rules! dev_dbg { ($($t:tt)*) => { dev_err!($($t)*) }; }
struct Device;
impl Device { fn as_raw(&self) -> *mut () { std::ptr::null_mut() } }
mod bindings {
    pub unsafe fn device_may_wakeup(_dev: *mut ()) -> bool { true }
}
/// One thread runs the whole test, so a lock has nothing to wait for.
struct Mutex<T>(RefCell<T>);
impl<T> Mutex<T> {
    fn new(v: T) -> Self { Mutex(RefCell::new(v)) }
    fn lock(&self) -> std::cell::RefMut<'_, T> { self.0.borrow_mut() }
}
struct Atomic<T>(Cell<T>);
impl<T: Copy + std::ops::BitOr<Output = T>> Atomic<T> {
    fn new(v: T) -> Self { Atomic(Cell::new(v)) }
    fn load(&self, _: Ordering) -> T { self.0.get() }
    fn store(&self, v: T, _: Ordering) { self.0.set(v) }
    fn xchg(&self, v: T, _: Ordering) -> T { self.0.replace(v) }
}
/// The RTKit handle, as `guard.as_mut().as_pin_mut()` and `send_message()` use it.
struct Rtkit(std::rc::Rc<Firmware>);
trait AsPinMut { fn as_pin_mut(self) -> Option<Rtkit>; }
struct Handle(std::rc::Rc<Firmware>);
impl Handle { fn as_mut(&mut self) -> &mut Self { self } }
impl AsPinMut for &mut Handle { fn as_pin_mut(self) -> Option<Rtkit> { Some(Rtkit(self.0.clone())) } }
impl Rtkit {
    fn send_message(self, ep: u8, msg: u64) -> Result { self.0.receive(ep, msg) }
}
#[derive(Clone, Copy, PartialEq, Debug)]
enum Fault {
    None,
    /// This endpoint takes the stop, and answers it after the timeout.
    LateStop(u8),
    /// The mailbox has no room for the stop of this endpoint: it is not sent.
    FullMailbox(u8),
    /// The AP idle notice is not answered.
    LateIdle,
}
struct Firmware {
    fault: Cell<Fault>,
    running: Cell<u32>,
    answered: Cell<u32>,
    /// Starts of an endpoint that was running already.
    needless_starts: Cell<u32>,
    ap_on: Cell<bool>,
}
impl Firmware {
    fn receive(&self, ep: u8, msg: u64) -> Result {
        let bit = 1u32 << (ep - AFK_ENDPOINT_START);
        if msg == AFK_MSG_SLEEP {
            if self.fault.get() == Fault::FullMailbox(ep) {
                return Err(ETIMEDOUT);
            }
            self.running.set(self.running.get() & !bit);
            if self.fault.get() == Fault::LateStop(ep) {
                return Ok(());
            }
        } else {
            assert_eq!(msg, AFK_MSG_START);
            if self.running.get() & bit != 0 {
                self.needless_starts.set(self.needless_starts.get() + 1);
            }
            self.running.set(self.running.get() | bit);
        }
        self.answered.set(self.answered.get() | bit);
        Ok(())
    }
}
/// The answer to the last message of one endpoint.
struct Answer(std::rc::Rc<Firmware>, usize);
impl Answer {
    fn reset(&self) { self.0.answered.set(self.0.answered.get() & !(1 << self.1)); }
    fn wait_timeout(&self, _ms: u32) -> Option<()> {
        (self.0.answered.get() & (1 << self.1) != 0).then_some(())
    }
}
struct Endpoint { started: bool }
struct AopData {
    dev: Device,
    fw: std::rc::Rc<Firmware>,
    rtkit: Mutex<Handle>,
    endpoints: Vec<Mutex<Endpoint>>,
    call_turn: Vec<Mutex<()>>,
    ep_sleep: Vec<Answer>,
    sleep_endpoints: Vec<u8>,
    wake_endpoints: Vec<u8>,
    s2r_notice: u8,
    cpu_started: Atomic<bool>,
    crashed: Atomic<bool>,
    sleeping: Atomic<bool>,
    sleep_stopped: Atomic<u32>,
    ap_idle: Atomic<bool>,
    sleep_wake: Mutex<Option<(u8, Device)>>,
}
impl AopData {
    fn ap_power(&self, on: bool) -> Result {
        self.fw.ap_on.set(on);
        if !on && self.fw.fault.get() == Fault::LateIdle { Err(ETIMEDOUT) } else { Ok(()) }
    }
}
'''

CHECKS = r'''
/// The endpoints of the T8132's AOP that the driver started: 0x20 to 0x2b.
const STARTED: u32 = 0xfff;
fn aop(fault: Fault) -> AopData {
    let fw = std::rc::Rc::new(Firmware {
        fault: Cell::new(fault),
        running: Cell::new(STARTED),
        answered: Cell::new(0),
        needless_starts: Cell::new(0),
        ap_on: Cell::new(true),
    });
    let count = AFK_ENDPOINT_COUNT as usize;
    AopData {
        dev: Device,
        rtkit: Mutex::new(Handle(fw.clone())),
        endpoints: (0..count).map(|i| Mutex::new(Endpoint { started: STARTED & (1 << i) != 0 })).collect(),
        call_turn: (0..count).map(|_| Mutex::new(())).collect(),
        ep_sleep: (0..count).map(|i| Answer(fw.clone(), i)).collect(),
        sleep_endpoints: Vec::new(),
        wake_endpoints: Vec::new(),
        s2r_notice: AOP_S2R_ENDPOINTS | AOP_S2R_AP_IDLE,
        cpu_started: Atomic::new(true),
        crashed: Atomic::new(false),
        sleeping: Atomic::new(false),
        sleep_stopped: Atomic::new(0),
        ap_idle: Atomic::new(false),
        sleep_wake: Mutex::new(None),
        fw,
    }
}
fn assert_back(d: &AopData) {
    assert_eq!(d.fw.running.get(), STARTED, "endpoints left stopped: {:#x}", STARTED & !d.fw.running.get());
    assert_eq!(d.fw.needless_starts.get(), 0, "starts of endpoints that never stopped");
    assert!(d.fw.ap_on.get());
    assert!(!d.sleeping.load(Acquire));
    assert_eq!(d.sleep_stopped.load(Relaxed), 0);
}
#[test]
fn sleep_and_wake() {
    let d = aop(Fault::None);
    assert_eq!(d.sleep_enter(false), Ok(()));
    assert_eq!(d.fw.running.get(), 0);
    assert!(!d.fw.ap_on.get());
    d.sleep_undo();
    assert_back(&d);
}
#[test]
fn late_stop_of_any_endpoint() {
    for ep in 0x20..0x2c {
        let d = aop(Fault::LateStop(ep));
        assert_eq!(d.sleep_enter(false), Err(ETIMEDOUT));
        assert_back(&d);
    }
}
#[test]
fn stop_not_sent() {
    for ep in 0x20..0x2c {
        let d = aop(Fault::FullMailbox(ep));
        assert_eq!(d.sleep_enter(false), Err(ETIMEDOUT));
        assert_back(&d);
    }
}
#[test]
fn late_idle_notice() {
    let d = aop(Fault::LateIdle);
    assert_eq!(d.sleep_enter(false), Err(ETIMEDOUT));
    assert_back(&d);
}
#[test]
fn wake_source_keeps_running_in_s2idle() {
    let d = aop(Fault::None);
    *d.sleep_wake.lock() = Some((0x22, Device));
    assert_eq!(d.sleep_enter(true), Ok(()));
    assert_eq!(d.fw.running.get(), 1 << 2);
    d.sleep_undo();
    assert_back(&d);
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=AOP, help='the aop.rs to test')
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        src, exe = Path(tmp, 'sleep.rs'), Path(tmp, 'sleep')
        src.write_text(program(args.source.read_text(), args.mutation))
        subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '--test',
                        '-o', exe, src], check=True)
        return subprocess.run([exe, '--test-threads=1']).returncode


if __name__ == '__main__':
    sys.exit(main())
