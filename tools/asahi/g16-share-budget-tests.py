#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the G16 engine's own admission code against a simulated GPU with several clients.

Copied from g16/engine.rs: the pick order, the overlap rules, can_queue_behind(), the hold branch
of publish_checked() and the limit on commands folded into one compute prefix. Slots, allocators
and the GPU are models: compute runs one command at a time in publication order, and a flight
retires when its last command ends. The checks:

- a compositor that draws beside heavy or light compute of another VM waits for the share budget
  and one command at most, once its first frame was held;
- the same while the compute client keeps opening queues that were never measured;
- compute without another VM's renders, or beside renders of its own VM, keeps its full depth,
  and gets it back when the compositor stops;
- heavy compute gets its turns beside a client that always has light compute ready.

--mutations also runs them against each mutant below and expects every one to fail.

Not shown: firmware or GPU execution, or real command times.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
G16 = ROOT / 'drivers/gpu/drm/asahi/g16'

FREE = ('command', 'sends_long_compute', 'long_compute_inflight_ns', 'scs_compute_conflict',
        'compute_uma_conflict', 'cross_vm_render_conflict')
ENGINE = ('rank', 'pick', 'share_left_us', 'share_more')
FIRMWARE = ('render_compute_conflict', 'needs_engine_drain', 'hold_cause', 'note_hold',
            'blocked_on_slot_headroom', 'can_queue_behind')
# Absent before the share budget: the checks must then fail on the waits, not on the build.
OPTIONAL = ('share_left_us', 'share_more')

MUTANTS = {
    'contention-not-noted': ('self.engine.contended_ns = now_ns();', ''),
    'admission-ignores-budget': ('&& e.share_left_us() != Some(0)', ''),
    'fold-ignores-budget': ('.min(self.engine.share_more(&job.queue))', ''),
    'budget-never-ends': ('>= SHARE_WINDOW_NS', '>= u64::MAX'),
    'unmeasured-costs-nothing': ('0 => SHARE_BUDGET_US,', '0 => 0,'),
    'unmeasured-folds-freely': ('            0 => 0,\n', '            0 => usize::MAX,\n'),
    'own-renders-count': ('.any(|f| f.computes != 0 && !Arc::ptr_eq(&f.job.vm, &job.vm))',
                          '.any(|f| f.computes != 0)'),
}


def block(text, start):
    """`text` from `start` to the end of the first braced block after it."""
    depth, end = 1, text.index('{', start) + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


def function(text, name):
    found = re.search(rf'^ *(?:pub\(crate\) )?fn {name}\(', text, re.M)
    if not found:
        if name in OPTIONAL:
            return ''
        raise RuntimeError(f'fn {name} not found')
    return block(text, found.start())


def between(text, start, end):
    begin = text.index(start)
    return text[begin:text.index(end, begin) + len(end)]


def fixture(mutation):
    engine = (G16 / 'engine.rs').read_text()
    hw = (G16 / 'hw.rs').read_text()
    if mutation:
        old, new = MUTANTS[mutation]
        if engine.count(old) != 1:
            raise RuntimeError(f'{mutation}: mutation site count {engine.count(old)}')
        engine = engine.replace(old, new)
    names = ('FLIGHTS', 'COMPUTE_PIPES', 'COMPUTE_UNITS', 'COMPUTE_SLOTS', 'LONG_COMPUTE_EMA_US',
             'LONG_COMPUTE_INFLIGHT_NS', 'LONG_COMPUTE_GAP_NS')
    sizes = '\n'.join(re.search(rf'^ *(pub\(crate\) const {n}: [^;]+;)', hw, re.M).group(1)
                      for n in names)
    consts = '\n'.join(re.findall(r'^const (?:AGE_TURNS|SHARE_\w+): u64 = [^;]+;', engine, re.M))
    parts = {
        'SIZES': sizes,
        'COMPUTE_FLIGHTS': function((G16 / 'params.rs').read_text(), 'compute_flights'),
        'NOTE_US': function((G16 / 'queue.rs').read_text(), 'note_compute_us'),
        'CONSTS': consts,
        'CAUSES': block(engine, engine.index('pub(crate) enum HoldCause')) + '\n'
                  + re.search(r'pub\(crate\) const COUNT: usize = \d+;', engine).group(0),
        'FREE': '\n'.join(function(engine, n) for n in FREE),
        'ENGINE': '\n'.join(function(engine, n) for n in ENGINE),
        'FIRMWARE': '\n'.join(function(engine, n) for n in FIRMWARE),
        'HOLD': block(engine, engine.index(
            'if !self.engine.flights.is_empty() && !self.can_queue_behind(&job) {')),
        'MORE': between(engine, 'let mut more_slots = free_c', ';').replace('let mut', 'let'),
    }
    return re.sub(r'/\*@(\w+)@\*/', lambda m: parts[m.group(1)], HARNESS)


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables)]
mod hw { pub mod sizes { /*@SIZES@*/ pub const RENDER_PAIRS: usize = 8; } }
mod params {
    use super::hw;
    /*@COMPUTE_FLIGHTS@*/
    pub(crate) fn render_flights() -> usize { 47 }
}
mod vm {
    pub struct Status;
    impl Status { pub fn get(&self) -> i32 { 0 } }
    pub struct VmState { pub id: usize, pub status: Status }
}
mod queue {
    use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
    pub struct QueueState {
        pub id: usize, pub priority: u32, pub turn: AtomicU64, pub compute_ewma_us: AtomicU32,
    }
    impl QueueState { /*@NOTE_US@*/ }
}
mod command { pub const RENDER: usize = 0; pub const COMPUTE: usize = 1; }
mod recovery { pub mod logic { pub fn next_ordinal(n: u64) -> Option<u64> { n.checked_add(1) } } }
mod engine {
    use super::{hw::sizes, params, queue::QueueState, vm::VmState};
    use std::cell::Cell;
    use std::sync::{atomic::{AtomicU32, AtomicU64, Ordering}, Arc};
    const EAGAIN: i32 = -11;
    /*@CONSTS@*/
    thread_local! { static NOW: Cell<u64> = Cell::new(1_000_000_000); }
    fn now_ns() -> u64 { NOW.with(|n| n.get()) }
    fn set_now(t: u64) { NOW.with(|n| n.set(t)) }

    struct RenderCommand;
    impl RenderCommand { fn mesh_output(&self) -> bool { false } }
    struct ComputeCommand { query_access: bool }
    impl ComputeCommand { fn is_rt(&self) -> bool { false } }
    enum Command { Render(RenderCommand), Compute(ComputeCommand) }
    #[derive(Clone, Copy)] struct Order { sequence: u64, wait_through: [Option<u64>; 2] }
    struct Wait { last_ordinal: [Option<u64>; 2], queue: Arc<QueueState> }
    struct Progress { sent: AtomicU32, since: AtomicU64 }
    impl Progress {
        fn sent(&self) -> u32 { self.sent.load(Ordering::Relaxed) }
        fn since(&self) -> u64 { self.since.load(Ordering::Relaxed) }
    }
    struct Resources { uma: u32 }
    impl Resources {
        fn compute_scs(&self) -> bool { false }
        fn compute_uma_mask(&self) -> u32 { self.uma }
        fn compute_slot_mask(&self) -> Result<u64, i32> { Ok(u64::MAX) }
        fn render_passes(&self) -> Result<usize, i32> { Ok(1) }
    }
    /// One command, `cost` ns long, submitted at `at`.
    struct Job {
        queue: Arc<QueueState>, vm: Arc<VmState>, progress: Progress, resources: Resources,
        commands: Vec<Command>, fw_waits: Vec<Wait>, cost: u64, at: u64,
    }
    impl Job {
        fn check_command_dependencies(&self, _: u32) -> Result<(), i32> { Ok(()) }
        fn command_order(&self, _: u32) -> Option<Order> { None }
    }
    struct Flight {
        job: Arc<Job>, group: Vec<Arc<Job>>, computes: u32, renders: u32, compute_pipe: u8,
        render_pair: u8, mesh_output: bool, doomed: bool, recovery_suspect: bool, initbm: bool,
        rt_compute: bool, compute_uma_mask: u32, has_timestamps: bool, first: usize,
        published_ns: u64, end: u64,
    }
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    /*@CAUSES@*/
    #[derive(Default)] struct Stats { hold: [u64; 3], hold_causes: [u64; COUNT] }
    #[derive(Default)] struct Engine {
        pending: Vec<Arc<Job>>, flights: Vec<Flight>, turn: u64, ordinal: u64, draw: u64,
        handoff_avoid_pipes: u32, handoff_avoid_pairs: u8, slot_wait: bool, held_wait: bool,
        long_compute_gap_ns: u64, compute_retired_ns: [u64; sizes::COMPUTE_PIPES],
        contended_ns: u64, stats: Stats,
    }
    struct Slots;
    impl Slots {
        fn compute_exhausted(&self) -> bool { false }
        fn render_exhausted(&self) -> bool { false }
        fn compute_uma_quarantined(&self, _: u32) -> bool { false }
        fn pass_available(&self, _: usize) -> bool { true }
    }
    struct Pools;
    impl Pools { fn exhausted(&self) -> bool { false } }

    /*@FREE@*/
    impl Engine { /*@ENGINE@*/ }

    struct Firmware { engine: Engine, slots: Slots, pools: Pools, cdm_free: u64, fs_free: u64 }
    impl Firmware {
        /*@FIRMWARE@*/
        // As on the M4 (hw.rs, t8132).
        fn render_beside_long_compute(&self) -> bool { false }
        fn render_can_pipeline(&self, _: &Arc<Job>) -> bool { true }
        fn render_pair_for(&self, vm: &Arc<VmState>) -> Option<usize> { Some(vm.id) }
        fn has_compute_pipe_for_vm(&self, _: &Arc<VmState>, _: u64, _: bool) -> bool { true }
        fn compute_handoff_pipe(&self, _: &Arc<Job>) -> Option<usize> { None }
        fn render_handoff_pair(&self, _: &Arc<Job>) -> Option<usize> { None }

        fn publish(&mut self) {
            while !self.engine.pending.is_empty() {
                let Some(index) = self.engine.pick() else { break; };
                let mut job = self.engine.pending[index].clone();
                /*@HOLD@*/
                self.publish_prefix(&job);
            }
        }
        /// The next command of `job`, and for compute what the engine folds behind it.
        fn publish_prefix(&mut self, job: &Arc<Job>) {
            let now = now_ns();
            let compute = matches!(job.commands[0], Command::Compute(_));
            self.engine.pending.retain(|j| !Arc::ptr_eq(j, job));
            let mut group = Vec::new();
            if compute {
                let active_computes: usize =
                    self.engine.flights.iter().map(|f| f.computes as usize).sum();
                let free_c = sizes::COMPUTE_UNITS - 1 - active_computes;
                let (ring_more, pipe_fold_cap, ooo_more) = (usize::MAX, usize::MAX, usize::MAX);
                /*@MORE@*/
                while group.len() < more_slots {
                    let Some(i) = self.engine.pending.iter()
                        .position(|j| Arc::ptr_eq(&j.queue, &job.queue)) else { break; };
                    group.push(self.engine.pending.remove(i));
                }
            }
            let cost = job.cost + group.iter().map(|j| j.cost).sum::<u64>();
            let free = if compute { &mut self.cdm_free } else { &mut self.fs_free };
            *free = (*free).max(now) + cost;
            let end = *free;
            self.engine.turn += 1;
            job.queue.turn.store(self.engine.turn, Ordering::Relaxed);
            self.engine.flights.push(Flight {
                job: job.clone(), computes: if compute { 1 + group.len() as u32 } else { 0 },
                renders: u32::from(!compute), group, compute_pipe: job.vm.id as u8,
                render_pair: job.vm.id as u8, mesh_output: false, doomed: false,
                recovery_suspect: false, initbm: false, rt_compute: false,
                compute_uma_mask: if compute { job.resources.uma } else { 0 },
                has_timestamps: false, first: 0, published_ns: now, end,
            });
        }
        /// Retires what ended by now and returns the finished jobs.
        fn retire(&mut self) -> Vec<Arc<Job>> {
            let (now, mut done) = (now_ns(), Vec::new());
            while let Some(i) = self.engine.flights.iter().position(|f| f.end <= now) {
                let f = self.engine.flights.remove(i);
                if f.computes != 0 {
                    let cost = f.job.cost + f.group.iter().map(|j| j.cost).sum::<u64>();
                    f.job.queue.note_compute_us((cost / u64::from(f.computes) / 1000) as u32);
                    self.engine.compute_retired_ns[f.compute_pipe as usize] = now;
                    if sends_long_compute(&f.job) {
                        self.engine.long_compute_gap_ns = now + sizes::LONG_COMPUTE_GAP_NS;
                    }
                }
                done.push(f.job.clone());
                done.extend(f.group);
            }
            done
        }
    }

    const US: u64 = 1_000;
    const MS: u64 = 1_000_000;
    const FRAME: u64 = 16_667 * US;

    /// A client keeps `depth` compute commands of `cost` queued, submitting a new batch when the
    /// last one is done (`refill`: one more for each one done), or draws once a frame.
    struct Client {
        vm: Arc<VmState>, queue: Arc<QueueState>, render: bool, cost: u64, depth: usize,
        refill: bool, new_queues: bool, until: u64, live: usize, waits: Vec<u64>, done: u64,
    }
    fn queue(id: usize) -> Arc<QueueState> {
        Arc::new(QueueState { id, priority: 2, turn: AtomicU64::new(0), compute_ewma_us: AtomicU32::new(0) })
    }
    fn client(vm: usize, render: bool, cost: u64, depth: usize) -> Client {
        Client {
            vm: Arc::new(VmState { id: vm, status: super::vm::Status }), queue: queue(0), render,
            cost, depth, refill: false, new_queues: false, until: u64::MAX, live: 0,
            waits: Vec::new(), done: 0,
        }
    }
    struct Sim { fw: Firmware, clients: Vec<Client>, start: u64, frame: u64, max_depth: usize }
    impl Sim {
        fn new(clients: Vec<Client>) -> Self {
            let mut clients = clients;
            for (i, c) in clients.iter_mut().enumerate() { c.queue = queue(i); }
            let start = now_ns();
            let engine = Engine::default();
            Sim { fw: Firmware { engine, slots: Slots, pools: Pools, cdm_free: 0, fs_free: 0 },
                  clients, start, frame: start + 5 * MS, max_depth: 0 }
        }
        fn submit(&mut self, i: usize) {
            let c = &mut self.clients[i];
            let command = if c.render { Command::Render(RenderCommand) }
                          else { Command::Compute(ComputeCommand { query_access: false }) };
            c.live += 1;
            self.fw.engine.pending.push(Arc::new(Job {
                queue: c.queue.clone(), vm: c.vm.clone(),
                progress: Progress { sent: AtomicU32::new(0), since: AtomicU64::new(self.fw.engine.turn) },
                resources: Resources { uma: 1 << c.vm.id }, commands: vec![command],
                fw_waits: Vec::new(), cost: c.cost, at: now_ns(),
            }));
            self.fw.publish(); // each arrival runs a publication pass
        }
        fn run(&mut self, ns: u64) {
            let stop = now_ns() + ns;
            while now_ns() < stop {
                for job in self.fw.retire() {
                    let i = self.clients.iter().position(|c| Arc::ptr_eq(&c.vm, &job.vm)
                        && c.render == matches!(job.commands[0], Command::Render(_))).unwrap();
                    let c = &mut self.clients[i];
                    c.live -= 1;
                    c.done += 1;
                    if c.render { c.waits.push(now_ns() - job.at - c.cost); }
                }
                self.fw.publish();
                let tick = now_ns() >= self.frame;
                if tick { self.frame += FRAME; }
                for i in 0..self.clients.len() {
                    let c = &mut self.clients[i];
                    if now_ns() >= c.until { continue; }
                    let n = if c.render { usize::from(tick && c.live == 0) }
                            else if c.refill || c.live == 0 { c.depth - c.live } else { 0 };
                    if n != 0 && c.new_queues { c.queue = queue(0); }
                    for _ in 0..n { self.submit(i); }
                }
                self.max_depth = self.max_depth
                    .max(self.fw.engine.flights.iter().map(|f| f.computes as usize).sum());
                let next = self.fw.engine.flights.iter().map(|f| f.end).min().unwrap_or(u64::MAX);
                set_now(next.min(self.frame).min(stop).max(now_ns()));
            }
        }
    }
    fn ms(ns: u64) -> f64 { ns as f64 / MS as f64 }

    pub fn main() {
        // What a client may publish at most ahead of a frame: the budget and one command.
        const BUDGET: u64 = 4 * MS;
        // A compositor beside a language model that submits its whole batch at once.
        for (what, cost, depth, fresh) in [
            ("prompt, 30 ms commands", 30 * MS, 40, false),
            ("prompt, 100 ms commands", 100 * MS, 40, false),
            ("tokens, 7 ms commands", 7 * MS, 12, false),
            ("many 0.5 ms commands", 500 * US, 60, false),
            ("30 ms commands, a new queue for each batch", 30 * MS, 40, true),
            ("0.5 ms commands, a new queue for each batch", 500 * US, 60, true),
        ] {
            let mut compute = client(1, false, cost, depth);
            compute.new_queues = fresh;
            let mut s = Sim::new(vec![compute, client(0, true, MS, 1)]);
            s.run(20_000 * MS);
            let waits = &s.clients[1].waits;
            let worst = waits[1..].iter().copied().max().unwrap();
            println!("{what}: frames {}, first wait {:.1} ms, longest after it {:.1} ms, compute done {}",
                     waits.len(), ms(waits[0]), ms(worst), s.clients[0].done);
            assert!(worst <= BUDGET + cost,
                    "{what}: a frame waited {:.1} ms for compute of another VM", ms(worst));
        }

        // Compute alone keeps every command published, and again once the compositor is quiet.
        let mut s = Sim::new(vec![client(1, false, 2 * MS, 60)]);
        s.run(1_000 * MS);
        assert!(s.max_depth >= 59, "compute alone lost its depth: {}", s.max_depth);
        let mut screen = client(0, true, MS, 1);
        screen.until = now_ns() + 1_000 * MS;
        let mut s = Sim::new(vec![client(1, false, 2 * MS, 60), screen]);
        s.run(2_000 * MS);
        s.max_depth = 0;
        s.run(1_000 * MS);
        assert!(s.max_depth >= 59, "the budget outlived the compositor: {}", s.max_depth);

        // Renders of the same VM do not start the budget.
        let vm = client(1, false, 60 * MS, 20);
        let mut game = client(1, true, MS, 1);
        game.vm = vm.vm.clone();
        let mut s = Sim::new(vec![vm, game]);
        s.run(5_000 * MS);
        assert!(s.fw.engine.contended_ns == 0, "renders of the same VM started the budget");

        // Heavy compute beside light compute that is always ready, and a compositor.
        let mut light = client(2, false, 100 * US, 32);
        light.refill = true;
        let mut s = Sim::new(vec![client(1, false, 30 * MS, 10), light, client(0, true, MS, 1)]);
        s.run(10_000 * MS);
        println!("heavy beside light compute: {} heavy, {} light", s.clients[0].done, s.clients[1].done);
        assert!(s.clients[0].done >= 100, "heavy compute starved: {}", s.clients[0].done);
        assert!(s.clients[1].done >= 1_000, "light compute starved: {}", s.clients[1].done);
    }
}
fn main() { engine::main(); println!("ok"); }
'''


def run(mutation, work):
    name = mutation or 'control'
    src, exe = Path(work) / f'{name}.rs', Path(work) / name
    src.write_text(fixture(mutation))
    build = subprocess.run(['rustc', '--edition=2021', '-O', '-C', 'overflow-checks=on',
                            '-o', str(exe), str(src)], capture_output=True, text=True)
    if build.returncode:
        raise RuntimeError(f'{name} does not compile:\n{build.stderr}')
    result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    return result.returncode, result.stdout + result.stderr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mutations', action='store_true')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='g16-share-budget-') as work:
        code, output = run(None, work)
        print(output.strip())
        if code:
            print('FAIL control')
            return 1
        print('PASS control')
        if not args.mutations:
            return 0
        with ThreadPoolExecutor(4) as pool:
            results = list(pool.map(lambda name: run(name, work), MUTANTS))
        killed = 0
        for name, (code, output) in zip(MUTANTS, results):
            if code and 'panicked at' in output:
                killed += 1
                lines = output.splitlines()
                at = next(i for i, line in enumerate(lines) if 'panicked at' in line)
                print(f'KILLED {name}: {lines[at + 1]}')
            else:
                print(f'SURVIVED {name}:\n{output}')
        print(f'{killed}/{len(MUTANTS)} mutants killed')
        return 0 if killed == len(MUTANTS) else 1


if __name__ == '__main__':
    raise SystemExit(main())
