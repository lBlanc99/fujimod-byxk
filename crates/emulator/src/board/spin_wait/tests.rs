//! Held spins on a board of AArch64 processors in ordered slices.
use super::*;
use fujimod_catalog_configuration::{RunCpuBackend, RunEngine};
use fujimod_emulator_cpu::Model;
use fujimod_emulator_devices::{Cx, Device, bus::ReadValidity, checkpoint::Checkpoint};
use serde_json::json;
use std::sync::{Arc, Mutex};

const CODE: u64 = 0x14000;
const FLAGS: u64 = 0x11000;
const GO: u64 = 0x11100;
const PROGRESS: u64 = 0x11200;

/// `cores` AArch64 processors that start at `entries[core]` with
/// `registers`, plus an unreleased Cortex-M4 companion as on XP5 boards,
/// whose presence gives the A-profile processors on-demand store hooks.
fn board(entries: &[u64], registers: impl Fn(usize) -> Vec<(Register, u64)>) -> Board {
    board_with(
        factory::Options::new(RunEngine::Unicorn).with_translation_cache_size_bytes(1024 * 1024),
        RunCpuBackend::default(),
        entries,
        registers,
    )
}

fn board_with(
    options: factory::Options,
    companion: RunCpuBackend,
    entries: &[u64],
    registers: impl Fn(usize) -> Vec<(Register, u64)>,
) -> Board {
    let bus = Bus::new(bus::Mode::Strict);
    board_on(options, companion, entries, registers, vec![], bus)
}

fn board_on(
    options: factory::Options,
    companion: RunCpuBackend,
    entries: &[u64],
    registers: impl Fn(usize) -> Vec<(Register, u64)>,
    peripherals: Vec<factory::Peripheral>,
    bus: Bus,
) -> Board {
    use factory::*;
    let mut processors: Vec<_> = entries
        .iter()
        .enumerate()
        .map(|(core, &pc)| {
            let mut values = vec![(Register::Pc, pc), (Register::Pstate, 0x3c5)];
            values.extend(registers(core));
            Processor {
                cpu_backend: Default::default(),
                model: Model::ArmV8A,
                registers: values,
                released: true,
                parked_until_sgi: false,
                rprofile: None,
                mprofile: None,
            }
        })
        .collect();
    processors.push(Processor {
        cpu_backend: companion,
        model: Model::CortexM4,
        registers: vec![],
        released: false,
        parked_until_sgi: false,
        rprofile: None,
        mprofile: Some(super::mprofile::Config {
            clock_hz: 1_000_000_000,
            board_ticks_per_second: 1_000_000_000,
            vector_base: 0x10000,
        }),
    });
    let graph = Graph {
        decoders: vec![],
        mappings: (0..processors.len())
            .map(|core| MemoryMap {
                core,
                address: 0x10000,
                physical: 0x10000,
                size: 0x8000,
                permissions: 7,
            })
            .collect(),
        processors,
        dma_mappings: vec![crate::board::memory::BusMapping::ram(0x10000, 0x8000)],
        ram: vec![Ram {
            base: 0x10000,
            size: 0x8000,
        }],
        peripherals,
        instructions_per_tick: Ratio::new(1, 1).unwrap(),
    };
    graph.build(options, bus, None).unwrap()
}

fn words(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

/// Three processors meet at a barrier over and over. Processor 0 leads each
/// round: it clears the flags, publishes the round in `GO` and joins; the
/// others wait for the round, set their flag and wait for every flag. The
/// leader clears the flags for its next round a few instructions after it
/// sees them all, which on hardware every waiting peer has seen by then.
fn barrier(enabled: bool) -> Board {
    let board = board(&[CODE; 3], |core| {
        vec![
            (Register::X(19), FLAGS),
            (Register::X(20), GO),
            (Register::X(21), core as u64),
            (Register::X(22), 1),
            (Register::X(23), 3),
            (Register::X(24), PROGRESS + 4 * core as u64),
        ]
    });
    board
        .write_physical(
            CODE,
            &words(&[
                0xb500_00d5, // cbnz x21, wait
                0xb900_027f, // str wzr, [x19]
                0xb900_067f, // str wzr, [x19, #4]
                0xb900_0a7f, // str wzr, [x19, #8]
                0xb900_0296, // str w22, [x20]
                0x1400_0004, // b arrive
                0xb940_0280, // wait: ldr w0, [x20]
                0x6b16_001f, // cmp w0, w22
                0x54ff_ffc1, // b.ne wait
                0x5280_0021, // arrive: mov w1, #1
                0xb835_7a61, // str w1, [x19, x21, lsl #2]
                0xd280_0002, // scan: mov x2, #0
                0xb862_7a61, // ldr w1, [x19, x2, lsl #2]
                0x34ff_ffc1, // cbz w1, scan
                0x9100_0442, // add x2, x2, #1
                0xeb17_005f, // cmp x2, x23
                0x54ff_ff81, // b.ne scan + 4
                0x1100_06d6, // add w22, w22, #1
                0xb900_0316, // str w22, [x24]
                0x17ff_ffed, // b start
            ]),
        )
        .unwrap();
    board.set_spin_waits(enabled);
    board
}

fn progress(board: &Board) -> Vec<u32> {
    (0..3)
        .map(|core| {
            let mut word = [0; 4];
            board.read_physical(PROGRESS + 4 * core, &mut word).unwrap();
            u32::from_le_bytes(word)
        })
        .collect()
}

#[test]
fn a_reused_barrier_strands_no_processor() {
    let mut held = barrier(true);
    held.run_until(400_000, 1000).unwrap();
    let rounds = progress(&held);
    assert!(
        rounds.iter().all(|&round| round > 100),
        "every processor keeps meeting the barrier: {rounds:?}"
    );
    let statistics = held.loop_statistics().unwrap();
    assert!(statistics[1]["loop_spin_wakes"].as_u64().unwrap() > 0);
    // Without held spins the leader clears the flags before a peer that
    // already ran its slice looks again, and the peer waits forever.
    let mut plain = barrier(false);
    plain.run_until(400_000, 1000).unwrap();
    let stranded = progress(&plain);
    assert!(
        stranded.iter().any(|&round| round < 10),
        "ordered slices strand a peer without held spins: {stranded:?}"
    );
}

/// Processor 0 spins until processor 1 sets a flag after a counted delay.
fn flag(enabled: bool) -> Board {
    let board = board(&[CODE + 0x100, CODE + 0x200], |_| {
        vec![(Register::X(19), FLAGS)]
    });
    load_flag_program(&board);
    board.set_spin_waits(enabled);
    board
}

fn load_flag_program(board: &Board) {
    board
        .write_physical(
            CODE + 0x100,
            &words(&[
                0xb940_0260, // ldr w0, [x19]
                0x34ff_ffe0, // cbz w0, . - 4
                0xd280_0aa5, // mov x5, #0x55
                0x1400_0000, // b .
            ]),
        )
        .unwrap();
    board
        .write_physical(
            CODE + 0x200,
            &words(&[
                0xd280_0500, // mov x0, #40
                0xf100_0400, // subs x0, x0, #1
                0x54ff_ffe1, // b.ne . - 4
                0x5280_0021, // mov w1, #1
                0xb900_0261, // str w1, [x19]
                0x1400_0000, // b .
            ]),
        )
        .unwrap();
}

/// A read watch keeps a Dynarmic A64 board out of fixed windows, so its
/// processors run in ordered slices and hold spins there. The peer's store
/// must reach the held processor through an on-demand store hook.
#[test]
fn a_dynarmic_a64_store_wakes_a_spin_held_beside_a_read_watch() {
    if !factory::dynarmic_a64_available() {
        return;
    }
    let mut board = board_with(
        factory::Options::new(RunEngine::Unicorn)
            .with_translation_cache_size_bytes(1024 * 1024)
            .with_parallel_windows(100)
            .unwrap()
            .with_dynarmic_a64()
            .unwrap(),
        RunCpuBackend::Dynarmic,
        &[CODE + 0x100, CODE + 0x200],
        |_| vec![(Register::X(19), FLAGS)],
    );
    load_flag_program(&board);
    board
        .set_execution_policy(ExecutionPolicy::Interactive)
        .unwrap();
    board.watch_reads(&[(FLAGS, 4)]).unwrap();
    board.run_until(5000, 50).unwrap();
    assert_eq!(board.interactive_window_count(), 0);
    let statistics = board.loop_statistics().unwrap();
    assert_eq!(statistics[0]["loop_spin_holds"], 1);
    // The store walks processor 0 out of its wait into the final branch to itself.
    assert_eq!(statistics[0]["loop_spin_rewalks"], 1);
    assert_eq!(board.store_hook_installs.get(), 1);
    assert_eq!(scalar(board.cpu(0).unwrap(), Register::X(5)).unwrap(), 0x55);
    // The loads of the held spin did not execute; those around it did.
    let (notes, dropped) = board.take_read_notes();
    assert_eq!(dropped, 0);
    assert!(!notes.is_empty());
    assert!(
        notes
            .iter()
            .all(|note| (note.core, note.pc) == (0, Some(CODE + 0x100)))
    );
}

#[test]
fn a_held_spin_leaves_where_running_it_would() {
    for quantum in [1, 3, 7, 50, 1000] {
        let mut held = flag(true);
        let mut plain = flag(false);
        for tick in [5, 40, 90, 120, 200, 5000] {
            held.run_until(tick, quantum).unwrap();
            plain.run_until(tick, quantum).unwrap();
            let left = held.complete_state().unwrap();
            let right = plain.complete_state().unwrap();
            if let Some(message) = left.diff(&right) {
                panic!("quantum={quantum} tick={tick}: {message}");
            }
        }
        assert_eq!(scalar(held.cpu(0).unwrap(), Register::X(5)).unwrap(), 0x55);
    }
}

/// A run can end while a processor still owes entries from a walk out of a
/// held spin: its registers are past them, but they are not yet on its
/// counter. A keyframe carries that debt, so a board that goes back to it
/// pays the same debt and ends where a board that never left does.
#[test]
fn a_keyframe_carries_the_debt_of_a_walk_out_of_a_spin() {
    let end = 60_000;
    let mut owed = 0;
    for tick in (1_000..end).step_by(1_337) {
        let mut stayed = barrier(true);
        stayed.run_until(tick, 1000).unwrap();
        stayed.run_until(end, 1000).unwrap();
        let mut returned = barrier(true);
        returned.run_until(tick, 1000).unwrap();
        let saved = returned.checkpoint(None).unwrap();
        if returned
            .state
            .borrow()
            .spins
            .debt
            .iter()
            .any(|&debt| debt != 0)
        {
            owed += 1;
        }
        // Run on, so the board's own debt moves, then go back.
        returned.run_until(tick + 777, 1000).unwrap();
        returned.restore_keyframe(&saved).unwrap();
        returned.run_until(end, 1000).unwrap();
        let expected = stayed.complete_state().unwrap();
        if let Some(message) = returned.complete_state().unwrap().diff(&expected) {
            panic!("restored at tick {tick}: {message}");
        }
    }
    assert!(owed > 0, "some keyframe is taken while a debt is owed");
}

#[test]
fn a_board_with_a_held_processor_neither_saves_nor_restores_a_keyframe() {
    let mut board = flag(true);
    board.run_until(5, 1000).unwrap();
    let saved = board.checkpoint(None).unwrap();
    // Core 0 waits for the flag core 1 has not written yet.
    board.spin_hold(0, true).unwrap();
    assert!(board.state.borrow().spins.any_held());
    let error = board.checkpoint(None).err().unwrap();
    assert!(error.contains("held in a spin"), "{error}");
    let error = board.restore_keyframe(&saved).err().unwrap();
    assert!(error.contains("held in a spin"), "{error}");
    assert!(board.state.borrow().spins.any_held());
}

#[test]
fn a_keyframe_with_the_wrong_number_of_spin_debts_is_refused_before_anything_changes() {
    let mut board = barrier(true);
    board
        .set_execution_policy(ExecutionPolicy::Interactive)
        .unwrap();
    board.run_until(5_000, 1000).unwrap();
    let mut saved = board.checkpoint(None).unwrap();
    board.set_execution_policy(ExecutionPolicy::Exact).unwrap();
    board.run_until(6_000, 1000).unwrap();
    let before = board.complete_state().unwrap();
    saved.spin_debt_mut().pop();
    let error = board.restore_keyframe(&saved).err().unwrap();
    assert!(error.contains("spin debt"), "{error}");
    assert_eq!(
        board.state.borrow().execution_policy,
        ExecutionPolicy::Exact
    );
    if let Some(message) = board.complete_state().unwrap().diff(&before) {
        panic!("a refused keyframe changed the board: {message}");
    }
    saved.spin_debt_mut().push(0);
    board.restore_keyframe(&saved).unwrap();
    assert_eq!(
        board.state.borrow().execution_policy,
        ExecutionPolicy::Interactive
    );
}

/// A block whose reset ends some ticks after the write that starts it. The
/// end is no deadline: the next access after it settles it, and the status
/// register then reads one more.
struct Reset {
    ends: Option<u64>,
    status: u64,
    length: u64,
    reads: Arc<Mutex<Vec<u64>>>,
}
impl Device for Reset {
    fn name(&self) -> &'static str {
        "test-reset"
    }
    fn read(&mut self, cx: &mut Cx<'_>, _: u64, _: u8) -> u64 {
        self.advance(cx);
        self.reads.lock().unwrap().push(cx.now());
        self.status
    }
    fn write(&mut self, cx: &mut Cx<'_>, _: u64, _: u8, _: u64) {
        // The end falls on every phase of the poll loop.
        self.ends = Some(cx.now() + self.length + self.status % 7);
    }
    fn advance(&mut self, cx: &mut Cx<'_>) {
        if self.ends.is_some_and(|at| at <= cx.now()) {
            self.ends = None;
            self.status += 1;
        }
    }
    fn read_without_advance(&self, _: u64, _: u8, now: u64) -> Option<u64> {
        self.ends.is_none_or(|at| now < at).then_some(self.status)
    }
    fn projected_value_until(&self, _: u64, _: u8) -> Option<ReadValidity> {
        Some(ReadValidity {
            before: self.ends.unwrap_or(u64::MAX),
            countdown_expiry: None,
        })
    }
    fn checkpoint(&self) -> Result<Checkpoint, String> {
        Checkpoint::encode(self.name(), &(self.ends, self.status))
    }
    fn save(&self) -> Value {
        json!({"ends": self.ends, "status": self.status})
    }
}

/// A clock whose edges are deadlines; its register counts them.
struct Edges(u64);
impl Device for Edges {
    fn name(&self) -> &'static str {
        "test-edges"
    }
    fn read(&mut self, _: &mut Cx<'_>, _: u64, _: u8) -> u64 {
        self.0
    }
    fn write(&mut self, _: &mut Cx<'_>, _: u64, _: u8, _: u64) {}
    fn next_deadline(&self, _: u64) -> Option<u64> {
        Some((self.0 + 1) * 97)
    }
    fn advance(&mut self, cx: &mut Cx<'_>) {
        while (self.0 + 1) * 97 <= cx.now() {
            self.0 += 1;
        }
    }
    fn checkpoint(&self) -> Result<Checkpoint, String> {
        Checkpoint::encode(self.name(), &self.0)
    }
    fn save(&self) -> Value {
        json!(self.0)
    }
}

const RESET: u64 = 0x800_0000;
const EDGES: u64 = 0x800_1000;

/// Processor 0 resets a block and polls its status through a read helper,
/// over and over. Processor 1 computes and stores, processor 2 also reads the
/// other device, whose accesses catch it up with the board's clock.
fn reset_board(length: u64, writer: &[u32]) -> (Board, Arc<Mutex<Vec<u64>>>) {
    let reads = Arc::new(Mutex::new(Vec::new()));
    let mut bus = Bus::new(bus::Mode::Strict);
    let device = Reset {
        ends: None,
        status: 0,
        length,
        reads: reads.clone(),
    };
    bus.register(0xff91_0000, 4, Box::new(device)).unwrap();
    bus.register(0xff91_1000, 4, Box::new(Edges(0))).unwrap();
    let peripherals = (0..3)
        .map(|core| factory::Peripheral {
            core,
            address: RESET,
            physical: 0xff91_0000,
            size: 0x2000,
        })
        .collect();
    let board = board_on(
        factory::Options::new(RunEngine::Unicorn).with_translation_cache_size_bytes(1024 * 1024),
        RunCpuBackend::default(),
        &[CODE, CODE + 0x100, CODE + 0x200],
        |core| {
            vec![
                (Register::X(19), [RESET, FLAGS, EDGES][core]),
                (Register::X(20), CODE),
            ]
        },
        peripherals,
        bus,
    );
    for (address, code) in [
        (
            CODE,
            &[
                0xb940_0274u32, // ldr w20, [x19]
                0xb900_0261,    // start: str w1, [x19]
                0xaa13_03e0,    // poll: mov x0, x19
                0x9400_000d,    // bl read
                0x6b14_001f,    // cmp w0, w20
                0x54ff_ffa0,    // b.eq poll
                0x2a00_03f4,    // mov w20, w0
                0x9100_06b5,    // add x21, x21, #1
                0x17ff_fff9,    // b start
            ][..],
        ),
        (CODE + 0x40, &[0xb940_0000, 0xd65f_03c0]), // read: ldr w0, [x0]; ret
        (CODE + 0x100, writer),
        (
            CODE + 0x200,
            &[
                0x9100_04a5, // add x5, x5, #1
                0x9100_04a5, // add x5, x5, #1
                0x9100_04a5, // add x5, x5, #1
                0xb940_0266, // ldr w6, [x19]
                0x17ff_fffc, // b . - 16
            ],
        ),
    ] {
        board.write_physical(address, &words(code)).unwrap();
    }
    (board, reads)
}

/// Where a run of `reset_board` ends.
struct Outcome {
    registers: Vec<u64>,
    state: state::BoardState,
    /// The ticks of the reads that settled a reset: the bus answers the
    /// others without the model's `read`.
    settled: Vec<u64>,
    /// The published device accesses of every processor.
    accesses: Vec<u64>,
    /// Reads left out while processor 0 was held.
    left_out: u64,
}

fn run_reset(length: u64, writer: &[u32], quantum: usize, ticks: &[u64], enabled: bool) -> Outcome {
    let (mut board, reads) = reset_board(length, writer);
    board.set_poll_loops(enabled);
    for &tick in ticks {
        board.run_until(tick, quantum).unwrap();
    }
    let registers = (0..3)
        .flat_map(|core| {
            let (state, _) = state_of(board.cpu(core).unwrap()).unwrap();
            state.x.into_iter().chain([state.pc, state.nzcv.into()])
        })
        .collect();
    let left_out = board.loop_statistics().unwrap()[0]["loop_spin_left_out_reads"]
        .as_u64()
        .unwrap_or(0);
    let settled = reads.lock().unwrap().clone();
    Outcome {
        registers,
        state: board.complete_state().unwrap(),
        settled,
        accesses: board.mmio_trap_callback_counts(),
        left_out,
    }
}

fn assert_same(held: &Outcome, plain: &Outcome, at: &str) {
    assert_eq!(held.registers, plain.registers, "{at}: registers");
    if let Some(message) = held.state.diff(&plain.state) {
        panic!("{at}: {message}");
    }
    assert_eq!(held.settled, plain.settled, "{at}: settled resets");
    assert_eq!(held.accesses, plain.accesses, "{at}: accesses");
}

/// Holding a processor that polls a device register while its peers run
/// leaves out reads and nothing else: every processor, device, deadline and
/// clock position is where running the loop puts it.
#[test]
fn a_poll_held_beside_running_peers_changes_nothing_but_the_reads_made() {
    let stores = [
        0x9100_04a5, // add x5, x5, #1
        0xb900_0265, // str w5, [x19]
        0x17ff_fffe, // b . - 8
    ];
    for quantum in [1, 3, 5, 7, 20, 100, 1000] {
        for ticks in [&[20_000][..], &[1, 2, 333, 2111, 2112, 11_001, 20_000][..]] {
            let at = format!("quantum {quantum}, ticks {ticks:?}");
            let plain = run_reset(1500, &stores, quantum, ticks, false);
            let held = run_reset(1500, &stores, quantum, ticks, true);
            assert_same(&held, &plain, &at);
            assert_eq!(plain.left_out, 0, "{at}");
            assert!(plain.settled.len() >= 9, "{at}: {:?}", plain.settled);
            assert!(
                held.left_out > plain.accesses[0] / 5,
                "{at}: left out {} of {}",
                held.left_out,
                plain.accesses[0]
            );
        }
    }
}

/// The reads that were made are still told apart from those left out.
#[test]
fn the_access_count_of_a_held_poll_is_the_reads_made_and_those_left_out() {
    let (mut board, _) = reset_board(1500, &[0x1400_0000]); // b .
    let histogram = access_histogram::new_for_test();
    board.access_histogram = Some(histogram.clone());
    board.state.borrow_mut().access_histogram = Some(histogram);
    board.set_poll_loops(true);
    board.run_until(20_000, 100).unwrap();
    let made: u64 = board
        .register_access_snapshot()
        .unwrap()
        .totals
        .iter()
        .filter(|(key, _)| key.core == 0)
        .map(|(_, totals)| totals.calls)
        .sum();
    let held = board.loop_statistics().unwrap()[0]["loop_spin_left_out_reads"]
        .as_u64()
        .unwrap();
    let fast_forwarded = board.state.borrow().polls.reads[0];
    assert!(held > made, "left out {held}, made {made}");
    assert_eq!(
        board.mmio_trap_callback_counts()[0],
        made + held + fast_forwarded
    );
}

/// Every slice of a short run is measured, then one in 61; a processor that
/// ran none has no host time.
#[test]
fn ordered_slices_publish_how_many_were_measured() {
    let (mut board, _) = reset_board(1500, &[0x1400_0000]); // b .
    board.set_poll_loops(false);
    let mut row = |tick, core: usize| {
        board.run_until(tick, 7).unwrap();
        board.execution_metrics()["ordered_slices_by_core"][core].clone()
    };
    let short = row(700, 0);
    assert!(short["slices"].as_u64().unwrap() > 60, "{short}");
    assert_eq!(short["measured_slices"], short["slices"]);
    assert!(short["host_duration_ns"].as_u64().unwrap() > 0, "{short}");
    let long = row(20_000, 0);
    let slices = long["slices"].as_u64().unwrap();
    assert!(slices > 1000, "{long}");
    assert_eq!(long["measured_slices"], 610 + (slices - 610).div_ceil(61));
    let parked = row(20_000, 3);
    assert_eq!(
        parked,
        json!({"core": 3, "slices": 0, "measured_slices": 0, "host_duration_ns": null})
    );
}

/// A slow first slice counts once, in a short run and in a long one.
#[test]
fn a_cold_first_slice_is_not_scaled() {
    use std::time::Duration;
    let mut slices = observation::OrderedSlices::default();
    let mut run = |until: u64| {
        while slices.slices < until {
            let length = if slices.slices == 0 { 1_000_000 } else { 1 };
            let elapsed = slices
                .measures_next()
                .then(|| Duration::from_micros(length));
            slices.completed(elapsed);
        }
        (slices.measured, slices.host_ns)
    };
    assert_eq!(run(1), (1, 1_000_000_000));
    assert_eq!(run(100), (100, 1_000_099_000));
    assert_eq!(run(61_000), (610 + 990, 1_060_999_000));
}

/// A peer rewrites the loop's branch while the processor is held in it. The
/// processor leaves the loop at the entry where running it would.
#[test]
fn a_store_into_the_code_of_a_held_poll_ends_it() {
    let patch = [
        0xd280_7d00, // mov x0, #1000
        0xf100_0400, // subs x0, x0, #1
        0x54ff_ffe1, // b.ne . - 4
        0x5284_03e1, // mov w1, #0x201f
        0x72ba_a061, // movk w1, #0xd503, lsl #16: nop
        0xb900_1681, // str w1, [x20, #0x14]
        0x1400_0000, // b .
    ];
    for quantum in [7, 20, 100] {
        let plain = run_reset(1 << 40, &patch, quantum, &[20_000], false);
        let held = run_reset(1 << 40, &patch, quantum, &[20_000], true);
        assert!(plain.registers[21] > 100, "processor 0 left the loop");
        assert_same(&held, &plain, &format!("quantum {quantum}"));
        assert!(held.left_out > 100, "left out {}", held.left_out);
    }
}

/// The reads a turn leaves out are counted from the walk's trace, wherever
/// the turn begins and ends and however many reads a round makes.
#[test]
fn the_reads_of_a_held_spin_are_those_its_entries_make() {
    let code = [
        0xb940_0260u32, // ldr w0, [x19]
        0xd503_201f,    // nop
        0xb940_0261,    // ldr w1, [x19]
        0x34ff_ffa0,    // cbz w0, . - 12
    ];
    for first in 0..code.len() as u64 {
        let start = a64_spin::State {
            pc: 4 * first,
            ..Default::default()
        };
        let entry = Cell::new(0);
        let reads = RefCell::new(Vec::new());
        let mut fetch = |pc: u64| {
            entry.set(entry.get() + 1);
            code.get((pc / 4) as usize).copied()
        };
        let mut load = |_, _| {
            reads.borrow_mut().push(entry.get() - 1);
            Some(0)
        };
        let Walk::Spin(spin) = a64_spin::walk(start, &mut fetch, &mut load, WALK) else {
            panic!("the loop spins from entry {first}");
        };
        let held = HeldRegister {
            address: 0,
            size: 4,
            value: 0,
            reads: reads.into_inner(),
        };
        let is_read = |entries: u64| matches!(spin.state_after(entries).pc, 0 | 8);
        for entries in 0..40 {
            let made = (0..entries).filter(|&entry| is_read(entry)).count() as u64;
            assert_eq!(held.reads_before(&spin, entries), made, "{first} {entries}");
            let next = (entries..).find(|&entry| is_read(entry)).unwrap();
            assert_eq!(held.next_read(&spin, entries), next - entries + 1);
        }
    }
}
