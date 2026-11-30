//! How busy the executors are, and the polls of their tasks, from the trace hooks of
//! `embassy-executor`.
//!
//! [`ExecutorTrace`] is registered as the trace hooks of the firmware, which therefore can't
//! register its own.

use embassy_executor::raw::trace::Trace;
use embassy_executor::raw::TaskRef;
use embassy_executor::ExecutorId;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

use crate::matter::utils::cell::RefCell;
use crate::matter::utils::sync::blocking::Mutex;
use crate::matter::utils::timers::{Duration, Instant};

/// The most executors kept track of.
pub const MAX_EXECUTORS: usize = 4;

/// The most tasks kept track of. The polls of other tasks count for their executor only.
pub const MAX_TASKS: usize = 32;

embassy_executor::trace_impl!(ExecutorTrace);

static STATE: Mutex<RefCell<State>, CriticalSectionRawMutex> =
    Mutex::new(RefCell::new(State::new()));

/// The trace hooks of `embassy-executor`; see the module docs.
pub struct ExecutorTrace;

impl ExecutorTrace {
    /// Visit the executors that have run.
    pub fn executors(mut f: impl FnMut(&ExecutorStats)) {
        for index in 0..MAX_EXECUTORS {
            let stats = STATE.lock(|state| state.borrow().executors[index].map(|e| e.stats()));

            if let Some(stats) = stats {
                f(&stats);
            }
        }
    }

    /// Visit the tasks that are alive.
    pub fn tasks(mut f: impl FnMut(&TaskStats)) {
        for index in 0..MAX_TASKS {
            let stats = STATE.lock(|state| state.borrow().tasks[index].map(|t| t.stats()));

            if let Some(stats) = stats {
                f(&stats);
            }
        }
    }
}

impl Trace for ExecutorTrace {
    fn poll_start(_executor: ExecutorId) {}

    fn task_new(executor: ExecutorId, task: TaskRef) {
        let name = task.metadata().name();

        STATE.lock(|state| state.borrow_mut().task_new(executor.get(), task, name));
    }

    fn task_end(_executor: ExecutorId, task: TaskRef) {
        STATE.lock(|state| state.borrow_mut().task_end(task));
    }

    fn task_exec_begin(executor: ExecutorId, _task: TaskRef) {
        let now = Instant::now().as_ticks();

        STATE.lock(|state| state.borrow_mut().task_exec_begin(executor.get(), now));
    }

    fn task_exec_end(executor: ExecutorId, task: TaskRef) {
        let now = Instant::now().as_ticks();

        STATE.lock(|state| state.borrow_mut().task_exec_end(executor.get(), task, now));
    }

    fn task_ready_begin(_executor: ExecutorId, _task: TaskRef) {}

    fn executor_idle(_executor: ExecutorId) {}

    fn idle() {}

    fn task_name_set(task: TaskRef, name: &'static str) {
        STATE.lock(|state| {
            if let Some(entry) = state.borrow_mut().task(task) {
                entry.name = Some(name);
            }
        });
    }

    fn task_priority_set(_task: TaskRef, _priority: u8) {}

    fn task_deadline_set(_task: TaskRef, _deadline: u64) {}
}

/// What an executor has done since it first ran.
#[derive(Debug, Clone)]
pub struct ExecutorStats {
    /// The executor, as `embassy-executor` numbers it.
    pub id: usize,
    /// When it first ran.
    pub since: Instant,
    /// How many times it polled a task.
    pub polls: u64,
    /// How long it spent polling tasks.
    pub busy: Duration,
}

/// What a task has done since it was spawned.
#[derive(Debug, Clone)]
pub struct TaskStats {
    /// The executor of the task, as `embassy-executor` numbers it.
    pub executor: usize,
    /// The task's name, if it has one.
    pub name: Option<&'static str>,
    /// How many times it was polled.
    pub polls: u64,
    /// How long its polls took, all together.
    pub busy: Duration,
    /// How long its longest poll took: the longest it kept its executor from the other tasks.
    pub longest_poll: Duration,
}

struct State {
    executors: [Option<ExecutorEntry>; MAX_EXECUTORS],
    tasks: [Option<TaskEntry>; MAX_TASKS],
}

impl State {
    const fn new() -> Self {
        Self {
            executors: [None; MAX_EXECUTORS],
            tasks: [None; MAX_TASKS],
        }
    }

    fn task_new(&mut self, executor: usize, task: TaskRef, name: Option<&'static str>) {
        let id = task_id(task);

        if let Some(slot) = self.tasks.iter_mut().find(|slot| slot.is_none()) {
            *slot = Some(TaskEntry {
                id,
                executor,
                name,
                polls: 0,
                busy: 0,
                longest_poll: 0,
            });
        }
    }

    fn task_end(&mut self, task: TaskRef) {
        let id = task_id(task);

        for slot in &mut self.tasks {
            if slot.is_some_and(|entry| entry.id == id) {
                *slot = None;
            }
        }
    }

    fn task_exec_begin(&mut self, executor: usize, now: u64) {
        if let Some(entry) = self.executor(executor, now) {
            entry.poll_started = now;
        }
    }

    fn task_exec_end(&mut self, executor: usize, task: TaskRef, now: u64) {
        let Some(entry) = self.executor(executor, now) else {
            return;
        };

        let elapsed = now.saturating_sub(entry.poll_started);

        entry.polls += 1;
        entry.busy += elapsed;

        if let Some(entry) = self.task(task) {
            entry.polls += 1;
            entry.busy += elapsed;
            entry.longest_poll = entry.longest_poll.max(elapsed);
        }
    }

    /// The entry of `executor`, added if it is new and there is room.
    fn executor(&mut self, executor: usize, now: u64) -> Option<&mut ExecutorEntry> {
        let index = self
            .executors
            .iter()
            .position(|slot| slot.is_some_and(|entry| entry.id == executor))
            .or_else(|| self.executors.iter().position(Option::is_none))?;

        Some(self.executors[index].get_or_insert(ExecutorEntry {
            id: executor,
            since: now,
            poll_started: now,
            polls: 0,
            busy: 0,
        }))
    }

    fn task(&mut self, task: TaskRef) -> Option<&mut TaskEntry> {
        let id = task_id(task);

        self.tasks.iter_mut().flatten().find(|entry| entry.id == id)
    }
}

/// Times are in ticks of the time driver.
#[derive(Clone, Copy)]
struct ExecutorEntry {
    id: usize,
    since: u64,
    poll_started: u64,
    polls: u64,
    busy: u64,
}

impl ExecutorEntry {
    fn stats(&self) -> ExecutorStats {
        ExecutorStats {
            id: self.id,
            since: Instant::from_ticks(self.since),
            polls: self.polls,
            busy: Duration::from_ticks(self.busy),
        }
    }
}

/// Times are in ticks of the time driver.
#[derive(Clone, Copy)]
struct TaskEntry {
    id: usize,
    executor: usize,
    name: Option<&'static str>,
    polls: u64,
    busy: u64,
    longest_poll: u64,
}

impl TaskEntry {
    fn stats(&self) -> TaskStats {
        TaskStats {
            executor: self.executor,
            name: self.name,
            polls: self.polls,
            busy: Duration::from_ticks(self.busy),
            longest_poll: Duration::from_ticks(self.longest_poll),
        }
    }
}

fn task_id(task: TaskRef) -> usize {
    task.as_raw().as_ptr() as usize
}
