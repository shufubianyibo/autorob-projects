//! Incremental bidirectional RRT-Connect. Every tick is bounded in primitive work,
//! including nearest scans, collision scans, and reconstruction. No renderer or IO.

use std::{fmt, num::NonZeroUsize};

use crate::sampling::Sampler;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeProgress {
    Running,
    Free,
    Blocked,
    Failed,
}

/// Space-specific geometry; an edge query must itself be resumable.
pub trait SearchSpace {
    type Point: Clone + PartialEq;
    type Edge;
    fn sample(&self, rng: &mut Sampler) -> Self::Point;
    fn distance(&self, a: &Self::Point, b: &Self::Point) -> f64;
    fn steer(&self, a: &Self::Point, b: &Self::Point, step: f64) -> Option<Self::Point>;
    fn edge(&self, a: &Self::Point, b: &Self::Point) -> Self::Edge;
    fn advance_edge(&self, edge: &mut Self::Edge) -> EdgeProgress;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlannerError {
    InvalidStep,
    InvalidLimits,
    InvalidStart,
    InvalidGoal,
}

impl fmt::Display for PlannerError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidStep => "step size must be finite, positive, and at most 1",
            Self::InvalidLimits => "work limit must be positive and node limit at least 2",
            Self::InvalidStart => "start must be in bounds and collision-free",
            Self::InvalidGoal => "goal must be in bounds and collision-free",
        })
    }
}

impl std::error::Error for PlannerError {}

#[derive(Clone, Copy, Debug)]
pub struct PlannerConfig {
    step: f64,
    max_work: usize,
    max_nodes: usize,
}

impl PlannerConfig {
    pub fn new(step: f64, max_work: usize, max_nodes: usize) -> Result<Self, PlannerError> {
        if !step.is_finite() || step <= 0.0 || step > 1.0 {
            return Err(PlannerError::InvalidStep);
        }
        if max_work == 0 || max_nodes < 2 {
            return Err(PlannerError::InvalidLimits);
        }
        Ok(Self {
            step,
            max_work,
            max_nodes,
        })
    }

    pub fn step_size(self) -> f64 {
        self.step
    }
    pub fn work_limit(self) -> usize {
        self.max_work
    }
    pub fn node_limit(self) -> usize {
        self.max_nodes
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Root {
    Start,
    Goal,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Node<P> {
    point: P,
    parent: Option<usize>,
}

impl<P: Clone> Node<P> {
    pub fn point(&self) -> P {
        self.point.clone()
    }
    pub fn state(&self) -> &P {
        &self.point
    }
    pub fn parent(&self) -> Option<usize> {
        self.parent
    }
}

#[derive(Clone, Debug)]
pub struct Tree<P> {
    root: Root,
    nodes: Vec<Node<P>>,
}

impl<P> Tree<P> {
    pub fn root(&self) -> Root {
        self.root
    }
    pub fn nodes(&self) -> &[Node<P>] {
        &self.nodes
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    Work,
    Nodes,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Running,
    Solved,
    Exhausted(Limit),
    Cancelled,
    Failed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtendStatus {
    Trapped,
    Advanced,
    Reached,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Extension {
    pub root: Root,
    pub status: ExtendStatus,
    pub node: Option<usize>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Statistics {
    pub work: usize,
    pub samples: usize,
    pub extensions: usize,
    pub swaps: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Sample,
    Nearest,
    CheckEdge,
    Trace,
    Assemble,
    Finished,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TickReport {
    pub work: usize,
    pub status: Status,
    pub phase: Phase,
}

#[derive(Clone, Copy, Debug)]
enum Purpose {
    Extend,
    Connect { anchor: usize },
}

enum State<S: SearchSpace> {
    Sample,
    Nearest {
        tree: usize,
        target: S::Point,
        purpose: Purpose,
        cursor: usize,
        best: usize,
        distance: f64,
    },
    CheckEdge {
        tree: usize,
        parent: usize,
        target: S::Point,
        candidate: S::Point,
        purpose: Purpose,
        edge: S::Edge,
    },
    Trace {
        tree: usize,
        cursor: Option<usize>,
    },
    Assemble {
        half: usize,
        cursor: usize,
    },
    Finished,
}

pub struct Engine<S: SearchSpace> {
    space: S,
    config: PlannerConfig,
    sampler: Sampler,
    trees: [Tree<S::Point>; 2], // Identities never swap; only `active` changes.
    active: usize,
    state: State<S>,
    status: Status,
    stats: Statistics,
    last_extension: Option<Extension>,
    halves: [Vec<usize>; 2],
    path: Vec<S::Point>,
}

impl<S: SearchSpace> Engine<S> {
    pub(crate) fn new(
        space: S,
        start: S::Point,
        goal: S::Point,
        seed: u64,
        config: PlannerConfig,
    ) -> Self {
        let same = start == goal;
        Self {
            space,
            config,
            sampler: Sampler::new(seed),
            trees: [
                Tree {
                    root: Root::Start,
                    nodes: vec![Node {
                        point: start.clone(),
                        parent: None,
                    }],
                },
                Tree {
                    root: Root::Goal,
                    nodes: vec![Node {
                        point: goal,
                        parent: None,
                    }],
                },
            ],
            active: 0,
            state: if same { State::Finished } else { State::Sample },
            status: if same {
                Status::Solved
            } else {
                Status::Running
            },
            stats: Statistics::default(),
            last_extension: None,
            halves: [Vec::new(), Vec::new()],
            path: if same { vec![start] } else { Vec::new() },
        }
    }

    pub fn space(&self) -> &S {
        &self.space
    }
    pub fn trees(&self) -> &[Tree<S::Point>; 2] {
        &self.trees
    }
    pub fn status(&self) -> Status {
        self.status
    }
    pub fn statistics(&self) -> Statistics {
        self.stats
    }
    pub fn last_extension(&self) -> Option<Extension> {
        self.last_extension
    }
    pub fn path(&self) -> Option<&[S::Point]> {
        (self.status == Status::Solved).then_some(self.path.as_slice())
    }

    /// Stop an unfinished local search. Completed results remain unchanged. This
    /// does not implement or imply any course Follow Trajectory action protocol.
    pub fn cancel(&mut self) {
        if self.status == Status::Running {
            self.status = Status::Cancelled;
            self.state = State::Finished;
            self.path.clear();
        }
    }

    pub fn phase(&self) -> Phase {
        match self.state {
            State::Sample => Phase::Sample,
            State::Nearest { .. } => Phase::Nearest,
            State::CheckEdge { .. } => Phase::CheckEdge,
            State::Trace { .. } => Phase::Trace,
            State::Assemble { .. } => Phase::Assemble,
            State::Finished => Phase::Finished,
        }
    }

    /// At most `budget` operations: a sample, one vertex-distance check,
    /// one space-specific edge quantum, one append/transition, one parent hop, or output node.
    /// Vec growth is amortized; this is an operation bound, not a real-time deadline.
    /// Stops at an outer-attempt boundary even if work budget remains.
    pub fn tick(&mut self, budget: NonZeroUsize) -> TickReport {
        let mut work = 0;
        while work < budget.get() && self.status == Status::Running {
            self.stats.work += 1;
            work += 1;
            self.work_one();
            if self.status == Status::Running && self.stats.work >= self.config.max_work {
                self.exhaust(Limit::Work);
            }
            // One callback may resume/finish the current outer RRT-Connect attempt,
            // but never starts another sample after that attempt ends.
            if matches!(self.state, State::Sample) {
                break;
            }
        }
        TickReport {
            work,
            status: self.status,
            phase: self.phase(),
        }
    }

    fn nearest(&mut self, tree: usize, target: S::Point, purpose: Purpose) {
        self.state = State::Nearest {
            tree,
            target,
            purpose,
            cursor: 0,
            best: 0,
            distance: f64::INFINITY,
        };
    }

    fn begin_edge(&mut self, tree: usize, parent: usize, target: S::Point, purpose: Purpose) {
        let from = &self.trees[tree].nodes[parent].point;
        if from == &target {
            self.finish_extension(tree, target, purpose, ExtendStatus::Reached, Some(parent));
            return;
        }
        if let Some(candidate) = self.space.steer(from, &target, self.config.step) {
            let edge = self.space.edge(from, &candidate);
            self.state = State::CheckEdge {
                tree,
                parent,
                target,
                candidate,
                purpose,
                edge,
            };
        } else {
            self.finish_extension(tree, target, purpose, ExtendStatus::Trapped, None);
        }
    }

    fn finish_extension(
        &mut self,
        tree: usize,
        target: S::Point,
        purpose: Purpose,
        status: ExtendStatus,
        node: Option<usize>,
    ) {
        self.stats.extensions += 1;
        self.last_extension = Some(Extension {
            root: self.trees[tree].root,
            status,
            node,
        });
        match (purpose, status) {
            (_, ExtendStatus::Trapped) => {
                self.active = 1 - self.active;
                self.stats.swaps += 1;
                self.state = State::Sample;
            }
            (Purpose::Extend, _) => {
                let anchor = node.expect("accepted extension has a node");
                let target = self.trees[tree].nodes[anchor].point.clone();
                self.nearest(1 - tree, target, Purpose::Connect { anchor });
            }
            (Purpose::Connect { .. }, ExtendStatus::Advanced) => {
                // Along this same ray the new vertex is now nearest to the target.
                self.begin_edge(tree, node.expect("advanced node"), target, purpose);
            }
            (Purpose::Connect { anchor }, ExtendStatus::Reached) => {
                let mut meeting = [anchor; 2];
                meeting[tree] = node.expect("reached node");
                self.halves = [Vec::new(), Vec::new()];
                // Store the goal meeting index until the start half is traced.
                self.halves[1].push(meeting[1]);
                self.state = State::Trace {
                    tree: 0,
                    cursor: Some(meeting[0]),
                };
            }
        }
    }

    fn exhaust(&mut self, limit: Limit) {
        self.status = Status::Exhausted(limit);
        self.state = State::Finished;
    }

    fn work_one(&mut self) {
        match std::mem::replace(&mut self.state, State::Finished) {
            State::Sample => {
                self.stats.samples += 1;
                let target = self.space.sample(&mut self.sampler);
                self.nearest(self.active, target, Purpose::Extend);
            }
            State::Nearest {
                tree,
                target,
                purpose,
                cursor,
                mut best,
                mut distance,
            } => {
                if cursor == self.trees[tree].nodes.len() {
                    self.begin_edge(tree, best, target, purpose);
                } else {
                    let d = self
                        .space
                        .distance(&self.trees[tree].nodes[cursor].point, &target);
                    if d < distance {
                        best = cursor;
                        distance = d;
                    }
                    self.state = State::Nearest {
                        tree,
                        target,
                        purpose,
                        cursor: cursor + 1,
                        best,
                        distance,
                    };
                }
            }
            State::CheckEdge {
                tree,
                parent,
                target,
                candidate,
                purpose,
                mut edge,
            } => match self.space.advance_edge(&mut edge) {
                EdgeProgress::Running => {
                    self.state = State::CheckEdge {
                        tree,
                        parent,
                        target,
                        candidate,
                        purpose,
                        edge,
                    }
                }
                EdgeProgress::Blocked => {
                    self.finish_extension(tree, target, purpose, ExtendStatus::Trapped, None)
                }
                EdgeProgress::Failed => {
                    self.status = Status::Failed;
                    self.state = State::Finished;
                }
                EdgeProgress::Free => {
                    if self.trees.iter().map(|t| t.nodes.len()).sum::<usize>()
                        >= self.config.max_nodes
                    {
                        self.exhaust(Limit::Nodes);
                    } else {
                        let node = self.trees[tree].nodes.len();
                        let result = if candidate == target {
                            ExtendStatus::Reached
                        } else {
                            ExtendStatus::Advanced
                        };
                        self.trees[tree].nodes.push(Node {
                            point: candidate,
                            parent: Some(parent),
                        });
                        self.finish_extension(tree, target, purpose, result, Some(node));
                    }
                }
            },
            State::Trace { tree, cursor } => {
                if let Some(node) = cursor {
                    self.halves[tree].push(node);
                    self.state = State::Trace {
                        tree,
                        cursor: self.trees[tree].nodes[node].parent,
                    };
                } else if tree == 0 {
                    let goal_meeting = self.halves[1].pop().expect("goal meeting saved");
                    self.state = State::Trace {
                        tree: 1,
                        cursor: Some(goal_meeting),
                    };
                } else {
                    self.state = State::Assemble { half: 0, cursor: 0 };
                }
            }
            State::Assemble { half, cursor } => {
                if cursor == self.halves[half].len() {
                    if half == 0 {
                        // Goal half starts at the same meeting configuration; skip it.
                        self.state = State::Assemble { half: 1, cursor: 1 };
                    } else {
                        self.status = Status::Solved;
                        self.state = State::Finished;
                    }
                } else {
                    let index = if half == 0 {
                        self.halves[0].len() - 1 - cursor
                    } else {
                        cursor
                    };
                    let node = self.halves[half][index];
                    self.path.push(self.trees[half].nodes[node].point.clone());
                    self.state = State::Assemble {
                        half,
                        cursor: cursor + 1,
                    };
                }
            }
            State::Finished => {}
        }
    }
}
