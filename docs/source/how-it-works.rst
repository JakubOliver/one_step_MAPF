###############################
 How the one-step solver works
###############################

The project focuses to answer a question whether is a possible to create one-step
priority free solver based on logical programming, which will solve big or fast enough
instances of MAPF (Multi-Agent Path Finding) problem. The separate priority-planning
algorithm provides a baseline. This page describes the implementation on the main
branch; the :doc:`research diary <research-progress>` follows how it developed.

The CSP implementation separates the run loop, group solver, candidate evaluation,
corridor decisions and recovery orchestration. Template implementations live in internal
headers so the agent variants can share them.

.. graphviz::

    digraph iteration {
       rankdir=LR;
       node [shape=box, style="rounded,filled", fillcolor="#edf5ff"];
       positions [label="Current positions"];
       groups [label="Find interacting\ngroups"];
       candidates [label="Generate moves\nand their costs"];
       solve [label="Choose compatible\nmoves per group"];
       move [label="Apply one step"];
       positions -> groups -> candidates -> solve -> move;
       move -> positions [label="repeat"];
    }

**********************
 Map, agents and time
**********************

The input is a grid with static obstacles and a start and goal for each agent. At each
time step an agent can wait or move to an orthogonally adjacent (north, south, west,
east) free cell. All agents make a step simultaneously. They must not occupy the same
cell at the same time, and two agents cannot exchange positions in one step. In an graph
language they cannot occupy same vertex and use same edge in the same turn (generation).
An agent already at its goal can leave it to let another agent pass.

*****************************************
 Grouping: who needs to decide together?
*****************************************

Solving for every agent in a single model can be unnecessarily expensive, or even
reasonable impossible for bigger instances. Two agents need to be connected if they can
choose the same destination in the next step. Adjacency also covers the possibility of
swapping their positions. Agents connected directly or through others form a group,
found with breadth-first search. Groups are recomputed at each step as agents move.

For example, if A can interact with B and B with C, all three must be in the same group
even when A and C cannot interact directly. Otherwise, a decision made for B could
conflict with a decision in another group.

The map matters as well as the distance between agents. Consider ``A . B``, where the
dot is a free cell: both agents could move into that cell, so they must be connected. If
it is a wall instead (``A # B``), there is no shared destination for this pair in one
step. The grouping also keeps the relevant pairs for building the CSP constraints. The
obstacle-aware change is described in `PR #30
<https://github.com/JakubOliver/one_step_MAPF/pull/30>`_.

The first grouping implementation did not always join all connected agents; this could
create conflicts across groups and lose an agent. The BFS correction is described in `PR
#7 <https://github.com/JakubOliver/one_step_MAPF/pull/7>`_. Grouping describes possible
interaction in **one** step, not something permanent that is shared across generations
in computation.

The resulting components are independent for the current step, but it is still an open
performance question how best to process them:

- **Parallel processing:** independent groups could be solved concurrently. Starting or
  scheduling work has a cost, so small groups may be faster to process sequentially.
  Benchmarks should investigate the threshold for parallel work, the distribution of
  group sizes, and a fixed worker pool versus other scheduling strategies. See `issue
  #27 <https://github.com/JakubOliver/one_step_MAPF/issues/27>`_.
- **Combining small groups:** the smallest independent groups expose the most
  parallelism, but each CSP invocation has setup overhead. Combining several independent
  small groups into one model might reduce that overhead at the cost of a larger solve
  and less parallelism. This tradeoff needs measurement; isolated agents and completed
  groups already have special handling. See `issue #28
  <https://github.com/JakubOliver/one_step_MAPF/issues/28>`_.

Another point of view is that we try to make groups smaller and smaller, because when
the group is small enough we can then process it without even running CSP. Because
groups with one agents can be solved with choosing move with best fitness, this could
greedy/heuristic approach could probably be also used for bigger groups, for example
when two agents are only passing by, so we do no need to resolve some conflict.

In later stages of algorithm there is another benefit of smaller groups, because we do
not need to process groups where all agents are already at their goals. And with smaller
groups probability of this is higher.

Agents at the goal can even make the groups smaller because when we have instance ``A .
B``, and A is already at the goal, then we can create two groups, because without
outside pressure the optimum for A is to stay at the goal and B can move only to
adjacent cell (the middle cell), so we do not get an conflict.

Group can be represented also as an strongly connected component in the graph of
possible occupations in the future step. This also bring up different than matrix/grid
representation of the map, because we also can use some graph based, for which is this
characteristic of groups even better, but brings up some technical overhead etc.

*****************************
 Encoding one group as a CSP
*****************************

A constraint satisfaction problem (CSP) specifies variables, the values they can take,
and rules that valid combinations must satisfy. Here the project uses OR-Tools CP-SAT to
optimize such a model:

- Each agent has a variable for its next position. Its domain contains the current cell
  and valid neighboring cells; blocked or out-of-bounds cells are excluded. A cell is
  encoded as ``x + y * map_width``.
- A candidate index links each position to its precomputed fitness cost.
- Agents whose possible destinations overlap receive an all-different constraint,
  preventing two agents from choosing the same cell.
- For relevant adjacent pairs, a forbidden assignment prevents exchanging their current
  cells. Distinct destinations alone would not prevent a swap.
- The objective minimizes the sum of the selected candidate costs in the group.

Mathematical formulation
========================

For a group :math:`G`, let :math:`p_i` be the current position of agent :math:`i`, and
let :math:`N(p_i)` be its adjacent cells. Its next-position variable :math:`q_i` has
domain

.. math::

    q_i \in D_i = \{p_i\} \cup N(p_i), \qquad i \in G.

In the solver, each cell :math:`(x,y)` is encoded as the integer :math:`x + yW`, where
:math:`W` is the map width.

To exclude vertex collisions and edge swaps, a valid assignment satisfies

.. math::

    q_i &\ne q_j, \\
    \neg\bigl((q_i = p_j) \land (q_j = p_i)\bigr),
    \qquad i,j \in G,\; i < j.

These equations describe the logical conditions for all pairs. The actual model uses
``AllDifferent`` for components of overlapping domains and adds forbidden swap
assignments only where the swap is possible. Pairs whose domains cannot conflict need no
explicit pairwise constraint.

- This more effective encoding was not present in the first versions, where we created
  these formulas for each agent in the groups. Which is also correct from the CSP point
  of view, but these formulas are not necessary and gives another complexity and
  overhead to the solver. With smarter encoding we saw major improvements in resolving
  bigger maps (to be more precise the factor is density of the agents rather than size)
  where for example at the map `empty-32x32`, so empty 32x32 grid, with over 500 agents
  with the first encoding the solver was not usable, but with the smarter one we can get
  around one second per iteration.

For each agent, the model enumerates candidates :math:`d_{i,0},\ldots, d_{i,m_i-1}` and
their corresponding costs :math:`c_{i,0},\ldots, c_{i,m_i-1}`. A candidate index
:math:`k_i` connects position and cost:

.. math::

    k_i &\in \{0,\ldots,m_i-1\}, \\
    q_i &= d_{i,k_i}, \\
    z_i &= c_{i,k_i}.

CP-SAT encodes these last two relations with element constraints. Costs are calculated
for each candidate before solving; they include the selected fitness and, when enabled,
the memory penalty. The objective is

.. math::

    \min \sum_{i\in G} z_i.

For example, the default linear fitness for candidate position :math:`q_i` is
:math:`2\,\operatorname{dist}(q_i,g_i) + [q_i=p_i]`, where :math:`g_i` is the goal and
the bracket equals 1 for waiting and 0 otherwise. The selected distance can be Manhattan
or a static-map shortest-path distance. Other fitness functions and optional memory
penalties change the candidate costs; their exact definitions are listed in
:doc:`approaches`.

The model is used for groups with multiple agents unless all are already at their goals.
Those complete groups wait, while a single agent is evaluated directly without
constructing a CP-SAT model.

The objective is optimal for the **current group and current step**. It does not
optimize complete paths or prove that agents will eventually reach their goals.
Independent groups have no possible one-step collision between them.

******************************
 Fitness, distance and memory
******************************

Fitness expresses which valid step the solver prefers; lower is better. The cost is
built from two separate choices:

- **Distance:** Manhattan distance is cheap but ignores obstacles. A shortest path
  distance accounts for static obstacles, but not other agents. The project offers full
  BFS precomputation and experimental on-demand searches.
- **Transformation:** linear, square-root, squared, piecewise, logarithmic and random
  variants assign different costs to distances and waiting. A convex transformation can
  give distant agents more weight; a concave one discounts larger distances. The random
  variant has its own wait behavior, so it is not simply noise added to the linear
  fitness.

The :doc:`approaches` page gives the exact functions and options. One subtlety is that
penalties and fitness functions have different scales: a memory penalty of one does not
have the same relative effect for every fitness.

Optional bounded memory records recently departed positions and penalizes a return to
one of them. Waiting does not add a position to that memory. A separate option forbids
returning to the immediately preceding position; after a wait, returning is permitted.
Both mechanisms encourage exploration but can still leave agents waiting or cycling.

*******************************
 Special cases and performance
*******************************

A group with one agent can choose its cheapest valid candidate directly, without
creating a CSP model. A group whose agents are all at their goals waits without invoking
the solver. These decisions are made only after grouping: an agent at its goal can still
be moved out of the way if it shares a group with an unfinished agent.

The model reuses interaction pairs identified by grouping. It creates swap constraints
only for pairs that can actually exchange positions, and separates independent
overlapping-domain components when applying all-different. These changes reduce
unnecessary model construction.

*********************************
 Why one-step decisions can fail
*********************************

A locally attractive step may lead into a deadlock, oscillation or a narrow corridor
where opposing agents cannot pass. Even an exact shortest path around walls ignores the
future actions of other agents. Penalizing revisits helps in some cases but does not
prove convergence. The :doc:`gallery` illustrates observed cases, while
:doc:`research-progress` records the experiments and open questions.

*************************************************
 Why independent optimization works for one step
*************************************************

Let :math:`G_1,\ldots,G_k` be groups with feasible candidate combinations
:math:`X_1,\ldots,X_k`. If there are no constraints between groups and each candidate
cost is fixed before solving, the total objective is a sum of group costs. Therefore

.. math::

    \min_{x\in X_1\times\cdots\times X_k} \sum_j F_j(x_j)
    = \sum_j \min_{x_j\in X_j} F_j(x_j).

Every global choice costs at least the sum of the individual minima. Choosing one
minimizer from each group reaches that sum, so a second optimization over their optima
cannot improve this one-step objective. This argument depends on complete interaction
detection, a product of feasible sets and an additive objective. Costs or constraints
depending on *chosen moves* in another group would require extending the interaction
graph or changing the decomposition. It says nothing about optimal complete trajectories
or eventual arrival.

*********************************
 Two graphs inside one iteration
*********************************

There is a subtle difference between the groups and the components used for vertex
constraints. Grouping conservatively records pairs that can interact based on position
and obstacles. Inside the solver the actual domains can be smaller, for example when
immediate returns are forbidden. A second graph joins pairs whose actual destination
domains overlap. The implementation uses a union-find structure to create one
``AllDifferent`` constraint per component of this second graph. Swap constraints are
checked separately against the recorded pairs.

For example, A can share a candidate cell with B, and B with C. The three can share one
``AllDifferent`` even if A's and C's domains are disjoint: the constraint between those
two adds no restriction because their values cannot collide. The grouping records all
interaction edges, including edges between already visited agents, not just the BFS
discovery tree. Otherwise a cycle of interactions could leave out a necessary collision
check.

An alternative is one inequality for each pair with overlapping domains, or a single
``AllDifferent`` for the entire group. Both are possible formulations; whether a smaller
model or a global constraint performs better depends on the solver and instance. No
speedup should be inferred without benchmarking. See `PR #30
<https://github.com/JakubOliver/one_step_MAPF/pull/30>`_.

**********************************
 What fitness actually trades off
**********************************

The solver does not simply count how many agents move closer. It compares the sum of
numerical costs. With the linear cost, improving a distance by one reduces its distance
contribution by two. Moving three goal agents one cell away raises that contribution by
six. A single agent moving one cell closer cannot compensate for those three changes
through distance alone. Waiting penalties and other terms may change the comparison, but
a tiny incentive to move cannot generally express the future benefit of clearing an
entire chain.

Conversely, rewarding exploration too much may make agents leave their goals
unnecessarily. This is why push-out behavior needs examples involving both a single
blocked agent and a chain, rather than testing only isolated agents. See `issue #5
<https://github.com/JakubOliver/one_step_MAPF/issues/5>`_ and `issue #23
<https://github.com/JakubOliver/one_step_MAPF/issues/23>`_.

Even changing only the distance transformation changes several things at once. For
linear fitness, moving from distance 10 to 9 changes the distance cost by 2; for squared
fitness, it changes from 200 to 162, a difference of 38. A memory penalty of 1 therefore
represents a different relative incentive. The same issue occurs with wait penalties and
the much larger scale of the square root and logarithm variants. Comparing the shapes
fairly requires choosing a reference distance range and calibrating penalties relative
to a typical one-step cost change. The current parameters are experimental; calibration
is a proposed evaluation method, not an implemented automatic adjustment.

**************************************
 Distance fields and repeated queries
**************************************

For one goal on an unweighted four-neighbor grid, a reverse BFS computes the distance to
every reachable cell in time proportional to the traversable grid and its edges. Agents
sharing a goal can share the resulting field (sharing goal is not valid in classic MAPF,
but it can be a valid configuration for example for online MAPF). The up-front work and
memory grow with the number of distinct goals; subsequent queries are inexpensive
lookups.

Static distance precomputation and stagnation recovery use the same full-field BFS;
recovery supplies additional temporary obstacles for each agent.

A point-to-point A* search can explore fewer cells for one query, but the CSP may ask
for distances from many candidate positions over many iterations. Repeated queries and
caching change the tradeoff. Lazy reverse BFS retains a frontier and extends it when
necessary, reusing work; lazy A* searches for missing positions and caches results. A
seemingly faster initialization can therefore move work into the solving phase. JPS can
skip symmetric positions in point searches, but this does not automatically produce a
complete distance field. The experimental JPS implementation still needs the
verification tracked in `issue #33
<https://github.com/JakubOliver/one_step_MAPF/issues/33>`_.

***********************************
 Stagnation and straight corridors
***********************************

When the number of agents at their goals fails to exceed its previous maximum for 10
completed steps, CSP recomputes BFS distance fields for active agents. Agents currently
at their goals are treated as obstacles. ``--replan-stagnation-steps`` changes the
threshold; ``--replan-all-agents`` includes all other agents as obstacles. Each agent's
own position remains traversable. If the snapshot leaves its goal unreachable, CSP keeps
its configured original distance for that agent. The snapshot is recomputed after
another interval without a new maximum; reaching a new maximum resets the counter. The
fields affect fitness, while stagnation tracking uses the original distance. They are a
temporary routing heuristic, not reservations, and can become outdated as agents move.

With ``--full-mapf-enabled``, CSP attempts multi-step local MAPF recovery after three
consecutive recalculations produce no reachable field for any active agent. Any
recalculation with at least one reachable field resets this count; the count measures
reachable fields, not whether a route actually improves or is followed. Without the
flag, this recovery is disabled.

Candidate agents are shuffled randomly and each eligible candidate is tried at the
current radius. After a successful plan is executed, the remaining areas use updated
agent positions. Agents newly displaced from their goals are added to the current sweep.
An agent is excluded as stably at its goal only after ten consecutive completed steps on
that goal; leaving it resets the count. Thus an agent currently at its goal can still be
selected if it has recently moved away. This criterion applies only to selecting
recovery candidates: the global goal count, shortest-path obstacles and final MAPF goals
still use current positions. Random selection does not affect which eligible candidates
are eventually tried within a completed sweep. Completed recovery-plan steps count
toward global stagnation; if the threshold is reached, recomputation takes place after
the sweep finishes.

``--full-mapf-region`` selects the environment around one unfinished agent:

- ``two-cycles`` (default) finds a corridor around a stagnant agent between two
  junctions and a second path between them, internally disjoint from the first. The
  resulting cycle has at most 80 cells and five agents.
- ``growing-radius`` includes every traversable cell reachable from the agent in at most
  5 times the number of full MAPF recovery calls in the current run. The first call uses
  radius 5, the second 10, and so on. The counter resets for each new run. Distance is
  measured along traversable map cells, without treating agents as walls. This strategy
  has no cell or agent count limit.

Every agent in the selected area is included, even if already at its goal; other agents
are frozen while the plan executes. ``--full-mapf-objective`` selects the terminal
condition:

- ``goal`` (default) requires every included agent to reach its actual goal; goals must
  lie in the selected area. Its automatic horizon is ``max(32, 2 × longest distance)``:
  the longest distance is the greatest shortest path from an included agent to its goal
  within the selected area, ignoring other agents. A goal unreachable even without other
  agents rejects the candidate.
- ``minimize`` (``minimaze`` is accepted as an alias) minimizes the sum of configured
  fitness values at the final positions and requires a strictly lower total than at the
  start. An agent initially at its goal adds one extra cost if it ends elsewhere. This
  uses the configured fitness and distance without the temporary obstacle-based
  recalculation, with the wait flag disabled; heatmap and position-memory penalties are
  not part of this terminal objective. Goals may lie outside the region. Its default
  horizon is 16. With random fitness, terminal candidate costs are sampled once per
  candidate position and fixed for that local model.

TODO: better describe how the agents group decision works TODO: describe possible
concurrency for full-map approach
