# Automatic flight-path search for the booster catch

This note covers three things:
- the standard ways to compute a landing trajectory,
- how the "build it from both ends" idea relates to them,
- what the search implemented in `booster/index.html` (design mode → *Auto search*) does, and how well it works.

## 1. The problem

The booster state is `x, y, vx, vy, θ, ω` (plus thrust and gimbal actuator states and mass). The controls are thrust `T(t)` and gimbal angle `δ(t)`. We want controls on `[0, T_f]` that take the booster from the given start state to a **catch state**:

- the hardpoints are at the ideal spot on the arms,
- the booster is upright and not rotating,
- it is sinking at about 1 m/s,
- it never touches the ground or the tower on the way.

The controls are **piecewise constant**: `2^n` segments of equal length (the design mode's refinement level `n`), each with one thrust and one gimbal value. A control program is therefore a vector of `2 · 2^n` numbers.

This is a **two-point boundary value problem**: the state is fixed at both ends, and the path in between is free. That is exactly the setting of the calculus of variations and Lagrangian mechanics.

## 2. Standard approaches

| Family | Idea | Typical tools |
|---|---|---|
| **Indirect methods** | Optimality conditions first, then solve them. Pontryagin's maximum principle adds a costate `λ(t)` (Lagrange multiplier function) to the state. The optimal control minimizes the Hamiltonian `H = L + λ·f(x,u)`. State and costate together form a two-point boundary value problem: initial state known, final state (or final costate) known. This is the optimal-control version of the Euler–Lagrange equations. | shooting on the costate, boundary value problem solvers |
| **Direct single shooting** | Parameterize the controls, integrate forward, adjust the controls until the end state matches. This is what a human pilot does. | Newton / SQP on the final miss |
| **Direct multiple shooting** | Cut the time interval into pieces. Integrate every piece from its own guessed start state, then force the pieces to join with "defect" constraints. It is much less sensitive than single shooting, because errors don't propagate over the whole flight. | SQP, IPOPT, CasADi, ACADO |
| **Direct collocation** | State and control at many nodes are all unknowns, and the dynamics are equality constraints between neighbouring nodes. Includes pseudospectral methods and adaptive mesh refinement. | GPOPS-II, PSOPT, IPOPT |
| **Convex guidance (rocket landing)** | Powered-descent guidance is written so it becomes a convex problem, which is solved in milliseconds with guaranteed convergence. For full 6-DoF with rotation, it is relaxed and solved repeatedly (successive convexification). This is the line of work behind real booster landings. | Açıkmeşe & Ploen 2007, *lossless convexification*; Blackmore 2016, *Autonomous precision landing of space rockets*; Szmuk & Açıkmeşe, *successive convexification* |
| **Sampling-based / search** | Grow trees of feasible motions and stop when they connect. **Bidirectional RRT (RRT-Connect)** grows one tree from the start and one from the goal and tries to join them. | RRT, RRT*, kinodynamic RRT |
| **Dynamic programming / DDP / iLQR** | Iterate a forward pass and a backward pass (a local quadratic model of the cost-to-go). | iLQR, DDP, MPC |

The usual pipeline is a robust global method (a search, or a convex relaxation) for a good guess, then a fast local method (Newton, SQP) to polish it. A feedback controller (MPC or LQR tracking) then flies the plan, because an open-loop plan on its own is fragile (see §5).

## 3. The "both ends" idea, and its link to Lagrangian mechanics

The idea:
1. Fix both ends.
2. Build the path from the start forward and from the catch backward.
3. Measure how far apart the two loose ends are, in position **and** in the dynamic quantities: velocity, angle, angular rate.
4. Search the controls to close that gap.

This is a well-founded idea. It is equivalent to:

- **Two-segment multiple shooting.** The junction mismatch is exactly the "defect" that multiple shooting drives to zero. More segments that each meet their neighbour give general multiple shooting.
- **Bidirectional search** (RRT-Connect), applied to a fixed control parametrization instead of a random tree.
- The boundary-value view from Lagrangian / Hamiltonian mechanics. Both ends are given, and the path in between is varied.

Notes on time symmetry:

- **Reversibility.** A conservative Lagrangian system is time-reversible. The booster is **not** conservative:
  - drag dissipates energy,
  - mass leaves through the engine,
  - the thrust and gimbal actuators are first-order lags, which are dissipative too.
- **Backward integration.** We can still integrate the equations backward in time, since the ODE is deterministic both ways. But dissipative parts become anti-dissipative backward. The actuator lag, with a time constant of 0.25 s, grows like `e^{t/0.25}` when integrated backward, so it blows up within a second or two.
  - The search therefore uses a **reduced model** with instantaneous actuators (`T = T_cmd`, `δ = δ_cmd`). It keeps gravity, thrust, drag, rotation and mass flow.
  - Drag run backward is only mildly unstable at landing speeds.
- **Mass at the catch.** It is not known in advance, but with piecewise-constant thrust the fuel used is known exactly from the controls. So the final mass is `m0 − Σ fuel` and the two halves agree on mass automatically.
- **Gradients.** They *are* usable in principle: adjoint or sensitivity equations are the standard local tool. But the problem has non-smooth parts (minimum throttle, engine on/off, contact) and many local minima. That is a good reason to start with a derivative-free, coarse-to-fine global search, as proposed.

## 4. What is implemented

The design mode has a panel row **Auto search** with a method and a maximum refinement level.

**Coarse stage, refinement levels `L = 1 … maxLevel`.**
- Level `L` has `2^L` segments.
- Each level is warm-started from the previous one by splitting every segment in half (values copied), as in mesh refinement.

**Search at level `L`: nudging one value at a time, with shrinking steps.**

Every control value is scaled to 0…1. For thrust, 0 means engine off. For gimbal, 0.5 means centred.

1. **Pick a step size.** Start with ¼ of the range, and halve it after each set of rounds (step 4): ¼, ⅛, 1/16, … Level `L` uses `L` step sizes, so the finest step gets smaller as the path is split more finely (level 2 uses ¼ and ⅛).
2. **Nudge each value in turn.** For each segment, take its thrust, then its gimbal (the two signals alternate, so one is never refined far ahead of the other):
   - try the value one step **up**, and if the cost drops, keep it;
   - otherwise try one step **down**, and if the cost drops, keep it;
   - otherwise put it back.

   All other values stay fixed while one is being tried.
3. **Go round again with the same step size.** Values affect each other. After segment 3's gimbal changes, a step on segment 1's thrust that didn't help before may help now. So step 2 repeats, and a value can move again in either direction, including back where it came from. It repeats until a full round changes nothing, with at most 4 rounds per step size.
4. **Halve the step and repeat** until level `L`'s step sizes are used up.

Example, level 2 (4 segments, 8 values), starting from the level-1 result:
- With step ¼, a value can move 0.5 → 0.75 → 1.0 over two rounds.
- With step ⅛, it can then settle on 0.875.

A value can end anywhere on the ⅛ grid (9 possible values), but the search never tries all combinations. That would be 9⁸ ≈ 43 million. It only makes single-value moves that improve the cost, at most 2 tries × 8 values × 4 rounds × 2 step sizes = 128 evaluations.

Two consequences:
- **It is fast.**
- **It can get stuck.** If only a combined change of several values would help, no single nudge does, and the search stops there (a local minimum).

In optimization terms this is a *pattern search* (or *compass search*): derivative-free and deterministic.

It is close to the proposed binary search, with one difference. A strict bisection would commit to a half at each depth and never go back. Here a value can move back or several steps at the same step size, which is more forgiving when an early choice turns out wrong once other values change.

### 4.1 Walk-through and summary (auxiliary)

**In one paragraph.** For each step size there are at most 4 rounds, and fewer if a round changes nothing (no improvement). A round is **not** a combinatorial search. It goes through the values one after another, tries changing each one by one step, and keeps the change only if the cost improves.

**A detail that is easy to miss.** Each level does rounds with **several** step sizes, not just one. Level 2 does rounds with ¼ and then with ⅛, and level 3 with ¼, ⅛ and 1/16. Every level starts coarse again at ¼, because after splitting the segments, large moves of the new, shorter segments can pay off again. A variant worth testing: start each level at the previous level's finest step, which is cheaper but can't make large corrections any more.

**Step by step, from level 1:**

1. **Start.** Level 1 has 2 segments, so 4 values (thrust and gimbal per segment). All start at 0.5: thrust 50%, gimbal centred. The cost is computed once.
2. **Level 1, step ¼.**
   - Segment 1's thrust: try +¼ and keep it if the cost drops; otherwise try −¼ and keep it if the cost drops; otherwise put it back.
   - Do the same for segment 1's gimbal, segment 2's thrust and segment 2's gimbal. That is one round.
   - If anything changed, do another round with step ¼ (values may move again, also back). Stop when a round changes nothing, or after 4 rounds.
3. **Level 2** (4 segments, 8 values). Split every segment in half; both halves copy the old values. Then do rounds with step ¼, then rounds with step ⅛.
4. **Level 3** (8 segments, 16 values). Split again, then do rounds with ¼, ⅛ and 1/16.
5. **Level L in general.** Split, then do rounds with step sizes ¼ down to `2^-(L+1)`, which is L step sizes. Continue up to the "up to level" setting (default 5: 32 segments, 64 values, finest step 1/64).
6. **Polish** (`hybrid` and `fwdpolish` only). Keep the final segments but switch the cost to the exact game model: fly forward, and measure the miss when the hardpoints reach arm height. Then do rounds with step sizes ⅛ down to `2^-(maxLevel+3)` (1/256 at level 5).
7. **End.** The values become the design segments, and the flight is re-simulated in the game model to show the real outcome.

**Cost functions.**
- **`bidir`**: the first half of the segments runs forward from the start, and the second half runs backward from the catch state. The cost is the squared gap at the junction, scaled per quantity (10 m, 2 m/s, 3°, 2°/s), plus a large penalty for any ground or tower contact on either half.
- **`forward`** (baseline): all segments run forward. The cost is the miss of the final state against the catch state.
- **`full`** (used by the polish): forward with the **game's own discretisation**: 1/60 s steps, the same segment boundaries, quantized controls and actuator lag. The miss is measured when the hardpoints come down to arm height, which is the moment the game judges the catch.

**Newton polish** (added 2026-11-09). It refines the controls so the game-model flight ends exactly at the catch state.
- **What is solved:** the 6 scaled differences between the state at the end time and the catch state (`x, y, vx, vy, θ, ω`), on the game's own discretisation, with contacts ignored. The target sits 0.5 m below the catch point, so at 1 m/s down the hardpoints cross arm height half a second before the end, where the game judges the catch.
- **What is varied:** the gimbal of every segment, and the thrust of every segment whose engine is on. Which segments have the engine on or off stays fixed.
- **How:**
  1. For every control value, change it a little (0.2% of its range) and see how the 6 differences change. This is the Jacobian, by finite differences. A segment only affects the flight from its own start, so each of these runs re-simulates from there, not from the beginning.
  2. There are more control values (up to 64) than differences (6), so many changes would fix the end state. Take the smallest one, the minimum-norm Levenberg–Marquardt step `Δu = −Jᵀ(JJᵀ + λI)⁻¹ r`, and keep the controls within their bounds.
  3. Keep the step only if the differences shrink. Otherwise make `λ` larger (a shorter, safer step) and try again. Repeat until the end state matches to about 1 cm, or at most 20 iterations.
- **Button:** *Newton* in the design panel applies it to whatever is in the design, including hand-made designs.

**Constraints in Newton** (added 2026-11-09). Contacts and checkpoints become extra residuals that are zero when satisfied:
- **Ground and tower:** `√(∫ depth² dt)` over the whole flight, for hull points closer than 2 m.
- **Each checkpoint:**
  - how far the closest approach stays outside 80% of the radius;
  - how far vx and vy lie outside their ranges, narrowed by 1 m/s on each side. This uses the worst value inside the circle (the game checks on entry), or the value at the closest approach if the path never enters;
  - for a safety gate, how far short of the required distance + 10 m an unpowered fall from there lands.

They run as a **second Newton stage, only if the converged unconstrained path still violates one**. Taken from the start, they are swamped: the coarse controls, flown forward, can run a kilometre underground before the halves meet, and the ground residual (3 553 in one case) then decides everything. Run second, they start from a nearly finished path where they are small and meaningful. The initial damping is computed from the 6 end-state rows only, so a run without violations is bit-for-bit the same as before.

**Duration search** (added 2026-11-09, corrected the same day). The *Scan durations* button treats the duration as a search variable, in an outer loop around the search. Propellant grows with the duration, because hovering costs about 0.8 t per second, so the best catch is near the **shortest feasible** duration.
1. **Fresh searches upward.** Start at 1.25× the free-fall time (the time an unpowered booster needs to hit the ground) and go up in 1 s steps, until 3 durations have caught.
2. **Continuation downward** from the shortest catch, in 0.25 s steps. At each step, Newton starts from the previous duration's solution (warm start). Neighbouring durations have nearly the same solution, so this follows the feasible region down without depending on a lucky coarse search. When it fails, a fresh search is tried at the same duration. Stop after 2 durations where both fail.
3. Keep the catch that uses the least propellant. If nothing is caught, keep the smallest miss.

The first version scanned 1×–4× in steps of ¼ of the free-fall time (3.2 s), then bisected between the last failure and the first catch. It assumed that everything below the first catch fails. That is wrong near the edge. With fixed durations in the normal scenario, 21.0 s catches (22.7 t), 21.5 s misses, 22.0 s catches and 22.5 s misses. The misses are not infeasible, since their neighbours catch; the search just got stuck there, because Newton is local and every duration gets a different coarse start. So the first version reported 23.3 s / 23.8 t, while 21 s / 22.7 t exists (found by hand).

The *free duration* checkbox instead makes the duration one more unknown in the Newton step (free final time). That only fine-tunes it: Newton is local, and the minimum-norm step prefers changing the many controls over the one duration. For example, from 10 s in the easy scenario it only moved to 11 s, and a 60 s design stayed at 60 s.

**Methods.**
- `bidirnewton` (default) = `bidir` coarse stage, then the Newton polish.
- `mitmnewton` = several starts, each refined and polished with Newton; the best in the game model wins (a catch with the least propellant). Start 0 is the `bidirnewton` pipeline. Starts 1…K (default K = 3, the *restarts* field) come from the **exhaustive meet-in-the-middle search at level 2** (Task A, 2026-11-09), refined from level 3 up:
  1. 4 segments, thrust on 9 levels (engine off, then 8 levels from the minimum throttle to 100%), gimbal on 9 levels (steps of ¼ of the range). That makes 81 combinations per segment and 6 561 per half.
  2. Every forward half and every backward half is integrated once (the first forward segment is shared). Then every forward end is compared with every backward end: 43 million gap computations, pure arithmetic, cut short as soon as the position part is already worse than the best so far. This takes 1.2 s in total.
  3. For each forward half, keep its best backward half. The K forward halves with the smallest gaps become the starts, so they differ at least in the first half.
  4. Each backward half needs the mass at the catch, which depends on both halves' fuel. It uses the backward half's own fuel plus the average forward fuel; the refinement and Newton afterwards use exact masses.
- `hybridnewton` = `bidir` coarse stage, the `full` pattern polish, then Newton.
- `hybrid` = `bidir` coarse stage, then a `full` polish at the final level with step sizes ⅛ down to `2^-(maxLevel+3)`.
- `fwdpolish` = `forward` coarse stage, then the same polish. This is the control experiment.
- `bidir` and `forward` = the coarse stage alone.

**After the search**, the result replaces the design segments and is re-simulated with the exact game integrator (RK45). The panel shows the real outcome, and *Fly it* turns it into a replay base for the correction mode. While running, the forward half is drawn cyan, the backward half magenta, and the gap red.

## 5. Results

The tests were run in the browser on 2026-11-05. All runs start from the scenario's nominal start state, without the random spread. The default vehicle was used: T/W 2.0, gimbal ±15°, 30°/s, thrust lag 0.25 s.

"Gap/miss" is the search model's own residual. "Game result" is the full game simulation of the found controls.

### Normal scenario, level 5 (32 segments)

| Duration | Method | Cost | Gap / miss | Game result | Time |
|---|---|---|---|---|---|
| 25 s | **hybrid** | 0.32 | 4.3 m · 0.66 m/s · 0.4° | **Caught**, 4.4 m from the ideal spot, 1.1 m/s | 2.7 s |
| 25 s | bidir | 18.4 | 36.7 m · 4.25 m/s · 1.9° | ground impact | 0.5 s |
| 25 s | forward | 86.2 | 78.2 m · 8.66 m/s · 6.9° | ground impact | 0.6 s |
| 25 s | fwdpolish | 61.7 | 60.7 m · 7.98 m/s · 7.7° | still flying at the end, 64 m off | 2.8 s |
| 30 s | **hybrid** | 0.84 | 5.9 m · 1.29 m/s · 0.5° | **Caught**, 6.0 m, 1.4 m/s | 2.1 s |
| 30 s | bidir | 9.5 | 21.5 m · 3.70 m/s · 3.4° | ground impact | 0.5 s |
| 30 s | forward | 49.3 | 58.3 m · 6.33 m/s · 6.3° | ground impact | 0.6 s |
| 30 s | fwdpolish | 44.3 | 56.5 m · 5.73 m/s · 5.4° | hit the tower | 2.8 s |
| 35 s | **hybrid** | 0.28 | 3.4 m · 0.77 m/s · 0.2° | still flying at the end, 3.7 m off, 1.2 m/s (not yet down to the arms) | 2.3 s |
| 35 s | bidir | 0.56 | 7.3 m · 0.04 m/s · 0.1° | hit the tower | 0.6 s |
| 35 s | forward | 145.9 | 98.1 m · 11.2 m/s · 11.2° | ground impact | 0.7 s |
| 35 s | fwdpolish | 89.7 | 63.1 m · 11.0 m/s · 11.8° | still flying, 68 m off | 3.9 s |
| 40 s | **hybrid** | 0.04 | 1.9 m · 0.08 m/s · 0.1° | **Caught**, 2.2 m, 0.9 m/s | 2.5 s |
| 40 s | bidir | 6.3 | 24.7 m · 0.84 m/s · 0.1° | hit the tower | 0.7 s |
| 40 s | forward | 134.3 | 91.0 m · 12.1 m/s · 10.5° | ground impact | 0.7 s |
| 40 s | fwdpolish | 90.5 | 64.3 m · 11.4 m/s · 10.9° | still flying, 68 m off | 4.1 s |

### Refinement level (normal scenario, 30 s, hybrid)

| Level | Segments | Evaluations | Gap / miss | Game result |
|---|---|---|---|---|
| 3 | 8 | 718 | 36 m · 15.9 m/s | still flying, 39 m off |
| 4 | 16 | 1 804 | 32 m · 3.8 m/s | still flying, 50 m off |
| 5 | 32 | 4 611 | 5.9 m · 1.3 m/s | **Caught**, 6.0 m, 1.4 m/s |
| 6 | 64 | 13 503 | 2.5 m · 0.43 m/s | **Caught**, 2.6 m, 1.0 m/s |

### Other scenarios (hybrid, level 5)

| Scenario | Duration | Gap / miss | Game result |
|---|---|---|---|
| easy | 10 s | 65 m · 5.1 m/s | still flying, 66 m off (too short) |
| easy | 15 s | 12.5 m · 1.4 m/s | still flying, 12.8 m off, 1.7 m/s |
| easy | 20 s | 6.4 m · 1.1 m/s | still flying, 6.7 m off, 1.4 m/s (hovering just above the arms) |
| hard | 35 s | 11.2 m · 1.7 m/s | **Caught**, 11.6 m, 1.9 m/s |
| hard | 45 s | 2.8 m · 0.31 m/s | **Caught**, 2.5 m, 1.2 m/s |
| hard | 55 s | 55 m · 7.1 m/s | still flying, 57 m off |

### What the numbers say

1. **Meeting in the middle is what finds the right region.**
   - Forward shooting alone ends 58–98 m off.
   - The same forward search followed by the same polish (`fwdpolish`) still ends 56–64 m off.
   - Starting from the bidirectional solution, the polish reaches a catch at 25, 30 and 40 s.
   - So the bidirectional stage, not the polish, is what makes this work.
2. **The bidirectional result alone is not flyable.** At 35 s the junction gap was only 7 m, 0.04 m/s and 0.1°, yet the real flight hit the tower. The reason is sensitivity:
   - The residual angular-rate gap of 0.32°/s, integrated over the 17 s second half, becomes about 5° of tilt.
   - That tilt turns the thrust sideways, adding about 9 m/s and 46 m of drift. Running the same controls forward through the reduced model alone misses by 46 m and 9 m/s.
   - The model mismatch (actuator lag) adds more error on top.
   - An open-loop plan needs a near-zero gap in **every** state, rotation most of all. Hence the polish on the exact game model.
3. **Resolution matters.** The catch needs at least 32 segments for a 30 s flight (about 1 s per segment). With 8–16 segments the controls are too coarse to null rotation and drift together.
4. **Duration is a free parameter with a sweet spot.** If it is too short, the booster can't shed its speed. If it is too long, it has to hover and the search struggles. Easy and some long runs end hovering a few metres above the arms ("still flying at the end"). The duration should become a search variable.
5. **Cost.** A level-5 hybrid search takes about 4 000–6 000 model evaluations and 2–4 s in the browser. Level 6 takes about 13 500 evaluations and 7 s.

### With the Newton polish (2026-11-09)

The same configurations, level 5 unless noted. "|r|" is the Newton residual (scaled end-state difference) before → after. "Game result" is the full game simulation.

| Scenario | Duration | Method | Newton | Game result | Time |
|---|---|---|---|---|---|
| normal | 25 s | bidir + Newton | 6 it, 56.5 → 0.019 | **Caught**, 0.16 m from the ideal spot, 2.6 m/s | 1.0 s |
| normal | 25 s | bidir + polish + Newton | 7 it, 1.45 → 0.005 | **Caught**, 0.03 m, 1.8 m/s | 4.0 s |
| normal | 30 s | bidir + Newton | 5 it, 12.3 → 0.022 | **Caught**, 0.07 m, 1.4 m/s | 1.0 s |
| normal | 30 s | bidir + polish + Newton | 7 it, 1.44 → 0.009 | **Caught**, 0.08 m, 1.3 m/s | 3.2 s |
| normal | 35 s | bidir + Newton | 5 it, 26.0 → 0.007 | **Caught**, 0.03 m, 1.5 m/s (was: still flying) | 1.2 s |
| normal | 35 s | bidir + polish + Newton | 5 it, 0.53 → 0.10 | **Caught**, 0.43 m, 0.8 m/s | 3.6 s |
| normal | 40 s | bidir + Newton | 5 it, 9.66 → 0.066 | **Caught**, 0.04 m, 1.4 m/s | 1.3 s |
| normal | 40 s | bidir + polish + Newton | 5 it, 0.53 → 0.38 | **Caught**, 0.31 m, 2.4 m/s | 4.2 s |
| normal | 30 s, level 4 | bidir + Newton | 6 it, 34.2 → 0.016 | **Caught**, 0.08 m, 1.4 m/s | 0.4 s |
| normal | 30 s, level 3 | bidir + Newton | 13 it, 129 → 1.47 | still flying, 4.2 m off | 0.3 s |
| easy | 10 s | bidir + Newton | 20 it, 23.7 → 6.57 | still flying, 58 m off (too short to brake) | 0.4 s |
| easy | 15 s | bidir + Newton | 13 it, 17.9 → 0.017 | **Caught**, 0.06 m, 2.0 m/s (was: still flying) | 0.7 s |
| easy | 15 s | bidir + polish + Newton | 20 it, 1.48 → 0.36 | still flying, 0.56 m off | 2.4 s |
| easy | 20 s | bidir + Newton | 9 it, 2.79 → 0.003 | **Caught**, 0.04 m, 1.3 m/s (was: still flying) | 0.8 s |
| hard | 35 s | bidir + Newton | 8 it, 72.6 → 0.032 | **Caught**, 0.03 m, 2.8 m/s | 1.3 s |
| hard | 45 s | bidir + Newton | 5 it, 89.5 → 0.29 | **Caught**, 0.20 m, 2.3 m/s | 1.5 s |
| hard | 55 s | bidir + Newton | 10 it, 374 → 0.55 | hit the tower (see below) | 2.0 s |
| hard | 55 s | bidir + polish + Newton | 6 it, 6.84 → 4.18 | hit the tower | 7.5 s |

What changed:

1. **Newton closes the miss.** Catches now land 3–20 cm from the ideal spot, instead of 2–12 m. It takes 5–13 iterations and about 250–900 simulations, against several thousand evaluations for the pattern polish.
2. **The pattern polish is no longer needed.** Newton straight after the bidirectional stage is better and about 3× faster: the whole search takes 0.4–2 s. Even a large bidirectional gap (|r| ≈ 30–90) converges. That is why `bidir + Newton` is now the default.
3. **The near-misses are gone.** Normal 35 s, easy 15 s and easy 20 s used to end hovering short. They are now catches.
4. **Fewer segments suffice.** Level 4 (16 segments) catches at 30 s in 0.4 s. Level 3 (8 segments) is still too coarse.
5. **Newton does not see contacts.** It only matches the end state. At hard 55 s it matched the end well (|r| 0.55), but the path passes through the tower on the way. The game check in the design view shows this. Contacts or checkpoints must become constraints (§6) before a Newton result can be trusted without that check.
6. **Infeasible stays infeasible.** Easy 10 s is too short to brake, and Newton stops with a large residual instead of inventing a solution.
7. **Catch speed.** The catch is judged 0.5 s before the end, so the speed there (1.3–2.8 m/s) is a little above the 1 m/s target, still inside the 4 m/s limit. Matching the state at the crossing instead of at the end time would make it exact.

### Duration search (2026-11-09)

*Scan durations* with `bidir + Newton`, level 5, corrected version (fresh searches up, then continuation down):

| Scenario | Free-fall time | Searches | Shortest catch | Best catch | Propellant | Scan time |
|---|---|---|---|---|---|---|
| normal | 12.9 s | 13 | 20.5 s | 20.5 s | **22.1 t** | 7.3 s |
| easy | 7.4 s | 12 | 14.5 s | 14.5–14.8 s | **14.1 t** | 5.1 s |
| hard | 14.7 s | 13 | 25.0 s | 26.0 s | 32.3 t | 8.6 s |

The first version (grid of 17 durations, then bisection) for comparison: normal 23.3 s / 23.8 t, easy 14.8 s / 14.2 t, hard 24.7 s / 31.1 t, taking 13–21 s per scan.
- **Normal:** the corrected scan finds 20.5 s / 22.1 t. That beats the first version, and also the 21 s / 22.7 t found by hand.
- **Easy:** slightly better than the first version.
- **Hard:** worse than the first version. Around 25–27 s the propellant is flat (32.3–32.5 t). The first version's 24.7 s came from a lucky coarse start; fresh searches at 24.5 and 24.75 s now fail. The edge of the feasible region is ragged for a local method. Several restarts per duration (different coarse starts) would make the edge reliable, at a higher cost.

Propellant against duration, normal scenario (catches only, from the first version's scan):

| Duration | 23.3 s | 25.7 s | 28.9 s | 32.1 s | 38.5 s | 45.0 s | 51.4 s |
|---|---|---|---|---|---|---|---|
| Propellant | 23.8 t | 26.8 t | 28.9 t | 31.5 t | 36.8 t | 41.9 t | 47.0 t |

1. **Long durations all work, but the edge is ragged.** Far above the shortest feasible duration, every duration catches. Near it, catches and misses alternate (see above), because the local search sometimes fails where a solution exists.
2. **The shortest catch is (nearly) the cheapest.** Propellant rises by about 0.8 t per extra second, the cost of holding the booster against gravity. This is the classic result for powered landing: minimum time and minimum fuel nearly coincide (gravity losses), which is why landing burns are short and hard ("hoverslam"). Near the threshold the relation is not strictly monotonic (23.1 s: 23.9 t, 23.3 s: 23.8 t), so the scan keeps the least propellant, not simply the shortest.
3. **Choosing the duration by hand cost a lot.** The 30 s used in the earlier tests needs 30.1 t, 36% more than the 20.5 s optimum (22.1 t). At 60 s it is 53 t.

**Matching the state at the crossing (tried, not kept).** Newton matches the state at the end time, with the target 0.5 m below the catch point, so the hardpoints cross arm height about 0.5 s before the end. The game judges the catch at that crossing, and the booster may still be braking hard there. In hard 24.75 s it had 1.0 m/s at the end but 4.1 m/s at the crossing, just over the 4 m/s limit. Two fixes were tried:
- **A residual taken at the crossing itself** (interpolated between steps), plus the crossing time aimed 0.25 s before the end. Started from the coarse search, it did not converge: far from a solution, the "first crossing" jumps between different dips of the path. Run as a second stage after the end-time Newton, it stalled with the crossing still about 0.25 s too late. Most results then ended "still flying" just above the arms. Caught at 3 of 17 durations, against 9 of 17 without it.
- **A smaller offset (0.2 m).** Lower catch speeds (1.2–1.9 m/s), but fewer catches (6 against 9 of 13 durations, normal 20–26 s), because the crossing slips past the end.

So the 0.5 m end-time residual stays. Every result is judged by the full game simulation, and the scan only keeps real catches.
4. **The hard 55 s case** that hit the tower in the Newton table above is a catch in this scan (54.9 s). The coarse stage at the slightly different duration found a path that avoids the tower. This again shows that contacts must become constraints.

### Exhaustive meet-in-the-middle (Task A, 2026-11-09)

At level 2 the exhaustive search finds a much better gap than the pattern search: cost 837 against 1 356 (normal, 22 s). Both are large, because 4 segments cannot match the ends well. The question is whether a better level-2 start gives a better final result.

**As the only start (levels 3–5 refined from it, then Newton):** clearly worse. Normal, 20–26 s in steps of 0.5 s: **1 catch out of 13** (23.5 s, 24.7 t), against 9 of 13 for `bidir + Newton`. From 20 to 23 s the results end 25–90 m off. From 24.5 to 26 s they end 0.1–1.3 m from the ideal spot, but too fast at the arm crossing ("hard impact"). The paths that match best at 4 segments brake late and hard, so the booster is still decelerating where the catch is judged. The best start at a coarse resolution belongs to a different family of solutions than the ones that work when refined.

**As extra starts next to the usual one** (`mitmnewton`, K = 3): which start won, out of start 0 (usual) and starts 1–3 (meet in the middle).

| Scenario, durations | Start 0 wins | A meet-in-the-middle start wins | Catches by the meet-in-the-middle starts |
|---|---|---|---|
| normal, 20–26 s (13) | 12 | 1: 23.5 s, 24.7 t instead of 25.0 t | 1 of 39 |
| hard, 23–27 s (9) | 4 (no catch at 23–24.5 s) | 5: 25.0 s **31.0 t** (start 0: 32.5 t), 25.5 s 31.4 t (32.4), 26.0 s 31.0 t (32.3), 26.5 s 32.5 t (32.5), 27.0 s 32.2 t (32.5) | 12 of 27 |

- **Hard:** the meet-in-the-middle starts catch often, and with up to **1.5 t less propellant** than the usual start. That is the cheaper family the first duration scan found by luck (24.7 s / 31.1 t).
- **Normal:** they almost never catch, and the usual start is the one that works.
- **Never worse:** since the usual start is always included, the combination is never worse than `bidir + Newton`.
- **Cost:** about 4–6 s per search instead of about 1 s. So `bidir + Newton` stays the default, and `mitmnewton` is the method to choose when the last tonne of propellant matters, or when a scenario looks like hard.

Not done yet: a full duration scan with `mitmnewton` (about 1 minute per scenario). The test harness in the hidden browser pane was throttled too much for it.

### Constraints in Newton (2026-11-09)

Normal scenario, `bidir + Newton`, level 5. Without checkpoints, results are identical to before (21 s: 22.7 t, 22 s: 23.3 t, 24 s: 25.8 t), and the constraint stage does not run.

| Test | Unconstrained catch | With the constraint stage |
|---|---|---|
| Checkpoint 40 m beside the path: (173 m, 400 m), radius 25 m, wide velocity limits, 24 s | catch, checkpoint missed | **catch 25.6 t, checkpoint passed** |
| Checkpoint on the path at (133 m, 400 m), vx ≥ −40 m/s (the path has −52 m/s), 24 s | catch, checkpoint failed | **catch 25.5 t, checkpoint passed** |
| Same, 30 s | | **catch 30.1 t, checkpoint passed** |
| Same, 35 s | | refused: vx −41.3 m/s at entry |
| Safety-gate preset (200 m, 350 m), radius 60 m, vx −15…5 m/s, fall ≥ 80 m from the tower; 24, 26, 30, 35 s | | refused: missed at every duration |
| Hard 55 s (passes through the tower) | hit the tower | still hits the tower |

- **Moderate constraints work.** Shifting the path by tens of metres, or limiting a velocity component by about 10 m/s, now gives catches that pass the checkpoint.
- **Matching the game's check matters.** The first version measured velocity at the closest approach to the centre, while the game checks on entry, when the booster is still braking. It stalled at −41 to −43 m/s. Using the worst value inside the circle fixed it.
- **Large changes of route do not work.** This is the limit of a local method.
  - The safety gate needs a path that kills its sideways speed early, far from the tower.
  - The hard 55 s path overshoots to the left of the tower and comes back down through it. Avoiding the tower needs a path that stays on the right side.

  Both are different families of solutions. Newton trades end accuracy for less violation (|r| 0.55 → 2.8 at hard 55 s) but cannot jump there. The coarse search has to choose the route, so checkpoints must become part of the coarse cost (more meeting points: multiple shooting).

## 6. Next steps

### Tasks

**Task A: exhaustive meet-in-the-middle search at levels 1–2** (done 2026-11-09 for level 2, as extra starts; see §4 and §5). The plan below assumed the exhaustive start would replace the pattern search. It does not: on its own it is worse, but as additional starts it finds cheaper solutions in the hard scenario.

The original plan:

Replace the pattern search at the coarse levels with an exact global search, so the coarse solution can't be a local minimum. The bidirectional split makes this cheap: the forward half depends only on its own controls, and the backward half only on its own.

1. Enumerate every control combination of the **forward half** on a grid, and integrate each one once. Store its end state.
2. Do the same for the **backward half** (integrated back from the catch state).
3. Pair them: for every forward end state, find the backward end state with the smallest gap. That is pure arithmetic with no integration, or a nearest-neighbour search (a k-d tree over the six matched quantities) when the sets are large.
4. Hand the best pair, or the best few as restarts, to the pattern search at level 3.

Costs at about 0.2 ms per half integration:

| Level | Values per half | Grid | Combinations per half | Integrations | Pairings | Note |
|---|---|---|---|---|---|---|
| 1 | 2 | ¼ (5 values) | 25 | 50 | 625 | instant |
| 2 | 4 | ¼ (5 values) | 625 | 1 250 | 390 625 | well under 1 s |
| 2 | 4 | ⅛ (9 values) | 6 561 | 13 122 | 43 M (use a k-d tree) | a few seconds |
| 3 | 8 | ¼ (5 values) | 390 625 | 781 250 | too many for brute force | about 2–3 min of integration; needs a k-d tree and pruning |

For comparison, brute force over the whole path at level 2 on the ⅛ grid would be 9⁸ ≈ 43 million full integrations (hours). Splitting the path halves the exponent.

Prune halves that hit the ground or the tower before pairing. Check that the pattern search from level 3 on improves on what it gets now, and compare the results table (§5) before and after.

**Task B: Newton polish** (done 2026-11-09). It is described in §4 and measured in §5 "With the Newton polish". Two differences from this plan:
- It works on the game model's end state, not the junction gap.
- The fallback to pattern search turned out to be unnecessary.

The original plan:

Close the junction gap (or the final miss of the forward polish) exactly, instead of nudging values thousands of times.

- **Unknowns:** the segment controls (thrust and gimbal per segment).
- **Residual:** the 6 scaled gap components (`Δx, Δy, Δvx, Δvy, Δθ, Δω`), or the miss at arm height for the full-model polish.
- **Jacobian:** by finite differences, one perturbed integration per control value (64 at level 5). Bidirectional helps again: a control in the forward half only changes the forward end, and one in the backward half only the backward end.
- **Step:** there are more unknowns (64) than residuals (6), so take the minimum-norm Gauss–Newton step (`Δu = −Jᵀ(JJᵀ + λI)⁻¹ r`, Levenberg–Marquardt damping λ), clamped to the control bounds. The spare freedom can later minimise fuel or effort.
- **Expected cost:** a few iterations of about 65 integrations each, instead of the polish's few thousand evaluations.
- **Watch out for:** the non-smooth parts (minimum throttle, engine off, contact), which break the Jacobian. Keep the engine on/off pattern fixed during the Newton steps, and fall back to pattern search when a step doesn't reduce the gap.
- **Measure:** gap closed exactly in the reduced model? Does the game result improve (distance and speed at the catch)? How many evaluations, compared with the current polish?

### Other ideas

- ~~**Search the duration as well**~~ Done 2026-11-09: an outer scan with continuation (*Scan durations*), and an optional free final time in Newton. See §4 and §5.
- **Restarts near the edge.** The feasible region is ragged near the shortest duration (hard: the first scan found 24.7 s / 31.1 t, the corrected one 26.0 s / 32.3 t). `mitmnewton` adds such restarts (§5). Still to try: use it only near the edge in the duration scan, where it pays off, and keep the fast method elsewhere.
- **Meet in the middle at level 3** with a k-d tree for the pairing (390 625 halves per side on the ¼ grid). A finer exhaustive start may land in the family that refines well, which level 2 often does not.
- ~~**Contacts and checkpoints as constraints in Newton**~~ Done 2026-11-09 as a second Newton stage (§4, §5). It handles moderate changes. Still open:
  - **Checkpoints in the coarse search**, so the route itself can change. Use checkpoints as extra meeting points (multiple shooting), or add them to the bidirectional cost.
  - **Tower avoidance in the coarse search.** The bidirectional cost penalises contacts only inside each half, not in the real forward flight, which is why hard 55 s picks a route over the tower.
- **More junctions.** Meet at several points instead of one. That is full multiple shooting, and it can also use the checkpoints as interior boundary conditions. The search does not look at checkpoints yet, so a catch it finds is refused when it misses a gate. For example, the 30 s catch above misses the default safety gate at (200 m, 350 m).
- **Objective beyond feasibility.** Add fuel use or control effort as a secondary cost once the gap is closed.
- **Closed loop.** Because open-loop plans are this sensitive, fly the plan with feedback. The correction mode is a human version of that. An LQR or MPC tracker around the planned trajectory is the automatic version.
- **"Bounce" rounds** (task; may become obsolete once a Newton or gradient polish exists). A round now goes strictly in one direction, so a value visited early is only re-checked in the next round, even when a neighbour just changed. Instead, when a value improves, reverse direction:
  1. go back one value and re-check it, since it was last tried before its neighbour changed;
  2. then reverse again and continue forward, whether or not that re-check changed anything;
  3. skip the value that just improved, because it was already tried with its current neighbours.

  Each bounce costs extra evaluations, so it needs a **bounce budget**, for example at most one bounce per improvement and at most one extra round's worth of evaluations per round. A round would then cost at most about 2× a plain round. Compare against plain rounds with the same total evaluation budget.
- **Robustness.** Restart from several initial guesses (random or Latin-hypercube) at level 1–2, and keep the best before refining.

## 7. How the implementation relates to standard methods

The implementation is a **direct method**: it optimizes the discretized controls directly, without costates. Nearly every piece has a standard counterpart:

| Here | Standard counterpart | Difference |
|---|---|---|
| Piecewise-constant thrust and gimbal over 2^L equal segments | **Control parameterization** (direct shooting with zero-order hold) | Standard methods also use piecewise-linear or spline controls |
| First half forward from the start, second half backward from the catch, gap measured where they meet | **Shooting to a fitting point** (two-sided, or forward–backward, shooting), a classic boundary-value-problem technique | Multiple shooting would make the junction state a free variable and integrate both pieces forward. Here the second piece is anchored at the exact final state, so both ends hold by construction and only the junction can fail |
| The gap as a weighted sum of squares | The **defect** (matching condition) of multiple shooting | Standard: defect = 0 as an equality constraint, solved by Newton, Gauss–Newton or SQP. Here: a penalty is minimised, so the gap never closes exactly (Task B) |
| One value at a time, ± a step, halving the step | **Pattern search** (coordinate or compass search, generalized pattern search) | The same idea: derivative-free, convergence driven by shrinking the step |
| Levels: split all segments and warm start | **Mesh refinement** or coarse-to-fine continuation (h-refinement in collocation) | Standard refinement splits only where the error is large; here every segment is split |
| Polish forward on the full model | **Single shooting** as local refinement | Standard: a few Newton or SQP iterations, not thousands of evaluations (Task B) |
| The Lagrangian, both-ends view | **Indirect methods** (Euler–Lagrange, Pontryagin's costates) give the theoretical frame | Not used in the implementation |
| Growing from both ends to connect | **Bidirectional search** (RRT-Connect) | RRT samples random controls into trees; here a fixed parameterization is optimised deterministically |

What standard pipelines have that this one does not yet have:
- **Newton-type solving** of the gap (Task B).
- **An objective** (fuel or effort) minimised *subject to* the gap being zero. Here only the gap is minimised.
- **A free final time.** Here the duration is fixed, which causes the hovering near-misses.
- **Hard constraints** for bounds and keep-out zones (ground, tower, checkpoints), instead of penalties.
- **Closed-loop tracking** (LQR or MPC) of the planned path.

**Full search.** The meet-in-the-middle structure is what makes exhaustive search feasible at the coarse levels (Task A). Each half depends only on its own controls, so enumerating `n` combinations per half costs `2n` integrations plus `n²` cheap pairings, instead of `n²` full integrations. This is the classic meet-in-the-middle trick, and it fits the bidirectional formulation exactly.
