# Handoff 2026-11-22: routing lab, phase 5 (V6 arrangement choices)

Kevin picked the next phase on 2026-11-22, after plan 4 was merged, from four
choices put to him. He chose **"V6 arrangement choices"**, which was offered
as: "Lab only, no src/ edits. Score the V6 doc's proposals and sets of wires
taken away together. Today the lab only says what single wires cost, not
which sets V6 can give up."

Nothing of phase 5 exists: no design text, no plan, no code. This doc is
what a new chat needs to write the phase's design and plan cold. It was
written by the chat that built plan 4. Line numbers are for commit 263225a.

## What the next chat produces

1. **A design for phase 5**, approved by Kevin before any plan. Every piece
   so far is a section of `CodeDocs/DESIGN_ROUTING_LAB.md`. There is no
   precedent for a fifth: its status line says "All four pieces are built",
   its goals stop at G6, and "Build order" says four plans. A fifth piece
   amends all three. Whether Kevin wants that or a new design doc is his call.
2. **`CodeDocs/PLAN_ROUTING_LAB_5_<NAME>.md`**, once the design is approved.
   So far Kevin has approved a design, said "Write plan N", then chosen how it
   is built ("Build it here" for plan 4: inline in one chat).

## Before touching anything

- **The main checkout is not yours.** `~/Documents/GitHub/JumperlOS` is on
  `main` at 263225a and holds someone else's uncommitted firmware work: 28
  paths under `src/`, `scripts/`, `lib/`, `modules/`, `data/`, `test/`, plus
  `.github/workflows/release.yml` modified and
  `.pio/build/jumperless_v5/firmware.uf2` deleted. Never edit, stage, commit,
  stash or check out over any of it.
- **Work in a new worktree off `main`.** In the main checkout the lab's
  default variant (`--variant worktree`) is that uncommitted `src/` (variant
  hash `fa617e94…`), not the router every finding is about. A clean worktree
  at 263225a hashes to `9524e1cf…`, the router behind the findings
  (`git diff 5374d38 263225a -- src` is empty). The test suite also resolves
  `worktree` and writes into `build/`, so in the main checkout it would build
  and test the uncommitted `src/`.
- **A lab server may still run on port 8765**, started from the main
  checkout by the plan-4 chat. It serves the uncommitted `src/` as "worktree"
  and has no ranking. Start your own on another port.
- **The plan-4 worktree is kept for its `build/` only.**
  `.claude/worktrees/routing-lab-4`, branch `routing-lab-plan-4` at 263225a,
  already merged. Ask Kevin before removing it.

## Read in this order

1. This doc.
2. `CodeDocs/V6_CROSSBAR_MATRIX.md` (280 lines): the chokepoints (section 2),
   the proposals (P1 to P5 in section 3, A1 to A4 in section 4, R1 to R5 in
   section 5, the expansion port in section 6) and what the firmware's router
   would need to route a changed fabric (section 7). Its intro paragraph
   carries findings 11 to 16; the rest dates from 2026-09-03.
3. `tools/routing_lab/README.md`: "Arrangements" (line 382), "The lane
   ranking" (473), "What it does not check" (571), "Findings so far" (612;
   the V6 ones, 11 to 16, from 687).
4. `CodeDocs/DESIGN_ROUTING_LAB.md`: "Piece 4" and "Piece 4 as built" (273 to
   359), "Learned building piece 1" (403).
5. `CodeDocs/PLAN_ROUTING_LAB_4_ARRANGEMENTS.md`: the model for the plan's
   form, and its "Not in this plan" and "After this plan" (717 to 728).
6. Code, in `tools/routing_lab/`: `arrangement.py`, `rank.py`, `score.py`,
   then `ceiling.py` (`graph`, `problem`, `ask`, `verdict`), `runner.py`
   (`taken_pins`, `run_battery`) and `lab.py` (`cmd_arrangement`,
   `cmd_score`, `cmd_rank`).

## What Kevin has said that binds this phase

- 2026-11-22: "we should make it easy to change the crossbar arrangement for
  working on V6, and no the probe won't go throught the crossbars". So V6
  has the probe feed off the fabric: the V6 arrangements say
  `"feed": false`, and `rank` defaults to `v6_feed_off`.
- 2026-11-22: "live ohms per crosspoint is 42". The page's ohms box defaults
  to 42.
- 2026-11-22: "we should also be allowed to click nodes to make connections
  in the visualizer and route them on whatever we're looking at". Built
  (plan 4, Task 10).
- 2026-11-22: phase 5 is "V6 arrangement choices", as quoted at the top. He
  did not pick a V5 router pass (fixing findings 1, 2, 5 to 7 and 16, which
  edits `src/`), a router that reads any arrangement from the board
  descriptor (V6 doc section 7, also `src/`), or leaving the phase open.
- From the design (2026-11-17), still binding: usage data, such as how often
  people use a special node, is out of scope; a routing battery cannot
  supply it.

## Where things stand

- **`main` at 263225a holds all four pieces.** Plan 4 is the 16 commits from
  64bca37 to 263225a after the plan's own commit (6b018cf), merged by fast
  forward on 2026-11-22. Nothing is pushed.
- **Tests:** `python3 -m unittest discover -s tools/routing_lab/tests -t
  tools/routing_lab`, 349 tests, passed on 2026-11-22 in 45 s with the
  solver installed (24 skip without it).
- **What was measured is kept only in the plan-4 worktree**, under
  `.claude/worktrees/routing-lab-4/tools/routing_lab/build/rank/`:
  - `9524e1cf…_v6_feed_off.json`: the firmware's router and the exact solver,
    on `v6_feed_off`. The router's part covers 256 cases of dense, real,
    typical, stress and edge (baseline 2,987 primaries, 245 fully routed,
    13,330 crosspoints). The solver's "needed" covers 244 netlists (firmware
    rule, 5 s a question). Findings 13 to 15 come from it.
  - `9524e1cf…_v5.json`: the router only, on the 21 dense cases. It is not a
    full V5 ranking.
  - Both predate the ranking file's `"fabric"` digest, so `rank.same_copper`
    matches them by its older rule: same feed, V5's nodes, the same wires on
    the same pins.
  - To use them in a new worktree at 263225a, copy both files into its
    `tools/routing_lab/build/rank/`. A file is named `<variant
    hash>_<arrangement>.json`, and the hash is the same there. (Inferred from
    `rank.path` and the variant hash; not tried.)
- **`build/` is per checkout and ignored by git.** A new worktree needs
  `python3 tools/routing_lab/lab.py solver-setup` before any solver command
  (OR-tools 9.15.6755 into `build/solver-venv`; needs the network once).
  Without it, `ceiling`, `arrangement score` and `rank --needed` print the
  setup hint and exit 1.

## What the lab does today

### An arrangement file

`tools/routing_lab/arrangements/<name>.json` is V5 plus what differs
(`arrangement.py`). Any key not listed here is an error:

| Key | What it does |
|---|---|
| `about` | Text. |
| `base` | Must be `"v5"`. |
| `feed` | `true` (default) or `false`: the probe feed on the fabric or off it. |
| `remove` | V5 wire names. Every pin of each becomes no copper. |
| `pins` | `{"A.X7": "TOP_RAIL"}` puts a pin on a wire (joined to every pin of that name); `{"A.X7": null}` takes it away. |
| `chips` | `{"M": {"role": "bb" or "sf", "x": [16 names or null], "y": [8 names or null]}}`. A new capital letter. Every chip is 16 X by 8 Y. |
| `nodes` | `{"150": {"wire": NAME, "name": TEXT}}` adds or moves a node; `{"139": null}` removes it. |

Rules (all problems are listed at once, and nothing runs on a bad file):

- A pin is `([A-Z])\.([XY])(0|[1-9][0-9]?)`, X 0 to 15, Y 0 to 7.
- A V5 wire of two or more pins that is left on exactly one pin is an error,
  so lanes are given up in pairs (both ends) or the other end is given a new
  wire.
- A new one-pin wire with no node is an error on an X pin unless it is named
  `unconnected-…`. On a Y pin it is a bounce row unless its name is a near
  copy of a named V5 wire (difflib ratio at or above 0.81). Spaces at a
  name's ends are an error on every wire.
- With `"feed": true`, BUF_IN (node 139), DAC0 (106) and GPIO_1 to GPIO_8
  (131 to 138) must each keep a pin.
- A node whose wire is left on no pin is dropped. A case that uses it is
  "unplaced": neither routable nor not.

### Who can answer

- **The firmware's router** runs an arrangement only when it is V5 with pins
  taken away. It is refused, with the reason (`why_not_router`), for an added
  chip, a pin given a wire, one pin taken from a node that keeps another
  (GND is on K.X15 and L.X15), or a node added, moved or removed with `null`.
  A run in which the router closes a crosspoint on a taken pin fails.
- **The exact solver** takes any arrangement. The `firmware` rule is each
  bridge its own path of at most four crosspoints (`MAX_HOPS = 4`,
  `solver/solve.py:27`); the `copper` rule is any tree. Its "routable" is a
  ceiling for a router that keeps that path shape, not what a V6 router would
  do. It knows nothing of resistance, sense taps or the firmware's
  reservations.
- **Netlists always come from the firmware's harness**, which knows only
  V5's nodes. A node new to an arrangement never appears in any netlist; a
  V5 node moved to another wire does.

Shipped arrangements:

- `v6_feed_off`: the feed off, nothing else. Router and solver.
- `v6_rails_on_chips`: the feed off, and on each of A to H three second
  lanes given to TOP_RAIL, BOTTOM_RAIL and GND (24 pins). The 12 lanes it
  gives up: `/AD1 /AF1 /AH1 /BC1 /BE1 /BG1 /CD1 /CH1 /DG1 /EF1 /EH1 /FG1`.
  Solver only.

### Commands

| Command | Does | Keeps |
|---|---|---|
| `lab.py arrangement list` | Each arrangement, its feed, "router and solver" or "solver only" | nothing |
| `lab.py arrangement show NAME` | The pin tables with changes starred, nodes changed, which engine | nothing |
| `lab.py arrangement check NAME` | `NAME: good`, or every problem (exit 1) | nothing |
| `lab.py arrangement score NAME [--against v5] [--classes dense,real,stress] [--rule firmware] [--seconds S] [--grow N]` | The solver on both arrangements with A's netlists: verdicts, "fits only on", fewest crosspoints over the cases proved on both, unknowns, and with `--grow` how far random lists grow on each. `--seconds` defaults to 10 s a case and 20 s a grow probe. | nothing (no `--json`); solver answers cached in `build/ceiling/` |
| `lab.py ceiling --arrangement NAME` | The solver's verdicts on the arrangement (20 s a case) | `build/ceiling/` |
| `lab.py run --arrangement NAME or file.json` | The router's battery table on the arrangement | `build/results/` |
| `lab.py rank [--arrangement v6_feed_off] [--classes dense,real,typical,stress,edge] [--wires A,B] [--case C] [--json FILE]` | One wire taken away at a time, the router's signed loss | `build/rank/<hash>_<name>.json`, unless `--wires` or `--case` |
| `lab.py rank --needed [--needed-classes dense,real,typical,stress] [--seconds 5]` | Adds the solver's "needed by / not needed / unknown" for each wire | the same file; earlier solver columns are set aside, never overwritten |

`rank --wires A,B` ranks each listed wire alone; it is not a set.

### Sets of wires today

- **On the page:** on the Ranking tab, click wires, then "Run without these".
  The router routes the battery on the reduced copper, and the page shows
  the arrangement's JSON to copy. The run lives in the server's memory only.
  The button needs a ranking loaded and copper the router can run.
- **From the command line:** write a file with `"remove": [...]`, then
  `lab.py run --arrangement x.json` (the router's table, compared with
  nothing) and `lab.py arrangement score x.json --against v6_feed_off` (the
  solver on both).
- **Functions that already take a set:** `rank.without(a, *names)`
  (`rank.py:54`) builds the smaller arrangement, and
  `rank.need(given, kept, wire_pins)` (`rank.py:160`) takes any pins, so the
  union of a set's pins works as it is. `need` settles a netlist without
  asking when a known routing avoids those pins, and `rank.needed` reuses
  every routing it finds for the wires after.

### Not computed anywhere (the gap this phase fills)

1. **"Needed together"**: a solver proof that the netlists can, or cannot, do
   without a whole set. Only one wire at a time is asked.
2. **A combined router loss** for a set against the full arrangement. The
   design planned it (DESIGN line 314); "Piece 4 as built" says it was not
   built (line 346).
3. **Any ranking of copper only the solver can route.** `rank.removal` and
   `rank.needed` both route the battery with the firmware first
   (`rank.py:131`, `:198`), which raises `RouterCannot` (exit 2). So
   `v6_rails_on_chips`, and every proposal that moves a pin, cannot be ranked.
4. **A kept score.** `arrangement score` prints and saves nothing, and no
   server endpoint calls `score.compare`.
5. **The V6 numbers beside each proposal** in `V6_CROSSBAR_MATRIX.md`. Plan 4's
   "After this plan" asked for them; only the V6 doc's intro paragraph has
   them.

## The V6 proposals against the lab

"Solver only" means the format can write it and only the exact solver can
answer. The format checks for A1, A2, P3 to P5, R1, R4 and the port were
run in memory by a reader for this doc; none was scored.

| V6 doc item | What changes | As a file today | What the lab cannot say |
|---|---|---|---|
| P1 rails and GND on every breadboard chip (section 3) | 3 X pins per chip become TOP_RAIL, BOTTOM_RAIL, GND, from 3 of its 5 doubled lanes | `v6_rails_on_chips` is one choice of the 12 lanes. Solver only. The 12 lanes alone, as `remove`, are router and solver | Resistance ("halves the per-row resistance"); the router on the moved pins; any ranking |
| P2 probe feed off the fabric | Frees a K row, an L row and KL | `v6_feed_off`. Router and solver | A board with the feed off |
| P3 rows 29, 30, 59, 60 off K and L | (a) accept 56 rows; (b) the rows onto two chips' Y0; (c) a ninth breadboard chip; (d) "pair them" | (a) pins taken away: router and solver, and cases using those rows are "unplaced". (b) one row per Y0: solver only. (c) a `role: "bb"` chip: solver only | See "Doc errors" for (b), (c) and (d) |
| P4 ADC0 to 3 on L as well as K | Needs four free L pins | Three are freed (L.X0, L.X1, L.X3); three ADCs there: solver only | Sense taps, which are the point of it; the doc's fourth pin |
| P5 a second lane for the 8 single-lane pairs (AE AG BF BH CE CG DF DH) | No breadboard X pin is free, so it trades a lane | For example `/AE1` on the pins of `/AD1` and `/EH1`: solver only | Findings 14 and 15 already say single lanes cost the router -1 in all and no netlist needs one alone |
| A1 chip M as a mirror of K (section 4) | A new SF chip; one new X pin per breadboard chip; M's X carries the rails, GND, DAC0, DAC1, ADC0 to 3 | A `chips` entry with role `sf` passes the check. Solver only. Never scored | What M's other 7 X pins carry; the router's choice between K and M |
| A2 chip N as a bounce hub | Lanes from each breadboard chip to N's X; N's Y no-connect | Role `bb` with Y named `unconnected-…` passes. Solver only. Never scored | N's lanes join two X pins, a wire shape `rank.wires` does not rank |
| A3 A1 and A2 together | Fourteen chips; 3 of each breadboard chip's 5 second lanes | Solver only | The doc's reason for it is contradicted (see "Doc errors") |
| A4 a 16x16 or 8x32 part for K and L | A bigger chip | Cannot: every chip is 16 X by 8 Y | More rows on the same lanes add no copper anyway; only new lanes do |
| R1 low-ohm power taps | A mux from rows 1, 8, 15, 22, 31, 38, 45, 52 to the rails, outside the crossbar | Roughly, as an SF chip: solver only | A switch with its own ohms; a mux closing one channel at a time. The lab would score R1 worse than P1 on the one thing it improves |
| R2 P1 for analog circuits | As P1 | As P1 | An audio or op-amp class (`typical` is the nearest) |
| R4 placing pins by use; a port for the Nano header | Moves UART or GPIO pins; new port nodes | Moving V5 nodes: solver only | Netlists that use new nodes |
| R5 a sense chip | An SF chip with ADC0 to 3 and 12 hub lanes | The format can write it, but all X pins of I to L are in use, and the doc does not say where the 12 come from | Sense taps |
| Section 6 the expansion port | Port lines on I and J; second hub lanes | New nodes such as `150` on J.X0: solver only | Netlists that use new nodes |
| Section 7 the router's descriptor queries | A router refactor, not copper | Out of this phase (Kevin chose lab only) | |

R3 (short paths for power, not signals) is a principle with no copper of
its own. The section 2 chokepoints suggest the natural sets: the K lanes,
the L lanes, the bounce rows, the SF lanes, the hub lanes, the single-lane
pairs.

**The pin budget** (V6 doc, end of section 4): all 16 X pins of each
breadboard chip are in use (12 to other breadboard chips, 4 to the SF
chips), and each chip is in 5 doubled pairs, so 5 second-lane pins are what
can be traded. P1 takes 3, A1 takes 1, A2 takes 1 or 2. P1, A1 and A2 with
one lane each use all 5; with two A2 lanes some pair loses its last direct
lane. Every X pin of I to L is named, and their 8 Y pins are one per
breadboard chip.

## What is measured (2026-11-22, router at 5374d38)

From the README's findings 11 to 16, which give the cases and commands:

- **The feed costs the router one case.** The firmware's router, V5's copper,
  256 cases: 244 fully routed with the feed on, 245 with it off
  (`k_rows_overflow_metric`).
- **P1 saves crosspoints and loses no netlist.** The exact solver, firmware
  rule, feed off, `v6_rails_on_chips` against V5, 44 netlists of dense, real
  and stress: all routable on both; 861 crosspoints against 955 over the 38
  proved on both.
- **The router is not monotone.** `v6_feed_off`, one wire taken away at a
  time: more primaries without 13 of the 94 wires, the same without 24, fewer
  without 57.
- **The router's losses:** the 48 lanes between breadboard chips -1 in all,
  the 32 lanes to SF chips +151, the 8 bounce rows +22, the 6 hub lanes +32.
  Most costly: `CI` +10, `IJ` +9.
- **The copper needs hardly any single wire.** The exact solver, firmware
  rule, 5 s a question, 244 netlists: 86 of the 94 wires are needed by none;
  the eight lanes into K (`AK` to `HK`) are each needed by one,
  `k_rows_overflow_metric`. No answer was left unknown. 43 minutes.
- **With the feed off the router leaves one more unclaimed pin**
  (`stress/six_hub_lanes`, chip D's x7). A router bug, not a lab one.

The README's own summary: "Which sets of wires can go together is not
answered by either column". That is this phase.

## What will make a set answer slow or wrong

- **The router is not monotone,** so a set's loss is not the sum of its
  wires' losses. Each set is measured whole.
- **The solver is monotone in copper taken away.** If the netlists can do
  without a set, they can do without any part of it; if they cannot do
  without a set, they cannot without anything containing it. A search can
  prune on both.
- **The number of sets is the cost.** 94 wires make 4,371 pairs and 134,044
  triples. One wire taken away cost the router 1.5 s over 256 cases (plan 4,
  "Measured"); the solver takes about a second a question, 5 s at most by
  default; one full `--needed` was 43 minutes. So the design must say which
  sets are asked: the V6 doc's named ones, a per-chip budget, a greedy
  search, or something else. That is the main design question.
- **"Unknown" is sticky and varies.** Answers near the time limit vary from
  run to run. `ceiling.verdict` caches a timed-out "unknown" (asking again
  at the same seconds returns it until other seconds or `lab.py clean`).
  `rank.need` calls `ceiling.ask` directly and caches nothing.
- **Crashes read as losses.** `rank.removal` counts a crash or timeout as 0
  primaries routed. With pins blocked, a netlist that reaches net 59 is a
  crash by the lab's own guard (`BLOCK_NET`, `runner.py:36`). A combined loss
  must keep these apart.
- **Unroutable on the full copper reads as "unknown".** `rank.needed` calls a
  netlist the solver cannot route on the full copper "unknown" for every
  wire. Copper that gives lanes up makes more of those, mixing "impossible
  anyway" with "out of time".
- **Names depend on order.** `rank.without` names a set `"<name> without A,
  B"` in the order given, and rank files and server runs are keyed by name.
  `rank.fabric_of(a)` is a digest of the copper that does not depend on
  order. A rank file name does not record its classes either: a "Rank now"
  over fewer classes replaces the kept file.
- **The router's cache follows the lab's own files.** A cached result's key
  includes a stamp of `runner.py`, `copper.py`, `ceiling.py`,
  `test/hil/routing_check.py` and `fabric_v5.py` (`runner.py:250`). Editing
  any of them makes every cached router result unusable. Results are keyed by
  the pins blocked, not the arrangement's name, so a set and a saved file of
  the same copper share them.
- **Two sources of netlists.** `score.compare` takes them from V5's copper;
  `rank.needed` and `lab.py ceiling` take them from the arrangement when the
  router can run it. The bridges the firmware allows could differ; how often
  is not measured.
- **`score.VERDICTS` omits "nothing"**, which `ceiling.verdict` can return, so
  a score's counts may not add up to its cases.
- **Grown lengths are lower bounds** when the next probe "failed", and the
  bisection assumes routability is monotone in the list's length.

## Doc errors and disagreements found while writing this

In `V6_CROSSBAR_MATRIX.md` (ask Kevin what he meant before scoring these):

- P1's text has K give up its three rail pins (K.X4, K.X5, K.X15); the
  shipped `v6_rails_on_chips` keeps them and L.X15, and finding 12 is for
  that copper.
- P3 (c) points at section 4 for a ninth breadboard chip; section 4 has none.
- P3 (d), "pair them (29 and 59 on adjacent pins)", is already V5: 29 is
  K.X0, 59 is K.X1, 30 is L.X0, 60 is L.X1.
- P3 (b) puts four rows on two Y0 pins; what that means is not clear.
- P4 counts four L pins freed by moving 30, 60 and ADC4; that is three.
- A2 says two lanes per breadboard chip; the cost model says one, two at
  most.
- C3 says `nano_dense_metric` has two nets fail; findings 8 and 10 say it
  routes today (those were the September router's misses, fixed by the hub
  tier).
- A3's reason ("the nano-dense case needs A2, the K-overflow case needs A1")
  is contradicted: both route on V5's copper with the feed off (findings 8,
  10, 11, 12).
- C1 has the feed on GP_8; a booted board with its top OLED on feeds from
  GPIO 6 (README "Checked against a board").

In the lab's own docs:

- `DESIGN_ROUTING_LAB.md` line 236 says the ohms default is 60; the page and
  plan 4 say 42.
- The time of `rank --needed` over the default classes: README "The lane
  ranking" says 40 minutes, finding 15 says 43, `lab.py rank --help` says
  "over an hour", the page says "the better part of an hour", `server.py`
  says "can take hours".
- README (line 529) says a ranking file is set aside for "a new `--needed`
  over other classes"; the code sets it aside for any new `--needed` over old
  solver columns.
- README line 340's "20 s by default" holds for `ceiling` and the page; `score`
  asks 10 s and 20 s, `rank --needed` 5 s.
- `lab.py`'s usage text (lines 6 to 17) lists neither `rank` nor
  `arrangement score`.
- Plan 4's "Two engines" constraint is narrower than what was built: the
  router is also refused when one pin of a node that keeps another is taken
  away (DESIGN, "Piece 4 as built").
- The README gives the full battery as about 2,260 cases in one place and
  2,259 in another.

## Ask Kevin before starting

He leaves during long runs, so ask everything at the start.

1. **What answer he wants for a set:** the solver's proof that the netlists
   can do without it, the router's combined loss, or both. And what for: how
   many pins on which chips he wants freed, and for what (the budget above).
2. **Which proposals first,** and whether adding chips (A1 to A4) is in this
   phase. The V6 doc calls adding chips "a separate decision".
3. **P1:** which 3 lanes per chip (the shipped file is one choice), and
   whether K keeps its rail pins and what they become if not.
4. **The V6 doc's unclear items:** P3 (b) and (d), P4's fourth pin, A1's 7
   spare X pins, A2's one or two lanes, R5's 12 hub lanes.
5. **New nodes** (port lines, ADCs on L): accept that no netlist can use them,
   or model them as V5 nodes moved to new wires.
6. **Page or command line,** and whether set results are kept as files.
7. **Where the numbers land:** beside each proposal in `V6_CROSSBAR_MATRIX.md`,
   as plan 4's "After this plan" says.
8. **The design's form:** a piece 5 in `DESIGN_ROUTING_LAB.md` (amending its
   status, goals and build order) or a new design doc.
9. **Long unattended runs:** the go-ahead for runs of an hour or more, with
   nothing heavy beside them.
10. **How the plan is built:** subagent-driven or inline, and whether to use
    workflows.
11. **The plan-4 worktree:** whether to remove it once its two ranking files
    are copied.

## Rulings in force from plan 4

Still true at 263225a:

1. Taking away one pin of a node that keeps another (GND) makes an
   arrangement solver only.
2. With `"feed": true`, every feed end must keep a pin, or the arrangement
   is refused; `arrangement.with_feed` raises on the same.
3. The misspelling rule as written under "An arrangement file" above.
4. Ranking files live at `build/rank/<variant hash>_<name>.json` with a
   `"fabric"` digest and `"nodes_as_v5"`. Re-ranking the router on the same
   copper carries the solver's columns over. A file holding solver columns is
   copied aside first (`<stem>.set-aside.json`, then `-2`, `-3`) when other
   copper or new solver columns would replace it. A router-only file is
   simply overwritten.
5. Rankings narrowed by `--wires` or `--case` are printed, not kept. One
   narrowed only by `--classes`, or the page's "Rank now", replaces the file.
6. A set of wires taken away is a run, not a combined-loss number.
7. `edge.grow` reports a harness crash or timeout as "failed", which proves
   nothing.
8. A run in which the router closes a crosspoint on a taken pin fails.
   (`rank` counts such runs in `used_after`, which nothing prints.)
9. `lab.py arrangement score` asks 10 s a case and 20 s a grow probe unless
   `--seconds` says otherwise (one value sets both).
10. On copper only the solver can route, the table's row beside the solver's
    picture is the router's run on V5's copper with that feed; the page says
    so.

## Known small gaps, not fixed

- `rank.needed` counts a netlist the solver proves unroutable on the full
  copper as "unknown" for every wire. Matters for this phase (above).
- `rank.removal` folds a router crash or timeout into the loss. Matters for
  any combined loss (above).
- A file named `arrangements/v5.json` would be listed twice and never loaded
  by name.
- Picking arrangements quickly twice on the page can draw the first one.
- `server.ran_on` is keyed by name and never cleared; editing a file and
  re-running other classes on the page mixes copper under one name.
- A node placed on a breadboard chip's Y0 gets no pad in the fabric drawing,
  and a removed node's wire keeps one. P3 (b) and (a) hit exactly these.
- `web/lab.js` is tested only by string checks and `node --check`. Page work
  for sets would need checking in the browser by hand.
- `fabric_view.py:193`: two pads of node buses with no SF X pin overlap their
  labels (drawing only).

## House conventions for the design and the plan

- **Plan header,** as plans 3 and 4: a sentence-case title (`# Routing lab,
  plan 5: …`), the "For agentic workers" line word for word, then
  **Goal**, **Architecture**, **Tech Stack**, **Spec** (design sections by
  heading).
- **Sections in order:** Global Constraints; "Measured before writing this
  plan (date, router at …)", from throwaway prototypes ("The tasks' tests are
  what must hold"); File structure (a table, each path new or modify);
  Review Focus (opening "The inputs the design is silent on that are most
  likely to bite. Each has its test in the task named.", then numbered bold
  inputs with their tasks); the tasks; Not in this plan; After this plan.
- **Global Constraints:** plan 4's eleven carry over, with "Two engines"
  widened to the rule as built (ruling 1 above).
- **A task:** `### Task N: <plain title>`; `**Files:**` (Create, Modify);
  `**Interfaces:**` (Consumes, Produces with exact signatures, dict keys,
  flags, output text, HTTP codes); rules not open to reinterpretation marked
  "(binding)"; checkbox steps: write the failing tests, run to see them fail,
  implement, run all tests, check in the browser for page work, commit with
  the exact message. The last task is "Documents" (README, design, the V6
  doc).
- **Tests:** `tools/routing_lab/tests/test_<module>.py`, methods named as
  plain sentences, solver tests behind
  `@unittest.skipUnless(ceiling.solver_installed(), NEEDS_SOLVER)`.
- **Commits:** `Routing lab: <what now exists>` or `Routing lab page: …`; a
  body paragraph, and for measuring tasks "Measured <date>: <engine>,
  <arrangement>, <feed>, <cases>:" with the numbers.
- **The design:** a piece section of bullets that each open with a bold
  phrase; "Widened on <date> by …" when Kevin's answers change it; a "Piece N
  as built (date)" subsection opening "Built as above, with these
  differences:"; numbers in the README's findings, not the design.
- **Style:** short present-tense sentences; "must" and "never", not
  "should"; "for example", never "e.g."; no em dashes; plain words ("taken
  away", "wire", "copper", "netlist", "the firmware's router", "the exact
  solver"); every number dated with its engine, arrangement, feed and cases;
  "unknown", "not asked", "not confirmed" spelled out; on the page, red only
  for problems.

## Standing constraints

- Nothing under `src/` is edited. `test/hil/` is read only. Nothing under
  `tools/routing_lab/harness/` is edited (the board check is recorded for the
  harness's hash).
- Never push. Never touch `.github/workflows/release.yml`. Stage files by
  name; never commit `.pio/**/firmware.uf2`. No attribution lines in commit
  messages or pull request descriptions.
- The lab imports only the standard library; `ortools` only in
  `solver/solve.py`.
- Flashing a board needs Kevin's go-ahead each time.
- Never touch the main checkout's uncommitted work (above).

## Commands

From the new worktree's root:

```bash
python3 tools/routing_lab/lab.py solver-setup
```

```bash
python3 -m unittest discover -s tools/routing_lab/tests -t tools/routing_lab
```

```bash
python3 tools/routing_lab/lab.py arrangement list
```

```bash
python3 tools/routing_lab/lab.py arrangement score v6_rails_on_chips --against v5 --grow 2
```

```bash
python3 tools/routing_lab/lab.py rank --needed
```

```bash
python3 tools/routing_lab/lab.py serve --port 8770
```