# Strategy races

We try different settings on the same mock missions, then check the best ones
on separate scenarios before keeping a strategy.

## Run a race

Run these from the repository root. The output files go in `/tmp`.

```bash
python3 strategy_search.py --seed 7 --population 4 --generations 2 --proposal strategy_proposal_example.json --out /tmp/strategy-seed7.json
python3 strategy_search.py --replay /tmp/strategy-seed7.json
python3 strategy_search.py --replay /tmp/strategy-seed7.json --generation 0
```

Seed 7 finds quicker development results, but the validation check keeps the
current strategy. The supplied proposal misses a deadline that the current
strategy meets. This is why we check each scenario as well as the average time.

To see an accepted strategy and then continue from it, run these commands.

```bash
python3 strategy_search.py --seed 8 --generations 0 --out /tmp/strategy-seed8.json
python3 strategy_search.py --continue-from /tmp/strategy-seed8.json --seed 9 --generations 0 --out /tmp/strategy-next.json
```

Generation 0 includes the starting strategies and random candidates. The
`--generations` setting controls how many further generations of children run.
Continuation starts with the saved winner and records its parent run. It checks
the objective, model and fixtures, including the physical switching time.

## Follow the code

- `strategy_race.py` runs one mock mission using our task scheduler, role assigner
  and risk register. It records success, elapsed time and applied role changes.
- `strategy_search.py` checks settings, breeds candidates, compares results and
  saves the experiment. It ranks completed missions with all incidents resolved
  first, then time, then role changes. Validation must preserve every success of
  the current strategy and match or improve its overall score.
- `strategy_jobs.py` adapts the original lab server's thread, stop flag and saved
  result pattern for these team modules. `StrategyJobs.start()` starts a job,
  `read()` returns a snapshot and `stop()` requests cancellation. The completed
  or stopped result is saved before its final status becomes visible.

The settings we tune are the inspection backlog, nearest-task preference,
fixed Finder, Explorer reservation and switch penalty. The physical time needed
to switch roles comes from the fixture. Every candidate gets the same fixtures.

The population limit includes the baselines, current strategy and proposals.
An input needing more starting slots is rejected with the required size.
Duplicate settings share a race result. Each proposal still keeps its name,
hypothesis and matching candidate ID in the saved record.

Each generation saves three event timelines on the first development fixture
for the fixed baseline, dynamic baseline and current development leader.
The leader can still fail validation. `--generation` prints these saved events
in time order. The other fixtures keep their result summaries.

Press Ctrl+C during a command-line race to stop it. With `--out`, completed
candidate results and generation replays are saved. A stopped experiment keeps
the original strategy and records any passed validation as unapplied. An
interrupted candidate may need to be evaluated again in a later experiment.

## Checks and limits

```bash
python3 -m unittest test_strategy_search
```

The focused tests cover settings, repeatability, replay, continuation, proposal
duplicates, population bounds, scoring and stopping a background job during
diagnostics. That last test uses a stop flag to reproduce the timing reliably.

All inputs are mocks on one four-room layout. Timing and operator answers are
hand-written. The unrecovered-contact diagnostic is reported separately from
fitness. Validation scenarios are reused during selection. The background
runner is a Python interface, and these races currently run from the terminal.
The original HTML lab keeps its earlier race engine and saved runs. ROS/Gazebo
verification belongs to the integration work.
Separate abort and confirmed downed-UAV diagnostic fixtures are still pending
in this engine.
