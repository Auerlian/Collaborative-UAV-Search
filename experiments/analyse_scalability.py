#!/usr/bin/env python3
"""Summarise completed and failed runs without omitting unmatched seeds."""
import argparse
import csv
import json
from pathlib import Path
import random
import statistics


def mean(values):
    return statistics.mean(values) if values else None


def interval(values):
    if len(values) < 2:
        return (None, None)
    rng = random.Random(20261204)
    draws = sorted(statistics.mean(rng.choices(values, k=len(values))) for _ in range(5000))
    return (draws[125], draws[4874])


def write_csv(path, rows, columns):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def geometry(world):
    """run_scalability.world_geometry_sha256 for results recorded before it was kept (None without the world)."""
    if not world.exists():
        return None
    import importlib.util
    spec = importlib.util.spec_from_file_location('rs', Path(__file__).with_name('run_scalability.py'))
    rs = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rs)
    return rs.world_geometry_sha256(world)


def overall(results):
    """The whole-experiment figures the report quotes: success, targets located, deployments lost, false confirmations."""
    done = [r for r in results if r['status'] not in ('interrupted', 'infrastructure_failure')]
    targets = sum(r.get('target_total') or 0 for r in done)
    deployed = sum(r['drones'] for r in done)
    pct = lambda a, b: f'{100 * a / b:.1f}%' if b else '—'
    success = sum(r['status'] == 'success' for r in done)
    found = sum(r.get('matched_targets') or 0 for r in done)
    lost = sum(r.get('drones_lost') or 0 for r in done)
    false = sum(r.get('false_confirmations') or 0 for r in done)
    return ['## Overall', '', f'Scored runs: {len(done)} (infrastructure failures and interrupted runs are not scored).',
            f'Successful: {success} ({pct(success, len(done))}). Targets located: {found} of {targets} ({pct(found, targets)}).',
            f'UAV deployments lost: {lost} of {deployed} ({pct(lost, deployed)}). False confirmations: {false}.']


def comparison(results, earlier):
    """Run-by-run before/after on the same seed and fleet size, checking the worlds are the same building."""
    old = {}
    for path in sorted((earlier / 'runs').glob('*/result.json')):
        r = json.loads(path.read_text())
        r['world'] = r.get('world_geometry_sha256') or geometry(earlier / 'worlds' / f"seed-{r['seed']}.sdf")
        r.setdefault('false_confirmations', max(0, (r.get('confirmed_targets') or 0) - (r.get('matched_targets') or 0)))
        old[(r['seed'], r['drones'])] = r
    fmt = lambda r: ('—' if not r else f"{r['status']}, {r.get('matched_targets')}/{r.get('target_total')}"
                     + (f", {r['time_all_targets_s']:.0f} s" if r.get('time_all_targets_s') else '')
                     + f", lost {r.get('drones_lost') or 0}"
                     + (f", {r['false_confirmations']} false" if r.get('false_confirmations') else ''))
    lines = [f'## Compared with {earlier.name}', '', '| Seed | Drones | Before | After | Same world |', '|---:|---:|---|---|---|']
    for r in sorted(results, key=lambda x: (x['seed'], x['drones'])):
        before = old.get((r['seed'], r['drones']))
        same = '—' if not before else ('yes' if before.get('world') == r['world'] else 'NO')
        lines.append(f"| {r['seed']} | {r['drones']} | {fmt(before)} | {fmt(r)} | {same} |")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--compare', type=Path, help='an earlier experiment folder to compare run by run (same seeds)')
    args = parser.parse_args()
    output = args.output.resolve()
    manifest = json.loads((output / 'manifest.json').read_text())
    results = [json.loads(p.read_text()) for p in sorted((output / 'runs').glob('*/result.json'))]
    for r in results:
        r['world'] = r.get('world_geometry_sha256') or geometry(output / 'worlds' / f"seed-{r['seed']}.sdf")
        if r.get('false_confirmations') is None and r.get('confirmed_targets') is not None:
            r['false_confirmations'] = max(0, r['confirmed_targets'] - (r.get('matched_targets') or 0))
        r['fleet_operational'] = len(set(r.get('drones_operational') or [])) >= r['drones']
        r['valid_for_comparison'] = r['fleet_operational'] and r['status'] == 'success'
    fields = ['run_id','seed','drones','status','fleet_operational','valid_for_comparison','reason','target_total','confirmed_targets','matched_targets',
              'confirmation_times_s','time_all_targets_s','mission_time_s','wall_seconds','mission_wall_seconds',
              'real_time_factor','drones_operational','drones_lost','drones_crashed','localisation_lost','false_confirmations',
              'collisions','distance_m','world_sha256','world_geometry_sha256','git_commit']
    write_csv(output/'runs.csv', results, fields)
    by = {(r['seed'], r['drones']): r for r in results}
    paired=[]
    for seed in manifest['seeds']:
        row={'seed':seed}
        for n in range(1,6):
            r=by.get((seed,n),{})
            row[f'd{n}_status'] = ('not_operational' if r.get('status') == 'success' and not r.get('fleet_operational')
                                   else r.get('status','not_run'))
            row[f'd{n}_time']=r.get('time_all_targets_s')
            row[f'd{n}_world']=r.get('world')
        paired.append(row)
    write_csv(output/'paired.csv', paired, ['seed']+[f'd{n}_{x}' for n in range(1,6) for x in ('status','time','world')])
    complete=[p for p in paired if all(p[f'd{n}_status']=='success' for n in range(1,6))
              and len({p[f'd{n}_world'] for n in range(1,6)}) == 1]
    aggregates=[]
    for n in range(1,6):
        attempted=[r for r in results if r['drones']==n and r['status']!='interrupted']
        successful=[r['time_all_targets_s'] for r in attempted if r['valid_for_comparison'] and r.get('time_all_targets_s') is not None]
        lo,hi=interval(successful)
        matched_base=[p['d1_time'] for p in complete]
        matched_n=[p[f'd{n}_time'] for p in complete]
        speedup=mean(matched_base)/mean(matched_n) if matched_n and mean(matched_n) else None
        differences = [p['d1_time'] - p[f'd{n}_time'] for p in complete]
        diff_lo, diff_hi = interval(differences)
        speed_lo = speed_hi = None
        if len(complete) >= 2:
            rng = random.Random(20261204)
            ratios = []
            for _ in range(5000):
                sample = rng.choices(complete, k=len(complete))
                denominator = mean([p[f'd{n}_time'] for p in sample])
                if denominator:
                    ratios.append(mean([p['d1_time'] for p in sample]) / denominator)
            if ratios:
                ratios.sort()
                speed_lo, speed_hi = ratios[int(.025 * len(ratios))], ratios[int(.975 * (len(ratios)-1))]
        prev = [p[f'd{n-1}_time'] for p in complete] if n > 1 else []
        improvement = 100 * (1 - mean(matched_n) / mean(prev)) if prev and mean(prev) else None
        aggregates.append({'drones':n,'runs':len(attempted),'successes':len(successful),
                           'success_rate':len(successful)/len(attempted) if attempted else None,
                           'mean_s':mean(successful),'median_s':statistics.median(successful) if successful else None,
                           'std_s':statistics.stdev(successful) if len(successful)>1 else None,
                           'min_s':min(successful) if successful else None,'max_s':max(successful) if successful else None,
                           'ci_low_s':lo,'ci_high_s':hi,'matched_seeds':len(complete),
                           'speedup':speedup,'speedup_ci_low':speed_lo,'speedup_ci_high':speed_hi,'efficiency_pct':100*speedup/n if speedup is not None else None,
                           'improvement_over_previous_pct':improvement,
                           'paired_time_saved_ci_low_s':diff_lo,'paired_time_saved_ci_high_s':diff_hi})
    columns=list(aggregates[0])
    write_csv(output/'aggregate.csv', aggregates, columns)
    lines=['# Scalability experiment','',f"Seeds: {', '.join(map(str,manifest['seeds']))}.",
           f'Complete successful matched sets: {len(complete)}.',
           'Times describe successful runs where all requested drones became airborne; they can be biased when success rates differ.',
           'Speedup and efficiency use only seeds successful for all five fleet sizes.',
           'Bootstrap intervals are unstable with few seeds; this pilot is not conclusive.','',
           '| Drones | Attempts | Successes | Mean time (s) | Speedup |', '|---:|---:|---:|---:|---:|']
    for r in aggregates:
        fmt=lambda x: '—' if x is None else f'{x:.2f}'
        lines.append(f"| {r['drones']} | {r['runs']} | {r['successes']} | {fmt(r['mean_s'])} | {fmt(r['speedup'])} |")
    lines += ['', *overall(results)]
    if args.compare:
        lines += ['', *comparison(results, args.compare.resolve())]
    (output/'report.md').write_text('\n'.join(lines)+'\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        xs = list(range(1, 6))
        def graph(name, ylabel, values, reference=None):
            fig, ax = plt.subplots(figsize=(7, 4.5))
            vals = [float('nan') if v is None else v for v in values]
            ax.plot(xs, vals, marker='o', label='Observed')
            if reference is not None:
                ax.plot(xs, reference, '--', label='Linear reference')
                ax.legend()
            ax.set(xlabel='Number of drones', ylabel=ylabel, xticks=xs)
            ax.grid(alpha=.25)
            fig.tight_layout()
            fig.savefig(output / name, dpi=200)
            plt.close(fig)
        fig, ax = plt.subplots(figsize=(7, 4.5))
        for x in aggregates:
            if x['mean_s'] is not None:
                if x['ci_low_s'] is not None:
                    ax.errorbar(x['drones'], x['mean_s'], yerr=[[x['mean_s']-x['ci_low_s']],
                                [x['ci_high_s']-x['mean_s']]], fmt='o', capsize=4, color='#286bd1')
                else:
                    ax.plot(x['drones'], x['mean_s'], 'o', color='#286bd1')
        ax.set(xlabel='Number of drones', ylabel='Mean time to all targets (simulation s)', xticks=xs)
        ax.grid(alpha=.25)
        fig.tight_layout()
        fig.savefig(output/'mean_time.png', dpi=200)
        plt.close(fig)
        graph('speedup.png', 'Speedup on fully matched successful seeds', [x['speedup'] for x in aggregates], xs)
        graph('efficiency.png', 'Parallel efficiency (%)', [x['efficiency_pct'] for x in aggregates])
        graph('success_rate.png', 'Success rate', [x['success_rate'] for x in aggregates])
        distributions = [[r['time_all_targets_s'] for r in results if r['drones']==n and r['valid_for_comparison']
                          and r.get('time_all_targets_s') is not None] for n in xs]
        fig, ax = plt.subplots(figsize=(7, 4.5))
        available = [(n, vals) for n, vals in zip(xs, distributions) if vals]
        if available:
            ax.boxplot([vals for _, vals in available], positions=[n for n, _ in available])
        ax.set(xlabel='Number of drones', ylabel='Time to all targets (simulation s)', xticks=xs)
        fig.tight_layout()
        fig.savefig(output/'time_distribution.png', dpi=200)
        plt.close(fig)
    except ImportError:
        print('matplotlib unavailable: tables were generated but graphs were skipped')
    print(f'Wrote {len(results)} results and {len(complete)} complete matched sets to {output}')


if __name__ == '__main__':
    main()
