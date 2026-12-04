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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    manifest = json.loads((output / 'manifest.json').read_text())
    results = [json.loads(p.read_text()) for p in sorted((output / 'runs').glob('*/result.json'))]
    for r in results:
        r['fleet_operational'] = len(set(r.get('drones_operational') or [])) >= r['drones']
        r['valid_for_comparison'] = r['fleet_operational'] and r['status'] == 'success'
    fields = ['run_id','seed','drones','status','fleet_operational','valid_for_comparison','reason','target_total','confirmed_targets','matched_targets',
              'confirmation_times_s','time_all_targets_s','mission_time_s','wall_seconds','mission_wall_seconds',
              'real_time_factor','drones_operational','drones_lost','collisions','distance_m','world_sha256','git_commit']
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
            row[f'd{n}_world']=r.get('world_sha256')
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
