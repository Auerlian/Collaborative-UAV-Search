"""Shared print styling for the fleet coordination figures."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / 'output'
PALETTE = dict(unknown='#ffffff', free='#f1f1ed', searched='#c8e3d7', frontier='#e5bd5d',
               occupied='#474747', low='#f6e8b4', medium='#f3c491', high='#e99191',
               explore='#3a77af', search='#d27e3e', confirm='#579b7e',
               explorer='#5b8fc1', standard='#7bb9a1', searcher='#d99569')


def setup():
    names = {f.name for f in font_manager.fontManager.ttflist}
    family = next((n for n in ('Times New Roman', 'Nimbus Roman', 'Liberation Serif', 'DejaVu Serif') if n in names), 'serif')
    plt.rcParams.update({'font.family':'serif','font.serif':[family], 'font.size':7,
        'axes.titlesize':7.3, 'axes.labelsize':7, 'xtick.labelsize':6, 'ytick.labelsize':6,
        'legend.fontsize':6, 'axes.linewidth':0.55, 'lines.linewidth':0.8,
        'pdf.fonttype':42, 'ps.fonttype':42, 'svg.fonttype':'none', 'savefig.facecolor':'white',
        'figure.facecolor':'white'})


def save(fig, name):
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for ext in ('pdf','svg','png'):
        path = OUTPUT / f'{name}.{ext}'
        fig.savefig(path, dpi=450, facecolor='white')
        if ext == 'svg':
            path.write_text('\n'.join(line.rstrip() for line in path.read_text().splitlines()) + '\n')
    plt.close(fig)
