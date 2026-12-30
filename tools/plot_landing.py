"""Plot one run of an eval_landing.py recording.

    python3 tools/plot_landing.py landings.csv plot.png [--run N]

Left: the drone's and the marker's paths seen from above, from the start of the search
to touchdown. Right: horizontal distance from the marker and height above it over the
same time, shaded by landing_node's state.
"""
import argparse
import csv

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from eval_landing import split_runs  # noqa: E402

VISION = ('search', 'approach', 'track', 'descend', 'final', 'lost', 'done')
COLOURS = {'search': '#d9d9d9', 'approach': '#a6cee3', 'track': '#b2df8a', 'descend': '#1f78b4',
           'final': '#33a02c', 'lost': '#e31a1c', 'done': '#ffffff'}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('png')
    ap.add_argument('--run', type=int, default=1)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.csv)))
    for r in rows:
        for k in r:
            if k != 'state':
                r[k] = float(r[k])
    run = split_runs(rows)[args.run - 1]
    # From the search to 3 s after touchdown.
    vision = [r for r in run if r['state'] in VISION]
    done = [r for r in vision if r['state'] == 'done']
    end = done[0]['t'] + 3.0 if done else vision[-1]['t']
    vision = [r for r in vision if r['t'] <= end]
    t0 = vision[0]['t']

    fig, (top, side) = plt.subplots(1, 2, figsize=(11, 4.6), gridspec_kw={'width_ratios': [1, 1.4]})
    top.plot([r['marker_east'] for r in vision], [r['marker_north'] for r in vision],
             color='0.5', lw=6, alpha=0.35, label='marker')
    top.plot([r['drone_east'] for r in vision], [r['drone_north'] for r in vision],
             color='#1f78b4', lw=1.5, label='drone')
    if done:
        d = done[0]
        top.plot(d['drone_east'], d['drone_north'], 'o', color='#33a02c', label='touchdown')
    top.plot(vision[0]['drone_east'], vision[0]['drone_north'], 'k^', label='search starts')
    top.set_aspect('equal', adjustable='datalim')
    top.set_xlabel('east (m)')
    top.set_ylabel('north (m)')
    top.set_title('Seen from above')
    top.legend(loc='best', fontsize=8)
    top.grid(alpha=0.3)

    t = [r['t'] - t0 for r in vision]
    distance = [100 * (r['north'] ** 2 + r['east'] ** 2) ** 0.5 for r in vision]
    side.plot(t, distance, color='#1f78b4', label='horizontal distance')
    side.axhline(20, color='#e31a1c', lw=0.8, ls=':', label='20 cm')
    side.set_ylim(0, min(100, max(distance) * 1.1))
    side.set_ylabel('horizontal distance from the marker (cm)')
    height = side.twinx()
    height.plot(t, [r['height'] for r in vision], color='0.3', ls='--', label='height above marker')
    height.set_ylim(0, None)
    height.set_ylabel('height above the marker (m)')
    start = 0
    for i in range(1, len(vision) + 1):
        if i == len(vision) or vision[i]['state'] != vision[start]['state']:
            state, end_t = vision[start]['state'], t[min(i, len(t) - 1)]
            side.axvspan(t[start], end_t, color=COLOURS.get(state, 'w'), alpha=0.25, lw=0)
            if end_t - t[start] > 1.5:
                side.text((t[start] + end_t) / 2, 0.97, state, ha='center', va='top',
                          transform=side.get_xaxis_transform(), fontsize=8)
            start = i
    side.set_xlabel('time since the search began (s)')
    side.set_title('Distance and height')
    lines = side.get_legend_handles_labels()
    more = height.get_legend_handles_labels()
    side.legend(lines[0] + more[0], lines[1] + more[1], loc='center right', fontsize=8)
    side.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(args.png, dpi=110)
    print(f'wrote {args.png}')


if __name__ == '__main__':
    main()
