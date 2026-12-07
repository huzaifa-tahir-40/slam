#!/usr/bin/env python3
"""Plot saved maps (maps/map_<YYYYMMDD_HHMMSS>.csv) by their time stamp.

  python3 plot_map.py 20261207_165903              one map
  python3 plot_map.py 20261207_165903 20260824_141334    several maps, overlaid
  python3 plot_map.py 20261207                     every map of that day (prefix match)
  python3 plot_map.py latest                       the newest map
  python3 plot_map.py --list                       show which maps exist

Options:  --dir maps      folder that holds the map files (default: maps/ next to this script)
          --save out.png  write a picture instead of opening a window

A full file name or path (maps/map_20261207_165903.csv, map.csv) is accepted as well.
"""
import argparse
import glob
import os
import sys

import numpy as np

COLOURS = ['#257de0', '#f47230', '#00b894', '#8e5bd6', '#c9a400', '#d6457a']


def find_maps(maps_dir):
    return sorted(glob.glob(os.path.join(maps_dir, 'map_*.csv')))


def resolve(arg, maps_dir):
    """Map files that belong to one command-line argument."""
    if os.path.isfile(arg):
        return [arg]
    if os.path.isfile(os.path.join(maps_dir, arg)):
        return [os.path.join(maps_dir, arg)]
    maps = find_maps(maps_dir)
    if arg == 'latest':
        return maps[-1:]
    stamp = arg[4:] if arg.startswith('map_') else arg
    stamp = stamp[:-4] if stamp.endswith('.csv') else stamp
    return [m for m in maps if os.path.basename(m)[4:].startswith(stamp)]


def load(path):
    """x, y columns of a map file; the header line is skipped if there is one."""
    with open(path) as f:
        first = f.readline()
    try:
        float(first.split(',')[0])
        skip = 0
    except ValueError:
        skip = 1
    pts = np.loadtxt(path, delimiter=',', skiprows=skip, usecols=(0, 1), ndmin=2)
    return pts[np.all(np.isfinite(pts), axis=1)]


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description='Plot saved maps by time stamp (YYYYMMDD_HHMMSS).')
    ap.add_argument('stamps', nargs='*', help="time stamp(s), a prefix of one, 'latest', or a file")
    ap.add_argument('--dir', default=os.path.join(here, 'maps'), help='folder with the map files')
    ap.add_argument('--save', metavar='FILE', help='write the plot to FILE instead of showing it')
    ap.add_argument('--list', action='store_true', help='list the available maps and exit')
    args = ap.parse_args()

    if args.list or not args.stamps:
        maps = find_maps(args.dir)
        print(f'{len(maps)} map(s) in {args.dir}:')
        for m in maps:
            print('  ', os.path.basename(m)[4:-4])
        if not args.list:
            print('\nGive one or more of these time stamps as arguments.')
        return 0

    files = []
    for a in args.stamps:
        found = resolve(a, args.dir)
        if not found:
            print(f"No map matches '{a}' in {args.dir}  (try --list)", file=sys.stderr)
            return 1
        files += [f for f in found if f not in files]

    import matplotlib
    if args.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(8, 7))
    for i, path in enumerate(files):
        pts = load(path)
        name = os.path.basename(path)
        label = name[4:-4] if name.startswith('map_') else name
        ax.scatter(pts[:, 0], pts[:, 1], s=2, color=COLOURS[i % len(COLOURS)],
                   label=f'{label}  ({len(pts)} points)')
        print(f'{name}: {len(pts)} points, x {pts[:, 0].min():.2f} .. {pts[:, 0].max():.2f} m, '
              f'y {pts[:, 1].min():.2f} .. {pts[:, 1].max():.2f} m')
    ax.plot(0, 0, marker='+', color='#191919', markersize=12, linestyle='none', label='map origin')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(color='#e7e7e7')
    ax.set_axisbelow(True)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    leg = ax.legend(loc='upper center', bbox_to_anchor=(0.5, 1.12), ncol=2, frameon=False)
    handles = getattr(leg, 'legend_handles', None) or leg.legendHandles    # name changed in matplotlib 3.7
    for handle in handles[:len(files)]:
        handle.set_sizes([30])              # map dots are tiny in the plot; make them readable here
    fig.tight_layout()

    if args.save:
        fig.savefig(args.save, dpi=150)
        print('saved', args.save)
    else:
        plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
