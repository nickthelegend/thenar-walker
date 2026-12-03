"""Slice the base v3 parts for the Bambu Lab P1S (0.4 nozzle, PLA Basic, textured PEI) with the installed Bambu Studio CLI.

    py -3.13 cad/tools/slice_v3.py
      -> cad/print/v3/sliced/*.3mf  (open in Bambu Studio -> Print; pick the AMS slot there)

Plates: tub (tree supports under the motor pods), 2 wheel hubs (tree supports under the web), inner + outer tyre
ring, battery tray + 2 straps. Run base_v3.py first: this reads cad/stl/v3.
"""
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import trimesh

import design as D
import slice_plates as S

STL = Path(D.CAD) / 'stl' / 'v3'
OUT = Path(D.CAD) / 'print' / 'v3'
SLICED = OUT / 'sliced'
FLAT = trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])      # wheel axis y -> z, inner face down

JOBS = {   # name: (support, times to print)
    'Plate_1_Tub': (True, 1),
    'Plate_2_Two_Wheel_Hubs': (True, 2),
    'Plate_3_Inner_and_Outer_Ring': (False, 4),
    'Plate_4_Battery_Tray_and_Straps': (False, 1),
}


def load(name):
    return trimesh.load(STL / (name + '.STL'))


def on_bed(m):
    m = m.copy()
    m.apply_translation([-(m.bounds[0][0] + m.bounds[1][0]) / 2, -(m.bounds[0][1] + m.bounds[1][1]) / 2, -m.bounds[0][2]])
    return m


def lay(m):
    m = m.copy()
    m.apply_transform(FLAT)
    return on_bed(m)


def diag_pair(a, b, d=55.0):
    a, b = a.copy(), b.copy()
    a.apply_translation([-d, d, 0])          # back-left / front-right: keeps clear of the P1S front-left exclusion zone
    b.apply_translation([d, -d, 0])
    return on_bed(trimesh.util.concatenate([a, b]))


def plates():
    tray = load('RR-13_Battery_Tray')
    strap = load('RR-14_Battery_Strap_x2')
    s1, s2 = on_bed(strap), on_bed(strap)
    s1.apply_translation([-30, 50, 0]); s2.apply_translation([30, 50, 0])
    tr = on_bed(tray); tr.apply_translation([0, -20, 0])
    return {
        'Plate_1_Tub': on_bed(load('RR-01v3_Tub_with_motor_pods')),
        'Plate_2_Two_Wheel_Hubs': diag_pair(lay(load('RR-09v3_Wheel_Hub_x4')), lay(load('RR-09v3_Wheel_Hub_x4'))),
        'Plate_3_Inner_and_Outer_Ring': diag_pair(lay(load('RR-10v3_Tyre_Ring_Inner_x4')), lay(load('RR-11v3_Tyre_Ring_Outer_x4'))),
        'Plate_4_Battery_Tray_and_Straps': on_bed(trimesh.util.concatenate([tr, s1, s2])),
    }


def profiles(folder, support):
    machine = S.resolve('Bambu Lab P1S 0.4 nozzle', 'machine')
    process = S.resolve('0.20mm Standard @BBL X1C', 'process')
    filament = S.resolve('Bambu PLA Basic @BBL X1C', 'filament')
    for d in (machine, process):
        d['curr_bed_type'] = 'Textured PEI Plate'
    process.update({'name': 'Thenar Walker v3 PLA 0.20', 'wall_loops': '4', 'sparse_infill_density': '25%',
                    'sparse_infill_pattern': 'gyroid', 'brim_type': 'auto_brim', 'enable_prime_tower': '0',
                    'enable_support': '1' if support else '0', 'support_type': 'tree(auto)',
                    'support_on_build_plate_only': '1'})
    paths = {}
    for k, d in (('machine', machine), ('process', process), ('filament', filament)):
        p = folder / f'{k}.json'
        p.write_text(json.dumps(d, indent=1), encoding='utf-8')
        paths[k] = p
    return paths


def main():
    SLICED.mkdir(parents=True, exist_ok=True)
    results = {}
    for name, m in plates().items():
        support, times = JOBS[name]
        src = OUT / (name + '.stl')
        m = m.copy()
        m.apply_translation([128.0, 128.0, 0])        # P1S bed is 0..256 from the front-left corner; centre the plate
        m.export(src)
        work = Path(tempfile.mkdtemp(prefix='twv3_'))
        prof = profiles(work, support)
        out_name = name + '_P1S_PLA.3mf'
        args = [str(S.BIN), '--debug', '3', '--load-settings', f"{prof['machine']};{prof['process']}", '--load-filaments', str(prof['filament']),
                '--arrange', '0', '--orient', '0', '--slice', '0', '--outputdir', str(SLICED), '--export-3mf', out_name, str(src)]
        run = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace', timeout=1800)
        (SLICED / (name + '_slicer.log')).write_text(run.stdout, encoding='utf-8')
        out = SLICED / out_name
        if run.returncode != 0 or not out.exists():
            print(f'{name}: FAILED (exit {run.returncode}) — {SLICED / (name + "_slicer.log")}')
            results[name] = {'failed': run.returncode}
            continue
        r = S.read_result(out)
        r.update({'size_mm': [round(v, 1) for v in m.extents], 'print_times': times, 'supports': support, 'file': str(out)})
        results[name] = r
        print(f"{name}: {r['time']}, {r['weight_g']} g, {' x '.join(f'{v:.0f}' for v in m.extents)} mm, print x{times}")
    json.dump(results, open(SLICED / 'results.json', 'w'), indent=1)


if __name__ == '__main__':
    sys.exit(main())
