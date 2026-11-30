#!/usr/bin/env python3
"""Aggregate results.csv of a campaign into tables, plots and a Markdown report.

    python3 analyze.py results_dir          # writes results_dir/report.md and results_dir/fig_*.png
Only measured rows are used; INVALID trials are listed but excluded from the statistics.
"""
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

d = sys.argv[1]
df = pd.read_csv(os.path.join(d, 'results.csv'))
df = df.drop_duplicates('test_id', keep='last').reset_index(drop=True)      # last attempt wins (INVALID were repeated)
for c in ['insertion_time', 'total_time', 'time_to_contact', 'time_search', 'time_insert', 'max_force', 'mean_force',
          'force_overshoot_after_contact', 'fz_osc_rms_search', 'final_depth', 'final_dx', 'final_dy', 'rtf']:
    df[c] = pd.to_numeric(df[c], errors='coerce')
df['offset_mm'] = np.hypot(df.initial_offset_x, df.initial_offset_y) * 1e3
df['axis'] = np.where(df.initial_offset_x.abs() > 0, 'x', np.where(df.initial_offset_y.abs() > 0, 'y', '0'))
df['delay_ms'] = df.sensor_delay * 1e3
df['phys_inserted'] = ((df.final_depth >= 0.0035) & (df.final_depth <= 0.006) & (df.final_dx.abs() <= 0.005) & (df.final_dy.abs() <= 0.005)).astype(int)
valid = df[df.outcome != 'INVALID']
out = []


def pct(s):
    return '%.0f %% (%d/%d)' % (100 * s.mean(), s.sum(), len(s)) if len(s) else 'n/a'


def md_table(t):
    t = t.copy()
    cols = list(t.columns)
    lines = ['| ' + ' | '.join(map(str, cols)) + ' |', '|' + '---|' * len(cols)]
    for _, r in t.iterrows():
        lines.append('| ' + ' | '.join('' if (isinstance(v, float) and np.isnan(v)) else str(v).replace('|', '\\|') for v in r) + ' |')
    return '\n'.join(lines)


def savefig(name):
    plt.tight_layout()
    plt.savefig(os.path.join(d, name), dpi=130)
    plt.close()


out.append('# HELENE force-guided screw insertion: validation campaign (simulation)\n')
out.append('Source: `%s` (%d trials, %d INVALID excluded from statistics). All numbers come from the Ignition '
           'simulation, not from the real robot: they say how the controller behaves in this model, not how the hardware '
           'behaves.\n' % (os.path.join(d, 'results.csv'), len(df), (df.outcome == 'INVALID').sum()))
out.append('## Outcomes\n')
out.append(md_table(df.groupby(['test_category', 'outcome']).size().unstack(fill_value=0).reset_index()) + '\n')

# A
A = valid[valid.test_category == 'A']
if len(A):
    out.append('## A. Repeatability (2.0 mm X + 1.5 mm Y offset, identical conditions)\n')
    out.append('Success: %s. Insertion time %.1f ± %.1f s, max force %.2f ± %.2f N, mean force %.2f ± %.2f N, '
               'final depth %.2f ± %.2f mm.\n' % (pct(A.success), A.insertion_time.mean(), A.insertion_time.std(),
               A.max_force.mean(), A.max_force.std(), A.mean_force.mean(), A.mean_force.std(),
               1e3 * A.final_depth.mean(), 1e3 * A.final_depth.std()))
    out.append('State sequences: ' + ', '.join('`%s` ×%d' % (k, v) for k, v in A.state_sequence.value_counts().items()) + '\n')

# B
B = valid[valid.test_category.isin(['B', 'B2'])]
if len(B):
    out.append('## B. Misalignment tolerance\n')
    g = B.groupby(['test_category', 'axis', 'offset_mm']).agg(n=('success', 'size'), success=('success', 'mean'), phys_inserted=('phys_inserted', 'mean'),
                                                              time=('total_time', 'mean'), max_force=('max_force', 'mean'),
                                                              depth_mm=('final_depth', lambda s: 1e3 * s.mean())).reset_index()
    out.append(md_table(g.round(2)) + '\n')
    fig, ax = plt.subplots(figsize=(6, 3.5))
    for (cat, axis), s in g.groupby(['test_category', 'axis']):
        ax.plot(s.offset_mm, 100 * s.success, 'o-', label='%s, %s' % ('plate height known' if cat == 'B' else 'spiral (unknown height)', axis))
    ax.set_xlabel('initial offset [mm]'); ax.set_ylabel('success [%]'); ax.set_ylim(-5, 105); ax.legend(fontsize=7); ax.grid(alpha=.3)
    savefig('fig_B_success_vs_offset.png')

# C
C = valid[valid.test_category == 'C']
if len(C):
    out.append('## C. Sensor delay\n')
    g = C.groupby('delay_ms').agg(n=('success', 'size'), success=('success', 'mean'), contact_s=('time_to_contact', 'mean'),
                                  overshoot_N=('force_overshoot_after_contact', 'mean'), max_force=('max_force', 'mean'),
                                  osc_rms=('fz_osc_rms_search', 'mean'), total_s=('total_time', 'mean')).reset_index()
    out.append(md_table(g.round(3)) + '\n')
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.3))
    ax[0].plot(g.delay_ms, 100 * g.success, 'o-'); ax[0].set_xlabel('delay [ms]'); ax[0].set_ylabel('success [%]'); ax[0].set_ylim(-5, 105)
    ax[1].plot(g.delay_ms, g.max_force, 'o-', label='max |F|'); ax[1].plot(g.delay_ms, g.overshoot_N, 's--', label='overshoot 1.5 s after contact')
    ax[1].set_xlabel('delay [ms]'); ax[1].set_ylabel('force [N]'); ax[1].legend(fontsize=7)
    for a in ax:
        a.grid(alpha=.3)
    savefig('fig_C_delay.png')

# D
D = valid[valid.test_category == 'D']
if len(D):
    out.append('## D. Sensor stiffness (the contact surface is rigid in the simulation and cannot be varied)\n')
    g = D.groupby('sensor_stiffness').agg(n=('success', 'size'), success=('success', 'mean'), max_force=('max_force', 'mean'),
                                          overshoot_N=('force_overshoot_after_contact', 'mean'), total_s=('total_time', 'mean')).reset_index()
    g['stiffness_N_per_mm'] = g.sensor_stiffness / 1e3
    out.append(md_table(g.round(3)) + '\n')
    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.semilogx(g.stiffness_N_per_mm, g.max_force, 'o-', label='max |F|')
    ax.semilogx(g.stiffness_N_per_mm, g.overshoot_N, 's--', label='overshoot')
    ax.set_xlabel('sensor stiffness [N/mm]'); ax.set_ylabel('force [N]'); ax.legend(); ax.grid(alpha=.3)
    savefig('fig_D_stiffness.png')

# E
E = df[df.test_category == 'E']
if len(E):
    out.append('## E. Safety / fault injection (test_pass = outcome equals the expected safe reaction)\n')
    t = E[['test_id', 'expected', 'outcome', 'test_pass', 'failure_reason', 'total_time', 'max_force', 'final_depth']].copy()
    out.append(md_table(t.round(3)) + '\n')

# overall statistics
if len(valid):
    ok = valid[valid.outcome == 'SUCCESS']
    out.append('## Overall statistics (SUCCESS trials)\n')
    out.append('n=%d. Insertion time mean %.1f s, std %.1f s. Max force mean %.2f N, std %.2f N, 95th percentile %.2f N.\n' % (
        len(ok), ok.insertion_time.mean(), ok.insertion_time.std(), ok.max_force.mean(), ok.max_force.std(), ok.max_force.quantile(.95)))
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.3))
    ax[0].hist(ok.max_force.dropna(), bins=15); ax[0].set_xlabel('max |F| per trial [N]'); ax[0].set_ylabel('trials')
    ax[1].hist(ok.insertion_time.dropna(), bins=15); ax[1].set_xlabel('insertion time [s]')
    savefig('fig_force_time_distributions.png')

# failures
F = df[~df.outcome.isin(['SUCCESS'])]
out.append('## Failure analysis (all non-SUCCESS trials, including expected safe stops)\n')
if len(F):
    out.append(md_table(F.groupby(['outcome', 'failure_reason']).size().rename('count').reset_index()) + '\n')
    inv = df[df.outcome == 'INVALID']
    if len(inv):
        out.append('INVALID trials still present after repetition: ' + ', '.join(inv.test_id) + '\n')

# RTF
out.append('## Infrastructure\n')
out.append('Real-time factor: min %.2f, mean %.2f. Start pose error max %.3f mm.\n' % (
    df.rtf.min(), df.rtf.mean(), 1e3 * pd.to_numeric(df.pose_error, errors='coerce').max()))
open(os.path.join(d, 'report_tables.md'), 'w').write('\n'.join(out))
print('\n'.join(out))
