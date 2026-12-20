#!/usr/bin/env python3
"""Compare numeric result tables in the Word manuscript to the archived experiment data."""
import argparse
import csv
from collections import Counter
from functools import lru_cache
import json
import math
from pathlib import Path
import re
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'results'
REPORT = ROOT / 'deliverables' / '基于EGO-Planner的无人机轨迹规划仿真与改进.docx'
W = '{http://schemas.openxmlformats.org/wordprocessingml/2006/main}'


def text(xml):
    return ''.join(item.text or '' for item in xml.iter(W + 't')).strip()


def tables(path):
    """Locate tables by their printed captions, independently of the page and table order."""
    with ZipFile(path) as book:
        body = ET.fromstring(book.read('word/document.xml')).find(W + 'body')
    out = {}
    name = None
    for item in body:
        if item.tag == W + 'p':
            caption = re.match(r'表([A-Z0-9]+-\d+)\s', text(item))
            name = caption[1] if caption else None
        elif item.tag == W + 'tbl' and name:
            if name in out:
                raise ValueError('表号重复 ' + name)
            out[name] = [[text(c) for c in row.findall(W+'tc')] for row in item.findall(W+'tr')][1:]
            name = None
    return out


@lru_cache(None)
def rows(path):
    with (DATA/path).open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def pick(table, folder, scene='overall', mode=None, key='scene'):
    data = rows(folder + '/' + table + '.csv')
    match = [r for r in data if r[key] == scene and (mode is None or r['mode'] == mode)]
    if len(match) != 1:
        raise ValueError(f'{folder}/{table}: {scene} {mode}, {len(match)} 条匹配记录')
    return match[0]


def values(row, keys):
    return [float(row[k]) for k in keys.split()]


class Audit:
    def __init__(self, doc):
        self.data = tables(doc)
        self.count = Counter()
        self.errors = []

    def check(self, name, row, expected, col=1):
        """Rows are numbered from 1 after the header, columns from 0."""
        for j, x in enumerate(expected, col):
            value = self.data[name][row-1][j].replace('−', '-').replace(' ', '')
            nums = re.findall(r'[-+]?\d+(?:\.\d+)?', value)
            ref = x if isinstance(x, (tuple, list, np.ndarray)) else [x]
            where = f'表{name} 数据第{row}行 第{j+1}列'
            if len(nums) != len(ref):
                self.errors.append(f'{where} “{value}” 应含 {len(ref)} 个数值')
                continue
            for s, r in zip(nums, ref):
                self.count[name] += 1
                # Allow half a unit of the displayed last place and floating point noise.
                places = len(s.partition('.')[2])
                delta = abs(float(s)-float(r))
                if not math.isfinite(delta) or delta > .5 * 10**(-places) + 1.e-10:
                    self.errors.append(f'{where} “{s}” 与归档值 {r} 不符')


def upstream(a):
    summary = json.loads((DATA/'stock/summary.json').read_text())
    params, f = summary['mockamap'], summary['flight']
    dims = [round(params[k+'_length']/params['resolution']) for k in 'xyz']
    for i, value in enumerate([dims + [params['resolution']], summary['goal_m'],
                               [f['published_splines'], f['replacements']],
                               [f['odom_samples'], f['path_length_m']],
                               [1, f['published_splines'], f['command_samples']], f['held_s']], 1):
        a.check('2-1', i, [value], 2)


def local(a):
    for i, row in enumerate(a.data['5-1'], 1):
        r = pick('summary', 'pilot', 'sweep_'+format(float(row[0]), '.6f'), key='group')
        a.check('5-1', i, [r['accepted'], r['jerk_change_pct'], 100*float(r['min_distance_diff']),
                           r['peak_jerk_new']])
    for i, scene in enumerate(['open', 'pillar', 'gates', 'vertical', 'forest', 'overall'], 1):
        r = pick('summary', 'test', scene, key='group')
        a.check('5-3', i, values(r, 'valid jerk_base jerk_new jerk_change_pct median_pct'))
        for group, col in [('test', 1), ('holdout', 4)]:
            x = pick('summary', 'recovery/'+group, 'all' if scene == 'overall' else scene, key='group')
            n, failed, bad = values(x, 'requested no_plan uncertified')
            a.check('6-1', i, [n-failed-bad, failed, bad], col)
            if group == 'test':
                a.check('5-2', i, [n, failed, bad, r['valid'], r['accepted']])
    r = pick('summary', 'test', key='group')
    for i, measure in enumerate(['time', 'length', 'min_distance', 'peak_speed', 'peak_acc', 'peak_jerk'], 1):
        a.check('5-4', i, [r[measure+'_'+k] for k in ('base', 'new', 'diff')])
    a.check('5-5', 1, [r['valid'], 0, 0, r['d33_base'], 0])
    for i, method in enumerate(['raw', 'post', 'zero', 'band', 'overall'], 2):
        v = pick('summary', 'test', method, key='group')
        a.check('5-5', i, values(v, 'kept_valid jerk_change_pct band_decreased d33_new drops_33'))
    for i, stat in enumerate(['plan_us', 'extra_us', 'total_us'], 1):
        data = [float(x[stat])/1000 for x in rows('test/attempts.csv') if int(x['valid'])]
        a.check('5-6', i, np.percentile(data, [50, 95, 100]))
    for i, row in enumerate(a.data['6-2'], 1):
        group = {'正式集': 'test', '新种子': 'holdout'}[row[0]]
        policy = {'保留合格解': 'all', '机身筛选': 'clearance_policy'}[row[1]]
        r = pick('summary', 'recovery/'+group, policy, key='group')
        a.check('6-2', i, values(r, 'kept recovered min_clearance_m median_duration_s'), 2)
    for k, mode in enumerate(['base', 'guard'], 1):
        r = pick('metrics', 'test', 'pillar_1054', mode, key='id')
        for i, v in enumerate(values(r, 'n time jerk peak_jerk length min_distance band'), 1):
            a.check('B-1', i, [v], k)


def typical(a):
    for k, scene in enumerate(['slalom', 'passage', 'rise', 'overall'], 1):
        for title in ['flights', 'reserve', 'replication', 'footprint']:
            left, right = [pick('summary', title, scene, mode) for mode in ('base', 'guard')]
            p = pick('pairs', title, scene)
            n = p['paired']
            if title == 'flights':
                for j, m in enumerate([left, right]):
                    a.check('5-7', 2*k-1+j, [*values(m, 'elapsed length min_distance'),
                                             100*float(m['tracking_rmse'])], 2)
                a.check('5-8', k, [n, values(left, 'reference_jerk reference_jerk_sd'),
                                   values(right, 'reference_jerk reference_jerk_sd'), p['change_pct']])
            if title == 'reserve':
                a.check('5-9', k, [(p['improved'], n), p['change_pct'], 100*float(p['delta_distance']),
                                   p['delta_time'], (left['arrived'], right['arrived'])])
            if title == 'flights' or (title == 'reserve' and scene == 'overall'):
                v = pick('attitude_summary', title, scene)
                a.check('5-10', k if title == 'flights' else 5,
                        [*values(v, 'rate_rms_base rate_rms_guard rate_rms_pct'),
                         (v['rate_rms_improved'], n), (v['rate_peak_improved'], n)])
            if title in ('replication', 'footprint'):
                a.check('5-11' if title == 'replication' else '5-12', k,
                        [left['reference_jerk'], right['reference_jerk'], p['change_pct'],
                         left['min_distance'], right['min_distance']])


def scene(label):
    parts = label.split()
    if label in ('总体', '均值'):
        return 'overall'
    return {'噪声': 'perlin', '柱环': 'forest'}[parts[0]] + parts[1]


def clouds(a):
    for i, c in enumerate(a.data['6-3'], 1):
        m = json.loads((DATA/'complex/maps'/(scene(c[0])+'.json')).read_text())
        a.check('6-3', i, [m['start'][:2], m['goal'][:2], m['straight_m'], m['occupied_runs']])
    for i, c in enumerate(a.data['6-4'], 1):
        data = [values(r, 'reference_jerk elapsed tracking_rmse envelope_gap')
                for r in rows('engineering/guide-development.csv') if r['variant'] == c[0]]
        jerk, elapsed, rmse, gap = np.asarray(data).T
        if len(data) != 4:
            a.errors.append(f'表6-4 中 {c[0]} 的开发试验数量异常')
        a.check('6-4', i, [jerk.mean(), elapsed.mean(), rmse.mean()*100, gap.min()*100], 2)
    groups = {'整格反向两图': 'envelope_reverse', '分层反向两图': 'layers_reverse',
              '整格正向八图': 'envelope', '分层正向八图': 'layers'}
    for table, group in [('6-5', 'complex_guide'), ('6-6', 'complex'), ('6-8', 'reverse'),
                         ('6-10', 'adaptive'), ('6-12', '')]:
        for i, c in enumerate(a.data[table], 1):
            name = groups[c[0]] if table == '6-12' else group
            sc = 'overall' if table == '6-12' else scene(c[0])
            if table == '6-10' and c[0].endswith('反向'):
                name += '_reverse'
            sides = [pick('summary', name, sc, mode) for mode in ('base', 'guard')]
            p = pick('pairs', name, sc)
            change = p['change_pct']
            if table in ('6-5', '6-6'):
                a.check(table, i, [sides[0]['clean_arrived'], sides[1]['clean_arrived'], change,
                                   p['delta_time'], float(p['delta_tracking_rmse'])*100])
            elif table == '6-8':
                a.check(table, i, [sides[0]['elapsed'], sides[1]['elapsed'], change,
                                   float(p['delta_tracking_rmse'])*100])
            else:
                nums = [r['clean_arrived'] if table == '6-10'
                        else [r['clean_arrived'], r['n']] for r in sides]
                a.check(table, i, [*nums, p['both_arrived'], change, p['delta_time']])
    for j, name in enumerate(['complex_guide', 'complex'], 1):
        g = pick('guidance', name)
        for i, val in enumerate([g['n'], g['attempts'], g['published'], g['ego'], [g['bend'], g['restart']],
                                 g['retries'], g['updated'], *(np.asarray(values(g, 'median_us p95_us max_us'))/1000)], 1):
            a.check('6-7', i, [val], j)
    for i, c in enumerate(a.data['6-9'], 1):
        batch = {'转弯引导': 'complex', '增加短接': 'terminal'}[c[1]]
        data = [values(r, 'uses time_38 path_38 elapsed') for r in rows('terminal/approach.csv')
                if r['mode'] == 'guard' and r['batch'] == batch and r['scene'] == scene(c[0])]
        d = np.asarray(data)
        a.check('6-9', i, [d[:, 0].sum(), *d[:, 1:].mean(axis=0)], 2)
    for i, c in enumerate(a.data['6-11'], 1):
        r = next(v for v in rows('engineering/lookahead.csv') if v['id'] == c[0])
        a.check('6-11', i, [*values(r, 'published active'), 100*float(r['full_distance']),
                            100*float(r['executed_distance'])])
        if c[-1] != ('是' if int(r['enters']) else '否'):
            a.errors.append(f'表6-11 数据第{i}行 体素相交记录不符')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('docx', type=Path, nargs='?', default=REPORT)
    args = parser.parse_args()
    audit = Audit(args.docx)
    upstream(audit)
    local(audit)
    typical(audit)
    clouds(audit)
    n = sum(audit.count.values())
    if len(audit.count) != 26 or n != 679:
        audit.errors.append(f'数据表数量或数值个数不符，已读 {len(audit.count)} 张表、{n} 个数值')
    if audit.errors:
        raise SystemExit('\n'.join(audit.errors))
    print(f'论文复核通过。{len(audit.count)} 张表中的 {n} 个数值与实验归档一致。')


if __name__ == '__main__':
    main()
