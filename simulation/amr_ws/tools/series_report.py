#!/usr/bin/env python3
"""Audit three consecutive trials per task. Invoke from amr_ws after sourcing Jazzy."""
import argparse
from pathlib import Path
import json
import re
from replay_localization import replay


def audit(parent, task):
    root = Path(parent)
    attempts = [line.split() for line in (root/'attempts.txt').read_text().splitlines()
                if line.startswith(task+' ')]
    if [row[1] for row in attempts] != ['1','2','3']:
        raise ValueError('Expected three numbered runs')
    last = None
    results = []
    for _, n, start, end, gap, status in attempts:
        path = root/f'{task}_{n}'
        if int(status) or int(end)<=int(start) or (last and not 0 <= int(start)-last <= 300):
            raise ValueError(f'Failed or mistimed attempt at {path}')
        last = int(end)
        log = (path/'launch.log').read_text()
        report = json.loads((path/'report.json').read_text())
        if (report['task'] != task or not report['finish_verified'] or
                report['outer_tape_touches'] != 0 or report['middle_tape_touches_following'] != 0):
            raise ValueError(f'Failed scoring checks at {path}')
        if re.search(r'Traceback|\[ERROR\]|Forced shutdown', log):
            raise ValueError(f'Failed shutdown at {path}')
        if task == 'task2':
            changes = [s for s in report['state_history'] if s['state'].startswith('CHANGE_')]
            if ([s['state'] for s in changes] != ['CHANGE_LEFT','CHANGE_RIGHT'] or
                    not all(s['detected'] and 0.35 < (s['range_m'] or 0.) <= 1.9 for s in changes)):
                raise ValueError(f'Check obstacle evidence at {path}')
        result = replay(path/'bag')
        elapsed = float(re.search(r'Execution time: ([0-9.]+) s',log)[1])
        results.append(dict(folder=str(path), elapsed_s=elapsed, started=int(start), ended=int(end),
                            gap_s=int(gap), replay=result, report=report))
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('task1')
    parser.add_argument('task2')
    parser.add_argument('--out', default='verification/results.json')
    args = parser.parse_args()
    tasks = {k: audit(getattr(args,k), k) for k in ('task1','task2')}
    combined = sum(min(row['elapsed_s'] for row in rows) for rows in tasks.values())
    Path(args.out).write_text(json.dumps(dict(tasks=tasks, combined_best_s=round(combined,2)), indent=2))
    print('Combined best time',round(combined,2))
