#!/usr/bin/env python3
"""Read OAK crash dumps and camera launch logs into a few lines a person can act on (E-018).

  python3 scripts/oak_crash_summary.py                      # every dump in ~/.cache/depthai/crashdumps
  python3 scripts/oak_crash_summary.py --log launch.log     # crashes, recoveries in a launch log
  python3 scripts/oak_crash_summary.py --dumps DIR --log F

A depthai crash dump (.tar.gz, or .json) holds crashReports: which processor crashed, the error
text, the firmware file/line/function of a failed assert or the trap name, and each thread's
state; plus the depthai commit and device id. The firmware location is what Luxonis needs and
what tells a host-side trigger (a control message, a link error) from an internal fault.
Standard library only; reads unknown layouts without failing (prints their keys instead).
"""
import argparse
import glob
import io
import json
import os
import re
import sys
import tarfile
from datetime import datetime


def _json_members(path):
    """Yield (name, parsed json) for a dump file: .tar.gz with json inside, or a .json."""
    if path.endswith('.json'):
        with open(path) as f:
            yield os.path.basename(path), json.load(f)
        return
    with tarfile.open(path) as t:
        for m in t.getmembers():
            if m.isfile() and m.name.endswith('.json'):
                data = t.extractfile(m).read()
                try:
                    yield m.name, json.load(io.BytesIO(data))
                except ValueError:
                    continue


def _find(obj, key):
    """First value of `key` anywhere inside obj (dicts/lists), or None."""
    if isinstance(obj, dict):
        if key in obj:
            return obj[key]
        for v in obj.values():
            r = _find(v, key)
            if r is not None:
                return r
    elif isinstance(obj, list):
        for v in obj:
            r = _find(v, key)
            if r is not None:
                return r
    return None


def summarize_report(rep):
    """One crash report -> dict of the fields that locate the fault."""
    info = rep.get('errorSourceInfo') or {}
    a = info.get('assertContext') or {}
    trap = info.get('trapContext') or {}
    tid = rep.get('crashedThreadId')
    thread = None
    for th in rep.get('threadCallstack') or []:
        if tid is not None and th.get('threadId') == tid:
            thread = th.get('threadName')
            break
    where = ''
    if a.get('fileName') or a.get('functionName'):
        where = ('%s:%s %s' % (a.get('fileName', '?'), a.get('line', '?'), a.get('functionName', ''))).strip()
    return {'processor': rep.get('processor'), 'error': (rep.get('errorSource') or '').strip(),
            'where': where, 'trap': trap.get('trapName') or '', 'thread': thread or '',
            'error_id': info.get('errorId')}


def summarize_dump(path):
    out = []
    for name, js in _json_members(path):
        reports = _find(js, 'crashReports')
        commit = _find(js, 'depthaiCommitHash') or ''
        if not isinstance(reports, list) or not reports:
            keys = sorted(js.keys()) if isinstance(js, dict) else type(js).__name__
            out.append({'file': name, 'unknown_layout': keys, 'commit': commit})
            continue
        for rep in reports:
            if isinstance(rep, dict):
                d = summarize_report(rep)
                d.update(file=name, commit=commit)
                out.append(d)
    return out


def dump_time(path):
    m = re.search(r'(\d{4}-\d{2}-\d{2})_(\d{2})_(\d{2})_(\d{2})', os.path.basename(path))
    if m:
        return '%s %s:%s:%s' % m.groups()
    return datetime.fromtimestamp(os.path.getmtime(path)).strftime('%Y-%m-%d %H:%M:%S')


def report_dumps(root):
    files = sorted(glob.glob(os.path.join(root, '**', '*.tar.gz'), recursive=True) +
                   glob.glob(os.path.join(root, '**', '*.json'), recursive=True), key=os.path.getmtime)
    print('== crash dumps in %s: %d' % (root, len(files)))
    places = {}
    for f in files:
        try:
            rows = summarize_dump(f)
        except (OSError, tarfile.TarError, ValueError) as e:
            print('%s  %s: unreadable (%s)' % (dump_time(f), os.path.basename(f), e))
            continue
        for r in rows:
            if 'unknown_layout' in r:
                print('%s  %s: no crashReports; keys %s' % (dump_time(f), r['file'], r['unknown_layout']))
                continue
            key = r['where'] or r['trap'] or r['error'][:80]
            places[key] = places.get(key, 0) + 1
            print('%s  cpu %s  thread %-14s %s%s%s' % (
                dump_time(f), r['processor'], r['thread'] or '?', r['where'] or r['trap'] or '-',
                ('  | ' + r['error'][:120]) if r['error'] else '',
                ('  | depthai ' + r['commit'][:10]) if r['commit'] else ''))
    if places:
        print('== where it crashed (count)')
        for k, n in sorted(places.items(), key=lambda kv: -kv[1]):
            print('%4d  %s' % (n, k))
    return len(files)


_TS = re.compile(r'\[(\d{10})\.(\d+)\]|\[(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d+)\]')


def _t(line):
    m = _TS.search(line)
    if not m:
        return None
    if m.group(1):
        return float(m.group(1) + '.' + m.group(2))
    return datetime.strptime(m.group(3), '%Y-%m-%d %H:%M:%S.%f').timestamp()


def analyse_log(lines):
    """Camera launch log -> ready/crash/recovery timeline. Pure: returns a dict."""
    ready, errors, crashes, watchdog_restarts, deaths = [], [], [], 0, 0
    for line in lines:
        t = _t(line)
        if 'Driver ready!' in line and t is not None:
            ready.append(t)
        elif 'X_LINK_ERROR' in line and t is not None:
            if not errors or t - errors[-1] > 2.0:      # one event logs one line per stream
                errors.append(t)
        elif 'has crashed' in line:
            crashes.append(t)
        elif 'streams stale, restarting the driver' in line:
            watchdog_restarts += 1
        elif 'process has died' in line:
            deaths += 1
    up = []      # ready -> next link error: how long the camera ran each time
    for r in ready:
        nxt = [e for e in errors if e > r]
        up.append(nxt[0] - r if nxt else None)
    down = []    # link error -> next ready: how long without picture
    for e in errors:
        nxt = [r for r in ready if r > e]
        down.append(nxt[0] - e if nxt else None)
    return {'ready': len(ready), 'link_errors': len(errors), 'crashes': len(crashes),
            'watchdog_restarts': watchdog_restarts, 'process_deaths': deaths,
            'uptimes_s': up, 'outages_s': down}


def report_log(path):
    with open(path, errors='replace') as f:
        a = analyse_log(f)
    fmt = lambda xs: ' '.join('%.0f' % x if x is not None else 'open' for x in xs) or '-'   # noqa: E731
    print('== launch log %s' % path)
    print('driver ready %d x, link errors %d, firmware crashes %d, watchdog restarts %d, process deaths %d' % (
        a['ready'], a['link_errors'], a['crashes'], a['watchdog_restarts'], a['process_deaths']))
    print('ran before each link error (s): %s' % fmt(a['uptimes_s']))
    print('without picture after each error (s): %s' % fmt(a['outages_s']))
    return a


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--dumps', default=os.path.expanduser('~/.cache/depthai/crashdumps'))
    ap.add_argument('--log', help='a camera launch log to analyse')
    ap.add_argument('--no-dumps', action='store_true')
    args = ap.parse_args(argv)
    if not args.no_dumps:
        report_dumps(args.dumps)
    if args.log:
        report_log(args.log)
    return 0


if __name__ == '__main__':
    sys.exit(main())
