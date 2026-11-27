#!/usr/bin/env python3
"""Repository consistency checks, run by CI and by agents before they finish.

Checks:
  1. PROJECT_MEMORY.md has every required section, a "Last updated" date, unique IDs, and
     no reference to an ID that is not defined (D-, C-, E-, Q-, T-).
  2. Every ROS package under src/ has a valid package.xml whose <name> matches its folder,
     and a README.md (warning only for packages without one, unless --strict).
  3. Every package appears in the repo map of PROJECT_MEMORY.md (warning).

Usage: python3 tools/check_repo.py [--strict]      exit code 1 on any error
"""
import os
import re
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MEMORY = os.path.join(ROOT, 'PROJECT_MEMORY.md')

REQUIRED_SECTIONS = [
    'How to use this file', 'Mission and scope', 'Hardware baseline', 'Architecture summary',
    'Current status', 'Plan', 'Decision log', 'Plan changes', 'Execution log', 'Error log',
    'Known pitfalls', 'Open questions', 'Pending hardware checks', 'Conventions', 'Repo map',
    'Related documents',
]
ID_RE = re.compile(r'\b([DCEQT])-(\d{3})\b')
# Definitions: "### D-001 ..." headings, or a table row starting "| T-101 |".
DEF_RE = re.compile(r'^(?:###\s+|\|\s*)([DCEQT]-\d{3})\b')

errors, warnings = [], []


def check_memory():
    if not os.path.exists(MEMORY):
        errors.append('PROJECT_MEMORY.md is missing')
        return ''
    text = open(MEMORY, encoding='utf-8').read()
    headings = re.findall(r'^## \d+\.\s+(.+)$', text, flags=re.M)
    for s in REQUIRED_SECTIONS:
        if not any(h.strip().startswith(s) for h in headings):
            errors.append(f'PROJECT_MEMORY.md: missing section "## n. {s}"')
    if not re.search(r'^Last updated: \d{4}-\d{2}-\d{2}', text, flags=re.M):
        errors.append('PROJECT_MEMORY.md: missing "Last updated: YYYY-MM-DD" line')
    defined = {}
    for n, line in enumerate(text.splitlines(), 1):
        m = DEF_RE.match(line.strip())
        if m:
            if m.group(1) in defined:
                errors.append(f'PROJECT_MEMORY.md:{n}: {m.group(1)} defined twice '
                              f'(first at line {defined[m.group(1)]})')
            else:
                defined[m.group(1)] = n
    # IDs may also be defined in the archive.
    arch = os.path.join(ROOT, 'docs', 'memory', 'archive')
    archived = set()
    if os.path.isdir(arch):
        for f in os.listdir(arch):
            if f.endswith('.md'):
                for line in open(os.path.join(arch, f), encoding='utf-8'):
                    m = DEF_RE.match(line.strip())
                    if m:
                        archived.add(m.group(1))
    for n, line in enumerate(text.splitlines(), 1):
        for kind, num in ID_RE.findall(line):
            ident = f'{kind}-{num}'
            if ident not in defined and ident not in archived and 'ID scheme' not in line:
                errors.append(f'PROJECT_MEMORY.md:{n}: {ident} referenced but not defined')
    return text


def find_packages():
    pkgs = []
    for dirpath, dirnames, filenames in os.walk(os.path.join(ROOT, 'src')):
        if 'COLCON_IGNORE' in filenames:
            dirnames[:] = []
            continue
        if 'package.xml' in filenames:
            pkgs.append(dirpath)
            dirnames[:] = []
    return sorted(pkgs)


def check_packages(memory_text, strict):
    for path in find_packages():
        rel = os.path.relpath(path, ROOT)
        try:
            name = ET.parse(os.path.join(path, 'package.xml')).getroot().findtext('name')
        except ET.ParseError as exc:
            errors.append(f'{rel}/package.xml: {exc}')
            continue
        if name != os.path.basename(path):
            errors.append(f'{rel}: package name "{name}" differs from folder name')
        if not os.path.exists(os.path.join(path, 'README.md')):
            (errors if strict else warnings).append(f'{rel}: no README.md')
        if memory_text and f'`{name}`' not in memory_text:
            warnings.append(f'{rel}: package `{name}` not listed in PROJECT_MEMORY.md repo map')


def main():
    strict = '--strict' in sys.argv
    text = check_memory()
    check_packages(text, strict)
    for w in warnings:
        print('WARN ', w)
    for e in errors:
        print('ERROR', e)
    print(f'check_repo: {len(find_packages())} packages, {len(errors)} errors, '
          f'{len(warnings)} warnings')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
