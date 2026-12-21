#!/usr/bin/env python3
"""Repository consistency checks, run by CI and by agents before they finish.

Checks:
  1. PROJECT_MEMORY.md has every required section, a "Last updated" date, unique IDs, and
     no reference to an ID that is not defined (D-, C-, E-, Q-, T-).
  2. Every ROS package under src/ has a valid package.xml whose <name> matches its folder,
     and a README.md (warning only for packages without one, unless --strict).
  3. Every package appears in the repo map of PROJECT_MEMORY.md (warning).
  4. The feature registry (src/asv_bringup/config/features.yaml) parses and is consistent
     (D-022): known fields, fully qualified node names, no cycles, no boot -> on_demand needs.
  5. No ID is defined differently on another branch (P-01: two chats once both used E-025 and
     E-026). Checks every fetched remote branch's PROJECT_MEMORY.md; fetch first
     (`git fetch origin`) to compare against all of them.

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


def check_features():
    path = os.path.join(ROOT, 'src', 'asv_bringup', 'config', 'features.yaml')
    if not os.path.exists(path):
        errors.append('src/asv_bringup/config/features.yaml is missing (feature registry, D-022)')
        return
    sys.path.insert(0, os.path.join(ROOT, 'src', 'asv_system'))
    try:
        from asv_system.core.registry import RegistryError, load
    except ImportError as exc:          # PyYAML missing on this machine
        warnings.append(f'feature registry not checked: {exc}')
        return
    try:
        reg = load(path)
    except RegistryError as exc:
        errors.append(f'features.yaml: {exc}')
        return
    except Exception as exc:            # noqa: BLE001  YAML syntax
        errors.append(f'features.yaml: {exc}')
        return
    for f in reg.features.values():
        if f.status != 'planned' and f.managed and not f.nodes:
            errors.append(f'features.yaml: {f.name} is {f.status} but lists no nodes')


def _defs(text):
    out = {}
    for line in text.splitlines():
        m = re.match(r'^###\s+([DCE]-\d{3})\s*[·:-]?\s*(.*)$', line.strip())
        if m:
            out[m.group(1)] = m.group(2).strip()
    return out


def check_branches(memory_text):
    import subprocess
    try:
        refs = subprocess.run(['git', '-C', ROOT, 'for-each-ref', '--format=%(refname)', 'refs/remotes'],
                              capture_output=True, text=True, timeout=10).stdout.split()
    except (OSError, subprocess.SubprocessError):
        return
    mine = _defs(memory_text)
    for ref in refs:
        if ref.endswith('/HEAD'):
            continue
        r = subprocess.run(['git', '-C', ROOT, 'show', f'{ref}:PROJECT_MEMORY.md'],
                           capture_output=True, text=True, timeout=10)
        if r.returncode:
            continue
        for ident, title in _defs(r.stdout).items():
            if ident in mine and mine[ident][:40] != title[:40]:
                warnings.append(f'{ident} means "{title[:50]}" on {ref.split("/", 2)[-1]} but '
                                f'"{mine[ident][:50]}" here: renumber before merging (CLAUDE.md, IDs)')


def main():
    strict = '--strict' in sys.argv
    text = check_memory()
    check_packages(text, strict)
    check_features()
    if text:
        check_branches(text)
    for w in warnings:
        print('WARN ', w)
    for e in errors:
        print('ERROR', e)
    print(f'check_repo: {len(find_packages())} packages, {len(errors)} errors, '
          f'{len(warnings)} warnings')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
