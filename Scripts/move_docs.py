"""Move files in the repo and rewrite what points at them.

usage: python Scripts/move_docs.py MOVES [--roots FILE] [--repo DIR] [--moved] [--apply] [-v]

MOVES   a text file, one move per line: `old -> new`, paths relative to the repo root. `#` starts a comment.
--roots a file naming folders outside the repo that cite its files (Scripts/README.md).
--repo  the repo root. Default: the parent of this script's folder.
--moved the files already sit at their new paths: move nothing, and rewrite only the links that are broken.
--apply move and rewrite. Without it, print what would change.

Rewritten:
- a relative markdown link to a moved file, and every relative link inside a moved file
- a link's label, when it is the moved file's name or its repo path
- a mention of a moved file's repo path in text (.md .h .c .py), with either slash
"""
import sys

sys.dont_write_bytecode = True

import argparse
import os
import re
import subprocess

import doc_links
from doc_links import FULL, LINKS, REPORT


def load_moves(moves_file):
    moves = {}
    with open(moves_file, encoding='utf-8') as fh:
        for number, line in enumerate(fh, 1):
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            old, arrow, new = line.partition('->')
            if not arrow or not old.strip() or not new.strip():
                raise SystemExit('%s:%d: expected "old -> new"' % (moves_file, number))
            moves[old.strip().replace('\\', '/')] = new.strip().replace('\\', '/')
    return moves


def main():
    parser = argparse.ArgumentParser(description='Move files and rewrite what points at them.')
    parser.add_argument('moves')
    parser.add_argument('--roots')
    parser.add_argument('--repo', default=doc_links.default_repo())
    parser.add_argument('--moved', action='store_true', help='the files are already at their new paths: repair broken links only')
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('-v', '--verbose', action='store_true', help='print every change, not the first six per file')
    args = parser.parse_args()
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='backslashreplace')

    repo = os.path.abspath(args.repo)
    moves = load_moves(args.moves)
    moved = {doc_links.norm(os.path.join(repo, old)): os.path.normpath(os.path.join(repo, new)) for old, new in moves.items()}
    origin = {doc_links.norm(new_abs): os.path.normpath(os.path.join(repo, old)) for old, new_abs in zip(moves, moved.values())}

    def repo_path(path):
        return os.path.relpath(path, repo).replace('\\', '/')

    def rewrite_links(text, file_old, file_new, log):
        def fn(label, target):
            path = doc_links.relative_path(target)
            if path is None:
                return None
            if args.moved and os.path.exists(os.path.normpath(os.path.join(os.path.dirname(file_new), path))):
                return None  # valid from where the file sits now
            old_abs = os.path.normpath(os.path.join(os.path.dirname(file_old), path))
            new_abs = moved.get(doc_links.norm(old_abs))
            if args.moved and new_abs is None and not os.path.exists(old_abs):
                return None  # broken before the move as well
            new_target, new_label = target, label
            if new_abs or file_new != file_old:
                rel = os.path.relpath(new_abs or old_abs, os.path.dirname(file_new)).replace('\\', '/')
                if path.endswith('/'):
                    rel += '/'
                if os.path.normpath(rel) != os.path.normpath(path) or '\\' in target:
                    new_target = doc_links.with_path(target, rel)
            if new_abs and label is not None:
                if label == repo_path(old_abs):
                    new_label = repo_path(new_abs)
                elif label == os.path.basename(old_abs):
                    new_label = os.path.basename(new_abs)
            if new_target == target and new_label == label:
                return None
            log.append('%s -> %s' % (target, new_target))
            return new_label, new_target

        return doc_links.rewrite(text, fn)

    mentions = []
    for old in sorted(moves, key=len, reverse=True):
        pattern = r'(?<![A-Za-z0-9_.\-])' + r'[\\/]'.join(re.escape(part) for part in old.split('/')) + r'(?![A-Za-z0-9_])'
        mentions.append((re.compile(pattern), moves[old]))

    def rewrite_mentions(text, log):
        for pattern, new in mentions:
            def replace(match, new=new):
                out = new.replace('/', '\\') if '\\' in match.group(0) else new
                log.append('text %s -> %s' % (match.group(0), out))
                return out
            text = pattern.sub(replace, text)
        return text

    changed = []
    files = doc_links.collect(repo, args.roots)
    for path, mode in sorted(files.items()):
        if args.moved:
            file_old, file_new = origin.get(doc_links.norm(path), path), path
        else:
            file_old, file_new = path, moved.get(doc_links.norm(path), path)
        text = doc_links.read(path)
        log = []
        new_text = rewrite_links(text, file_old, file_new, log) if path.endswith('.md') else text
        if mode in (FULL, REPORT):
            new_text = rewrite_mentions(new_text, log)
        if new_text != text:
            changed.append((path, file_new, new_text, log, mode))

    applied = [c for c in changed if c[4] != REPORT]
    print('files read: %d, to rewrite: %d, changes: %d' % (len(files), len(applied), sum(len(c[3]) for c in applied)))
    for path, _, _, log, mode in changed:
        note = 'NOT REWRITTEN (dot path or draft)' if mode == REPORT else mode
        print('\n%s [%s] %d' % (path, note, len(log)))
        for entry in log if args.verbose else log[:6]:
            print('    ' + entry)
        if not args.verbose and len(log) > 6:
            print('    ...')

    if args.moved:
        missing = [new for new in moves.values() if not os.path.isfile(os.path.join(repo, new))]
        taken = [old for old in moves if os.path.exists(os.path.join(repo, old))]
    else:
        missing = [old for old in moves if not os.path.isfile(os.path.join(repo, old))]
        taken = [new for new in moves.values() if os.path.exists(os.path.join(repo, new))]
    for path in missing:
        print('\nMISSING: ' + path)
    for path in taken:
        print('\nEXISTS, and should not: ' + path)
    if not args.apply:
        print('\ndry run: nothing changed. --apply to do it.')
        return
    if missing or taken:
        raise SystemExit('nothing moved: fix the moves file first.')

    if args.moved:
        moves = {}
    tracked = subprocess.run(['git', '-C', repo, 'ls-files', '-z'], capture_output=True, check=True).stdout.decode('utf-8', 'surrogateescape')
    tracked = set(doc_links.norm(os.path.join(repo, rel)) for rel in tracked.split('\0') if rel)
    for old, new in moves.items():
        source, target = os.path.join(repo, old), os.path.join(repo, new)
        os.makedirs(os.path.dirname(target), exist_ok=True)
        if doc_links.norm(source) in tracked:
            subprocess.run(['git', '-C', repo, 'mv', old, new], check=True)
        else:
            os.replace(source, target)
    for _, file_new, new_text, _, _ in applied:
        doc_links.write(file_new, new_text)
    print('\napplied: %d moved, %d rewritten.' % (len(moves), len(applied)))


if __name__ == '__main__':
    main()
