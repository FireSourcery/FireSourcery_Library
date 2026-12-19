"""List the relative markdown links whose target does not exist.

usage: python Scripts/check_links.py [--roots FILE] [--repo DIR]

--roots a file naming folders outside the repo to check as well (Scripts/README.md).
--repo  the repo root. Default: the parent of this script's folder.

Exit status 1 when a link is broken. Dot paths and draft notes `_*.md` are not checked.
"""
import sys

sys.dont_write_bytecode = True

import argparse
import os

import doc_links


def main():
    parser = argparse.ArgumentParser(description='List relative markdown links whose target does not exist.')
    parser.add_argument('--roots')
    parser.add_argument('--repo', default=doc_links.default_repo())
    args = parser.parse_args()
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(errors='backslashreplace')

    repo = os.path.abspath(args.repo)
    files = doc_links.collect(repo, args.roots, exts=('.md',))
    broken = 0
    for path, mode in sorted(files.items()):
        if mode == doc_links.REPORT:
            continue
        for number, target in doc_links.links(doc_links.read(path)):
            relative = doc_links.relative_path(target)
            if relative is None:
                continue
            if not os.path.exists(os.path.normpath(os.path.join(os.path.dirname(path), relative))):
                print('%s:%d: %s' % (path, number, target))
                broken += 1
    print('%d broken in %d files read.' % (broken, len(files)))
    sys.exit(1 if broken else 0)


if __name__ == '__main__':
    main()
