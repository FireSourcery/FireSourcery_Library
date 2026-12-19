"""Shared by move_docs.py and check_links.py: which files are read, and markdown link parsing."""
import os
import re
import subprocess
import urllib.parse

FULL, LINKS, REPORT = 'full', 'links', 'report'
TEXT_EXTS = ('.md', '.h', '.c', '.py')
VENDOR_DIRS = ('External',)


def default_repo():
    """The repo this script sits in: the parent of its folder."""
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def norm(path):
    return os.path.normcase(os.path.normpath(path))


def under(path, root):
    path, root = norm(path), norm(root)
    return path == root or path.startswith(root + os.sep)


def repo_files(repo, exts=TEXT_EXTS):
    """{path: mode} for the repo's files that git tracks or does not ignore.

    REPORT marks a dot path or a draft note `_*.md`: read, never rewritten (Docs/Conventions/LeadingDot.md).
    """
    out = subprocess.run(['git', '-C', repo, 'ls-files', '-co', '--exclude-standard', '-z'],
                         capture_output=True, check=True).stdout.decode('utf-8', 'surrogateescape')
    files = {}
    for rel in filter(None, out.split('\0')):
        parts = rel.split('/')
        if not rel.endswith(exts) or parts[0] in VENDOR_DIRS:
            continue
        path = os.path.join(repo, *parts)
        if not os.path.isfile(path):
            continue
        outside = any(p.startswith('.') for p in parts) or (parts[-1].startswith('_') and rel.endswith('.md'))
        files[path] = REPORT if outside else FULL
    return files


def load_roots(roots_file):
    """[(kind, path)] from a roots file: lines `scan PATH`, `links PATH`, `skip PATH`, relative to the file."""
    roots = []
    base = os.path.dirname(os.path.abspath(roots_file))
    with open(roots_file, encoding='utf-8') as fh:
        for number, line in enumerate(fh, 1):
            line = line.split('#', 1)[0].strip()
            if not line:
                continue
            kind, _, path = line.partition(' ')
            if kind not in ('scan', 'links', 'skip') or not path.strip():
                raise SystemExit('%s:%d: expected "scan|links|skip PATH"' % (roots_file, number))
            roots.append((kind, os.path.normpath(os.path.join(base, path.strip()))))
    return roots


def outside_files(roots, exts=TEXT_EXTS):
    """{path: mode} for the files under the scan and links roots. The deepest root decides; skip wins."""
    files = {}
    modes = {'scan': FULL, 'links': LINKS}
    for kind, root in sorted((r for r in roots if r[0] in modes), key=lambda r: len(r[1])):
        if os.path.isfile(root):
            found = [root]
        elif os.path.isdir(root):
            found = []
            for dirpath, dirnames, filenames in os.walk(root):
                dirnames[:] = [d for d in dirnames if not d.startswith('.')]
                found += [os.path.join(dirpath, f) for f in filenames]
        else:
            print('roots: not found, ignored: ' + root)
            continue
        for path in found:
            if path.endswith(exts):
                files[path] = modes[kind]
    skips = [root for kind, root in roots if kind == 'skip']
    return {p: m for p, m in files.items() if not any(under(p, s) for s in skips)}


def collect(repo, roots_file=None, exts=TEXT_EXTS):
    """{path: mode} for the repo and the roots. A root inside the repo sets its files' mode, and skip applies to both."""
    files = {norm(path): (path, mode) for path, mode in repo_files(repo, exts).items()}
    if roots_file:
        roots = load_roots(roots_file)
        files.update({norm(path): (path, mode) for path, mode in outside_files(roots, exts).items()})
        skips = [root for kind, root in roots if kind == 'skip']
        files = {key: entry for key, entry in files.items() if not any(under(entry[0], skip) for skip in skips)}
    return dict(files.values())


def read(path):
    with open(path, 'r', encoding='utf-8', errors='surrogateescape', newline='') as fh:
        return fh.read()


def write(path, text):
    with open(path, 'w', encoding='utf-8', errors='surrogateescape', newline='') as fh:
        fh.write(text)


# Each pattern: (prefix)(label)(middle)(target)(suffix). Only the first form has a label.
_INLINE = re.compile(r'(!?\[)([^\]\n]*)(\]\()(<[^>\n]+>|[^)\s]+)(\))')        # [label](target)
_ATTRIBUTE = re.compile(r'((?:src|href)=")()()([^"\n]+)(")')                    # src="target"
# [id]: target "title". Nothing else may follow, or a line of prose such as `[1]: Leal, ...` would count.
_DEFINITION = re.compile(r'''^(\s*\[[^\]\n]+\]:\s*)()()(\S+)((?:\s+(?:"[^"]*"|'[^']*'|\([^)]*\)))?\s*)$''')
_PATTERNS = (_INLINE, _ATTRIBUTE, _DEFINITION)
_SCHEME = re.compile(r'^[A-Za-z][A-Za-z0-9+.\-]*:')


def _bare(target):
    return target[1:-1] if target.startswith('<') and target.endswith('>') else target


def relative_path(target):
    """The decoded path of a relative file link, or None for a URL, an anchor or an absolute path."""
    raw = _bare(target)
    path = raw.partition('#')[0]
    if not path or path.startswith('/') or _SCHEME.match(raw):
        return None
    return urllib.parse.unquote(path).replace('\\', '/')


def with_path(target, path):
    """target with its path replaced: the anchor, the angle brackets and the %20 style are kept."""
    angle = target.startswith('<') and target.endswith('>')
    old, sep, anchor = _bare(target).partition('#')
    if '%' in old or (' ' in path and not angle):
        path = path.replace(' ', '%20')
    out = path + sep + anchor
    return '<' + out + '>' if angle else out


def _lines(text):
    fenced = False
    for number, line in enumerate(text.split('\n'), 1):
        fence = line.lstrip().startswith('```')
        if fence:
            fenced = not fenced
        yield number, line, fenced or fence


def links(text):
    """(line number, target) of every link outside fenced code."""
    for number, line, fenced in _lines(text):
        if fenced:
            continue
        for pattern in _PATTERNS:
            for match in pattern.finditer(line):
                yield number, match.group(4)


def rewrite(text, fn):
    """Rewrite the links outside fenced code.

    fn(label, target) returns (label, target) to replace a link, or None to keep it.
    label is None where the link form has none.
    """
    out = []
    for _, line, fenced in _lines(text):
        if not fenced:
            for pattern in _PATTERNS:
                labeled = pattern is _INLINE

                def replace(match, labeled=labeled):
                    result = fn(match.group(2) if labeled else None, match.group(4))
                    if result is None:
                        return match.group(0)
                    label, target = result
                    return match.group(1) + (label if labeled else '') + match.group(3) + target + match.group(5)

                line = pattern.sub(replace, line)
        out.append(line)
    return '\n'.join(out)
