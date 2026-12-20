"""Build an interactive HTML view of one markdown reference sheet.

    python Scripts/doc_view.py <sheet.md> <out.html> [--mermaid <url or path>]

The markdown stays the source: the page is rebuilt from it and never edited. Each `##` section may hold
mermaid diagrams and tables. A diagram box is tied to the table rows that name it (a class by the code
span in a row's first cell, a flowchart box by a file name its label and a row's link share), so a click
on the box shows the row, its links to source, the box's fields and its neighbours.

Python 3, standard library only. The page loads Mermaid from --mermaid: an ES module (.mjs) or a classic
script, a CDN URL or a local copy.
"""
import argparse
import datetime
import html
import json
import os
import re
import urllib.parse

MERMAID = 'https://cdn.jsdelivr.net/npm/mermaid@12/dist/mermaid.esm.min.mjs'
SOURCE_EXTS = ('.h', '.c')


def rel_href(target, md_dir, out_dir):
    """A link written relative to the sheet, re-based on the page's folder."""
    if re.match(r'[a-z][a-z0-9+.-]*:', target, re.I) or target.startswith('#'):
        return target, None
    path, _, frag = target.partition('#')
    absolute = os.path.normpath(os.path.join(md_dir, urllib.parse.unquote(path)))
    try:
        rel = os.path.relpath(absolute, out_dir).replace(os.sep, '/')
    except ValueError:  # another drive
        rel = 'file:///' + absolute.replace(os.sep, '/')
    return urllib.parse.quote(rel, safe='/:.') + ('#' + frag if frag else ''), absolute


class Inline:
    """Inline markdown to HTML: code spans, links, bold."""

    def __init__(self, md_dir, out_dir):
        self.md_dir, self.out_dir = md_dir, out_dir

    def render(self, text, links=None, codes=None):
        out, pos = [], 0
        for m in re.finditer(r'`([^`]+)`|\[([^\]]+)\]\(([^)\s]+)\)|\*\*([^*]+)\*\*', text):
            out.append(html.escape(text[pos:m.start()]))
            pos = m.end()
            if m.group(1) is not None:
                out.append('<code>%s</code>' % html.escape(m.group(1)))
                if codes is not None:
                    codes.append(m.group(1))
            elif m.group(2) is not None:
                href, absolute = rel_href(m.group(3), self.md_dir, self.out_dir)
                out.append('<a href="%s">%s</a>' % (html.escape(href), self.render(m.group(2))))
                if links is not None:
                    links.append({'text': m.group(2), 'href': href, 'abs': absolute})
            else:
                out.append('<strong>%s</strong>' % self.render(m.group(4)))
        out.append(html.escape(text[pos:]))
        return ''.join(out)


def split_row(line):
    return [c.strip() for c in line.strip().strip('|').split('|')]


def parse_sheet(text, inline):
    """The sheet as a title, a lead and `##` sections of blocks, in order."""
    lines = text.split('\n')
    if lines and lines[0].strip() == '---' and '---' in (l.strip() for l in lines[1:]):
        lines = lines[[l.strip() for l in lines[1:]].index('---') + 2:]   # skip the front matter
    title, lead, sections, cur = '', [], [], None
    i = 0
    while i < len(lines):
        line = lines[i]
        if line.startswith('# ') and not title:
            title = line[2:].strip()
        elif line.startswith('## '):
            cur = {'title': line[3:].strip(), 'blocks': []}
            sections.append(cur)
        elif re.match(r'`{3,}mermaid', line.strip()):
            fence = re.match(r'`{3,}', line.strip()).group(0)
            j = i + 1
            while j < len(lines) and not lines[j].strip().startswith(fence):
                j += 1
            (cur['blocks'] if cur else lead).append({'kind': 'mermaid', 'src': '\n'.join(lines[i + 1:j])})
            i = j
        elif line.lstrip().startswith('|') and i + 1 < len(lines) and re.match(r'\s*\|[\s:|-]+\|\s*$', lines[i + 1]):
            head = split_row(line)
            rows, j = [], i + 2
            while j < len(lines) and lines[j].lstrip().startswith('|'):
                links, codes = [], []
                raw = split_row(lines[j])
                cells = [inline.render(c, links, codes if k == 0 else None) for k, c in enumerate(raw)]
                rows.append({'cells': cells, 'links': links, 'codes': codes})
                j += 1
            (cur['blocks'] if cur else lead).append({'kind': 'table', 'head': [inline.render(h) for h in head], 'rows': rows})
            i = j - 1
        elif re.match(r'\s*[-*] ', line):
            items, j = [], i
            while j < len(lines) and re.match(r'\s*[-*] ', lines[j]):
                items.append(inline.render(re.sub(r'^\s*[-*] ', '', lines[j])))
                j += 1
            (cur['blocks'] if cur else lead).append({'kind': 'list', 'items': items})
            i = j - 1
        elif line.strip():
            (cur['blocks'] if cur else lead).append({'kind': 'para', 'html': inline.render(line.strip())})
        i += 1
    return title, lead, sections


def parse_diagram(src):
    """Boxes and arrows of a class diagram or a flowchart; any other kind is drawn without them."""
    kind = (src.strip().split() or [''])[0]
    nodes, edges, group, body = {}, [], None, None
    for line in src.split('\n'):
        s = line.strip()
        if kind == 'classDiagram':
            if body is not None:
                if s == '}':
                    body = None
                elif s:
                    nodes[body]['fields'].append(s)
                continue
            m = re.match(r'class (\w+)\s*\{?$', s)
            if m:
                nodes.setdefault(m.group(1), {'label': m.group(1), 'fields': [], 'group': None})
                body = m.group(1) if s.endswith('{') else None
                continue
            m = re.match(r'(\w+)\s+(\S*(?:--|\.\.)\S*)\s+(\w+)\s*(?::\s*(.*))?$', s)
            if m:
                for n in (m.group(1), m.group(3)):
                    nodes.setdefault(n, {'label': n, 'fields': [], 'group': None})
                edges.append({'from': m.group(1), 'to': m.group(3), 'label': m.group(4) or '',
                              'rel': 'holds' if '*' in m.group(2) else 'points to'})
        elif kind in ('flowchart', 'graph'):
            m = re.match(r'subgraph (\w+)(?:\["(.*)"\])?', s)
            if m:
                group = m.group(2) or m.group(1)
                continue
            if s == 'end':
                group = None
                continue
            m = re.match(r'(\w+)\["(.*)"\]$', s)
            if m:
                nodes[m.group(1)] = {'label': m.group(2), 'fields': [], 'group': group}
                continue
            m = re.match(r'(\w+)\s*(?:-->|---|==>|-\.\s*(.*?)\s*\.->)\s*(?:\|(.*?)\|\s*)?(\w+)$', s)
            if m:
                edges.append({'from': m.group(1), 'to': m.group(4), 'label': m.group(2) or m.group(3) or '', 'rel': 'to'})
    return {'kind': kind, 'nodes': nodes, 'edges': edges}


def label_files(label):
    """File names a flowchart label carries: `A.h, .c` is A.h and A.c; a path counts by its last part."""
    names, prev = [], None
    for token in re.split(r'<br\s*/?>|[,\s]+', label):
        if re.fullmatch(r'\.\w+', token) and prev:
            token = os.path.splitext(prev)[0] + token
        if re.fullmatch(r'[\w./-]+\.\w+', token):
            prev = token
            names.append(token.rsplit('/', 1)[-1])
    return names


def declared_line(path, name):
    """The line that closes the typedef of `name`, or defines it as an object."""
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            for number, line in enumerate(f, 1):
                if re.match(r'\s*\}?\s*%s\s*;' % re.escape(name), line) or re.search(r'\b%s\s*=' % re.escape(name), line):
                    return number
    except OSError:
        pass
    return None


def tie(diagram, tables):
    """Give each box the table rows that name it."""
    for node_id, node in diagram['nodes'].items():
        files = label_files(node['label'])
        node['rows'] = []
        for table in tables:
            for row in table['rows']:
                by_code = node_id in row['codes']
                by_file = any(link['text'] in files for link in row['links'][:1])
                if not (by_code or by_file):
                    continue
                links = []
                for link in row['links']:
                    if link['abs'] and link['abs'].endswith(SOURCE_EXTS):
                        links.append({'text': link['text'], 'href': link['href'],
                                      'line': declared_line(link['abs'], node_id) if by_code else None})
                node['rows'].append({'head': table['head'], 'cells': row['cells'], 'links': links})
                row.setdefault('nodes', []).append(node_id)


def build(md_path, out_path, mermaid):
    md_dir, out_dir = os.path.dirname(os.path.abspath(md_path)), os.path.dirname(os.path.abspath(out_path))
    with open(md_path, encoding='utf-8') as f:
        text = f.read()
    inline = Inline(md_dir, out_dir)
    title, lead, sections = parse_sheet(text, inline)
    diagrams, body = [], []
    for section in sections:
        tables = [b for b in section['blocks'] if b['kind'] == 'table']
        body.append('<section><h2>%s</h2>' % html.escape(section['title']))
        for block in section['blocks']:
            if block['kind'] == 'mermaid':
                model = parse_diagram(block['src'])
                tie(model, tables)
                model['src'] = block['src']
                block['index'] = len(diagrams)
                diagrams.append(model)
        for block in section['blocks']:
            if block['kind'] == 'mermaid':
                body.append(
                    '<div class="view" data-diagram="%d"><div class="stage"><div class="tools">'
                    '<button type="button" data-act="fit">Fit</button><span class="hint">scroll to zoom, drag to move, click a box</span></div>'
                    '<div class="canvas"></div></div><aside class="panel"><p class="empty">Click a box to see what it holds, '
                    'where it is declared and what it connects to.</p></aside></div>' % block['index'])
            elif block['kind'] == 'table':
                rows = ''.join('<tr data-nodes="%s">%s</tr>' % (html.escape(' '.join(r.get('nodes', []))),
                               ''.join('<td>%s</td>' % c for c in r['cells'])) for r in block['rows'])
                body.append('<div class="tablewrap"><table><thead><tr>%s</tr></thead><tbody>%s</tbody></table></div>'
                            % (''.join('<th>%s</th>' % h for h in block['head']), rows))
            elif block['kind'] == 'list':
                body.append('<ul>%s</ul>' % ''.join('<li>%s</li>' % item for item in block['items']))
            else:
                body.append('<p>%s</p>' % block['html'])
        body.append('</section>')
    lead_html = ''.join('<p class="lead">%s</p>' % b['html'] for b in lead if b['kind'] == 'para')
    source_href, _ = rel_href(os.path.basename(md_path), md_dir, out_dir)
    page = PAGE
    for key, value in {
        '{{title}}': html.escape(title),
        '{{lead}}': lead_html,
        '{{body}}': '\n'.join(body),
        '{{source}}': '<a href="%s">%s</a>' % (html.escape(source_href), html.escape(os.path.basename(md_path))),
        '{{built}}': datetime.date.today().isoformat(),
        '{{tool}}': html.escape(os.path.basename(__file__)),
        '{{mermaid}}': json.dumps(mermaid),
        '{{model}}': json.dumps(diagrams, ensure_ascii=False).replace('</', '<\\/'),
    }.items():
        page = page.replace(key, value)
    with open(out_path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(page)
    return diagrams


PAGE = r'''<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{{title}}</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@500;600&family=Inter:wght@400;500;600&family=JetBrains+Mono:wght@400;500&display=swap" rel="stylesheet">
<style>
:root{color-scheme:light dark;--bg:light-dark(#ffffff,#07130d);--ink:light-dark(#0b0b10,#e8f2ec);--mute:light-dark(#5b5f66,#9fb3a8);--mist:light-dark(#eafaf2,#0e2419);--line:light-dark(#d5ddd8,#24382d);--acc:light-dark(#00a862,#2fd38a);--band:light-dark(#00a862,#0b5c38);--card:light-dark(#ffffff,#0a1a12)}
*{box-sizing:border-box;min-width:0}
html,body{margin:0}
body{background:var(--bg);color:var(--ink);font:15px/1.55 Inter,system-ui,sans-serif}
h1,h2,h3{font-family:"Space Grotesk",Inter,sans-serif;font-weight:600;line-height:1.1;margin:0}
h1{font-size:clamp(28px,4vw,44px)}
h2{font-size:clamp(22px,2.6vw,28px);margin-bottom:14px}
h3{font-size:18px;margin-bottom:2px;overflow-wrap:anywhere}
a{color:var(--acc)}
code{font:13px/1.4 "JetBrains Mono",ui-monospace,Consolas,monospace;background:var(--mist);padding:1px 5px;border-radius:4px}
header{background:var(--band);color:#fff;padding:clamp(24px,4vw,44px) max(4vw,16px)}
header a{color:#fff}
header code{background:rgb(255 255 255/.16)}
.lead{font-size:17px;max-width:78ch;margin:12px 0 0}
.meta{font-size:13px;margin:14px 0 0;opacity:.9}
main{padding:clamp(20px,3vw,36px) max(4vw,16px);display:grid;gap:clamp(32px,5vw,56px)}
section{max-width:1500px;width:100%;margin:0 auto}
.view{display:grid;grid-template-columns:minmax(0,1fr) minmax(260px,340px);gap:16px;align-items:start;margin-bottom:18px}
@media (max-width:900px){.view{grid-template-columns:1fr}}
.stage{border:1px solid var(--line);border-radius:12px;overflow:hidden;background:var(--card)}
.tools{display:flex;gap:10px;align-items:center;padding:8px 10px;border-bottom:1px solid var(--line);font-size:13px;color:var(--mute)}
button{font:inherit;color:inherit;background:var(--mist);border:1px solid var(--line);border-radius:6px;padding:3px 12px;cursor:pointer}
.canvas{height:min(70vh,640px);overflow:hidden;cursor:grab;position:relative;touch-action:none}
.canvas.moving{cursor:grabbing}
.canvas svg{position:absolute;left:0;top:0;transform-origin:0 0;max-width:none!important}
.canvas .dv-node{cursor:pointer}
.canvas.focus .dv-node{opacity:.22;transition:opacity .12s}
.canvas.focus .dv-node.dv-near,.canvas.focus .dv-node.dv-sel{opacity:1}
.canvas .dv-sel rect,.canvas .dv-sel path,.canvas .dv-sel polygon{stroke:var(--acc)!important;stroke-width:3px!important}
.panel{border:1px solid var(--line);border-radius:12px;padding:16px;background:var(--card);position:sticky;top:12px;max-height:calc(100vh - 24px);overflow:auto}
.panel .empty{color:var(--mute);margin:0}
.panel .kind{color:var(--mute);font-size:13px;margin:0 0 10px}
.panel dl{margin:0;display:grid;gap:10px}
.panel dt{font-size:12px;letter-spacing:.04em;text-transform:uppercase;color:var(--mute)}
.panel dd{margin:2px 0 0}
.panel ul{margin:2px 0 0;padding-left:18px}
.panel li{margin:1px 0}
.panel .jump{background:none;border:0;padding:0;color:var(--acc);text-decoration:underline;cursor:pointer;font:inherit}
.panel .via{color:var(--mute)}
.tablewrap{overflow-x:auto;margin:0 0 14px}
table{border-collapse:collapse;width:100%}
th,td{text-align:left;padding:7px 12px;border-bottom:1px solid var(--line);vertical-align:top}
th{font-size:12px;letter-spacing:.04em;text-transform:uppercase;color:var(--mute);font-weight:600}
tbody tr[data-nodes]:not([data-nodes=""]){cursor:pointer}
tbody tr:hover,tbody tr.on{background:var(--mist)}
main ul{margin:0;padding-left:20px;max-width:90ch}
footer{padding:0 max(4vw,16px) 28px;color:var(--mute);font-size:13px}
</style>
</head>
<body>
<header>
<h1>{{title}}</h1>
{{lead}}
<p class="meta">A view of {{source}}, built {{built}}. The markdown is the source: edit it and rebuild with <code>{{tool}}</code>, not this page.</p>
</header>
<main>
{{body}}
</main>
<footer id="status">Drawing the diagrams.</footer>
<script id="model" type="application/json">{{model}}</script>
<script type="module">
const MERMAID = {{mermaid}};
const model = JSON.parse(document.getElementById('model').textContent);
const status = document.getElementById('status');

async function loadMermaid() {
  if (/\.mjs(\?|$)/.test(MERMAID)) return (await import(MERMAID)).default;
  await new Promise((done, fail) => {
    const tag = document.createElement('script');
    tag.src = MERMAID; tag.onload = done; tag.onerror = () => fail(new Error('could not load ' + MERMAID));
    document.head.append(tag);
  });
  return window.mermaid;
}

const esc = s => s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
function findBox(svg, id) {
  const boxes = [...svg.querySelectorAll('g.node, g.classGroup')];
  const exact = new RegExp('^(classId|flowchart)-' + esc(id) + '-\\d+$');
  const loose = new RegExp('(^|[-_])' + esc(id) + '([-_]\\d+)?$');
  return boxes.find(b => exact.test(b.id) || b.dataset.id === id) || boxes.find(b => loose.test(b.id));
}

// A relative link as a vscode:// link, when the page was opened from disk.
function editorLink(href, line) {
  const url = new URL(href, document.baseURI);
  if (url.protocol !== 'file:') return null;
  const path = decodeURIComponent(url.pathname).replace(/^\/([A-Za-z]:)/, '$1');
  return 'vscode://file/' + encodeURI(path) + (line ? ':' + line : '');
}

function setUp(view, diagram, svgText) {
  const canvas = view.querySelector('.canvas'), panel = view.querySelector('.panel');
  canvas.innerHTML = svgText;
  const svg = canvas.querySelector('svg');
  const box = svg.viewBox.baseVal;
  svg.removeAttribute('style');
  svg.setAttribute('width', box.width); svg.setAttribute('height', box.height);

  let scale = 1, x = 0, y = 0;
  const apply = () => { svg.style.transform = `translate(${x}px,${y}px) scale(${scale})`; };
  const fit = () => {
    scale = Math.min(canvas.clientWidth / box.width, canvas.clientHeight / box.height, 1.4);
    x = (canvas.clientWidth - box.width * scale) / 2; y = (canvas.clientHeight - box.height * scale) / 2; apply();
  };
  fit();
  view.querySelector('[data-act=fit]').addEventListener('click', fit);
  canvas.addEventListener('wheel', e => {
    e.preventDefault();
    const r = canvas.getBoundingClientRect(), px = e.clientX - r.left, py = e.clientY - r.top;
    const next = Math.min(4, Math.max(0.15, scale * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
    x = px - (px - x) * next / scale; y = py - (py - y) * next / scale; scale = next; apply();
  }, {passive: false});
  let drag = null, moved = false;
  canvas.addEventListener('pointerdown', e => { drag = {x: e.clientX - x, y: e.clientY - y, sx: e.clientX, sy: e.clientY}; moved = false; });
  window.addEventListener('pointermove', e => {
    if (!drag) return;
    if (Math.abs(e.clientX - drag.sx) + Math.abs(e.clientY - drag.sy) > 4) { moved = true; canvas.classList.add('moving'); }
    if (moved) { x = e.clientX - drag.x; y = e.clientY - drag.y; apply(); }
  });
  window.addEventListener('pointerup', () => { drag = null; canvas.classList.remove('moving'); });

  const els = {};
  for (const id of Object.keys(diagram.nodes)) {
    const el = findBox(svg, id);
    if (el) { els[id] = el; el.classList.add('dv-node'); }
  }
  const near = id => new Set(diagram.edges.flatMap(e => e.from === id ? [e.to] : e.to === id ? [e.from] : []));
  const mark = (id, cls) => {
    const around = id ? near(id) : new Set();
    canvas.classList.toggle('focus', !!id);
    for (const [n, el] of Object.entries(els)) {
      el.classList.toggle('dv-near', around.has(n));
      el.classList.toggle(cls, n === id);
    }
  };
  const rows = [...view.parentElement.querySelectorAll('tbody tr')];
  let selected = null;

  function show(id) {
    selected = id;
    history.replaceState(null, '', '#' + encodeURIComponent(id));
    mark(id, 'dv-sel');
    rows.forEach(r => r.classList.toggle('on', r.dataset.nodes.split(' ').includes(id)));
    const node = diagram.nodes[id];
    const part = (name, inner) => inner ? `<div><dt>${name}</dt><dd>${inner}</dd></div>` : '';
    const text = node.label.replace(/<br\s*\/?>/g, ', ');
    let out = `<h3>${diagram.kind === 'classDiagram' ? id : text}</h3>`;
    out += `<p class="kind">${node.group ? node.group + ' layer' : diagram.kind === 'classDiagram' ? 'type' : 'box'}</p><dl>`;
    for (const row of node.rows) {
      const links = row.links.map(l => {
        const editor = editorLink(l.href, l.line);
        return `<li><a href="${l.href}">${l.text}</a>${l.line ? ' line ' + l.line : ''}` +
               (editor ? ` · <a href="${editor}">open in VS Code</a>` : '') + '</li>';
      }).join('');
      out += part('Source', links && `<ul>${links}</ul>`);
      out += part(row.head[row.head.length - 1], row.cells[row.cells.length - 1]);
    }
    out += part('Members', node.fields.length ? `<ul>${node.fields.map(f => `<li><code>${f}</code></li>`).join('')}</ul>` : '');
    const jump = (n, via, rel) => `<li>${rel} <button class="jump" data-jump="${n}">${diagram.kind === 'classDiagram' ? n : diagram.nodes[n].label.split(/<br/)[0]}</button>` +
                                  (via ? ` <span class="via">${via}</span>` : '') + '</li>';
    const outs = diagram.edges.filter(e => e.from === id).map(e => jump(e.to, e.label, e.rel)).join('');
    const ins = diagram.edges.filter(e => e.to === id).map(e => jump(e.from, e.label, 'from')).join('');
    out += part('Reaches', outs && `<ul>${outs}</ul>`) + part('Reached from', ins && `<ul>${ins}</ul>`) + '</dl>';
    panel.innerHTML = out;
    panel.querySelectorAll('[data-jump]').forEach(b => b.addEventListener('click', () => show(b.dataset.jump)));
  }

  for (const [id, el] of Object.entries(els)) {
    el.addEventListener('click', () => { if (!moved) show(id); });
    el.addEventListener('mouseenter', () => { if (!selected) mark(id, 'dv-near'); });
    el.addEventListener('mouseleave', () => { if (!selected) mark(null, 'dv-near'); });
  }
  rows.forEach(r => r.addEventListener('click', e => {
    const id = r.dataset.nodes.split(' ').find(n => els[n]);
    if (id && !e.target.closest('a')) show(id);
  }));
  return {show, has: id => id in els, bound: Object.keys(els).length, total: Object.keys(diagram.nodes).length,
          tied: Object.values(diagram.nodes).filter(n => n.rows.length).length};
}

try {
  const mermaid = await loadMermaid();
  const dark = matchMedia('(prefers-color-scheme: dark)').matches;
  mermaid.initialize({startOnLoad: false, theme: dark ? 'dark' : 'neutral'});
  const notes = [], views = [];
  const want = decodeURIComponent(location.hash.slice(1));
  for (const view of document.querySelectorAll('.view')) {
    const index = +view.dataset.diagram, diagram = model[index];
    const {svg} = await mermaid.render('dv' + index, diagram.src);
    const r = setUp(view, diagram, svg);
    views.push(r);
    notes.push(`${diagram.kind}: ${r.bound} of ${r.total} boxes clickable, ${r.tied} tied to a table row`);
  }
  views.find(v => v.has(want))?.show(want);  // a link can name a box: page.html#EmfObserver_T
  status.textContent = notes.join(' · ');
  status.dataset.ok = '1';
} catch (error) {
  status.textContent = 'The diagrams could not be drawn: ' + error.message;
}
</script>
</body>
</html>
'''


def main():
    parser = argparse.ArgumentParser(description='Build an interactive HTML view of a markdown reference sheet.')
    parser.add_argument('sheet')
    parser.add_argument('out')
    parser.add_argument('--mermaid', default=MERMAID, help='Mermaid as an ES module (.mjs) or a classic script: a URL or a path')
    args = parser.parse_args()
    for d in build(args.sheet, args.out, args.mermaid):
        tied = sum(1 for n in d['nodes'].values() if n['rows'])
        print('%s: %d boxes, %d arrows, %d boxes tied to a row' % (d['kind'], len(d['nodes']), len(d['edges']), tied))


if __name__ == '__main__':
    main()
