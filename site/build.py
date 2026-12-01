#!/usr/bin/env python3
"""Build the static site into _site/.   python3 site/build.py [--out _site]

Three sections. Learn: chapters (docs/NN-*.md), projects (projects/pNN_*/README.md) and practical-task stages
(tasks/sNN_*/README.md) in the order a learner does them, plus a one-page status index of the stages (tasks/index.html) built
from curriculum/spec.md and tasks/sNN_*/results/<id>.json. Deep dives: modules/mNN_*/README.md with site/data/roadmap.json.
Reference: topics, frames, parameters, commands and troubleshooting (docs/12). Whatever markdown exists at build time is
rendered; numbers are read from result files, so the site cannot disagree with the repository. URLs of removed pages get a
small redirect page."""
import argparse, functools, html, json, os, pathlib, re, shutil, subprocess, urllib.parse
import markdown
import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]; SITE = ROOT / 'site'; OUT = ROOT / '_site'
REPO = 'https://github.com/Armanasq/go2-nav-sim'; BLOB = REPO + '/blob/main/'; TREE = REPO + '/tree/main/'
CUR = ' aria-current="page"'
NAV = [('Learn', 'tutorial/00-overview.html'), ('Deep dives', 'modules/index.html'), ('Reference', 'reference.html')]
# The learner's order from docs/00-overview.md ("Plan your route"), with each task stage placed after the chapter that teaches
# its tools. Keys: docs/NN chapter, pNN project, sNN stage. Missing items are skipped. Chapter 11 (recording and the dashboard
# video) is optional, so it sits with the other material beyond the core path instead of between chapters 9 and 10.
PATH = [('Start', ['docs/00', 'docs/01', 'docs/02', 'docs/03', 'docs/04', 'p01']),
        ('The robot', ['docs/05', 'docs/06', 's01', 's02', 's03', 'docs/07', 's04', 's05']),
        ('Move it', ['p02', 'p03', 'p04', 's08']),
        ('Sense and avoid', ['docs/08', 's06', 'p05', 'p06']),
        ('Estimate and map', ['docs/09', 's07', 'docs/10', 'p07', 's09']),
        ('Navigate', ['p08', 'p09', 'p10', 's10', 'p11', 'p12', 'p13', 's11']),
        ('Skills', ['docs/14', 's12', 's13', 'docs/15', 's14', 'docs/16', 's15', 'p15']),
        ('Beyond simulation', ['p14', 'docs/11', 'docs/13'])]
MEDIA = ('.png', '.svg', '.jpg', '.jpeg', '.gif', '.mp4', '.webm')
HERO = ('img/c00-00-go2-render.png', 'The Unitree Go2 model used in this course, three-quarter and side view')
# One status vocabulary for the whole site. Tasks are verified, failed or spec; a module can also be partial.
STATUS = {'verified': 'its acceptance test ran and passed', 'partial': 'some of its checks pass, the rest are listed with the reason',
          'failed': 'its test ran and did not pass; the page keeps the number and the reason', 'spec': 'specified, not built or not written yet'}
ROUTES = {}          # repo path -> site path, filled before any page is rendered so every page can link to every other

KATEX = ('<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.css">'
         '<script defer src="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/katex.min.js"></script>'
         '<script defer src="https://cdn.jsdelivr.net/npm/katex@0.16.11/dist/contrib/auto-render.min.js" '
         'onload="renderMathInElement(document.querySelector(\'main\'),{delimiters:[{left:\'$$\',right:\'$$\',display:true},'
         '{left:\'$\',right:\'$\',display:false}],throwOnError:false})"></script>')
THREE = ('<script type="importmap">{"imports": {"three": "https://cdn.jsdelivr.net/npm/three@0.160.0/build/three.module.js", '
         '"three/addons/": "https://cdn.jsdelivr.net/npm/three@0.160.0/examples/jsm/"}}</script>')
esc = html.escape


# --- page shell ------------------------------------------------------------------------------------------------------------
def url(target, frm):
    """Relative URL from site page `frm` to site path `target` (which may carry a #fragment)."""
    path, _, frag = target.partition('#')
    return os.path.relpath(path, os.path.dirname(frm) or '.') + ('#' + frag if frag else '')


@functools.lru_cache(maxsize=None)
def media_size(f):
    """Pixel size of an image (Pillow) or video (ffprobe), or None. ponytail: a layout hint only; without Pillow or ffprobe the
    page still works, it just shifts while lazy media load."""
    try:
        if f.endswith(('.mp4', '.webm')):
            out = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'stream=width,height',
                                  '-of', 'csv=p=0', f], capture_output=True, text=True, timeout=20).stdout
            w, h = out.strip().split(',')[:2]
            return int(w), int(h)
        from PIL import Image
        with Image.open(f) as im:
            return im.size
    except Exception:          # no Pillow, no ffprobe, an SVG or a file being written: leave the tag as it is
        return None


def size_media(body, rel):
    """Give every <img> and <video> its pixel size, so the page does not shift as lazy media load, and load only a video's
    metadata until it is played."""
    def fix(m):
        tag, name = m.group(0), m.group(1)
        src = re.search(r'\ssrc="([^"#?]+)"', tag)
        add = ''
        if src and ' width=' not in tag and not re.match(r'[a-z]+:', src.group(1)):
            f = OUT / os.path.normpath(os.path.join(os.path.dirname(rel), urllib.parse.unquote(src.group(1))))
            wh = media_size(str(f)) if f.is_file() else None
            add = f' width="{wh[0]}" height="{wh[1]}"' if wh else ''
        if name == 'video' and 'preload=' not in tag:
            add += ' preload="metadata"'
        return f'<{name}{add}{tag[len(name) + 1:]}'
    return re.sub(r'<(img|video)\b[^>]*>', fix, body)


def write_page(rel, title, body, current='', desc='', head=''):
    root = '../' * rel.count('/')
    body = size_media(body, rel)
    nav = ''.join(f'<a href="{root}{href}"{CUR if name == current else ""}>{name}</a>' for name, href in NAV)
    desc = desc or 'Learn to move, control, map and navigate a simulated Unitree Go2 in ROS 2 Humble.'
    p = OUT / rel; p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(f'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>{esc(title)}</title>
<meta name="description" content="{esc(desc[:160])}">
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500&family=IBM+Plex+Sans:wght@400;500;600&display=swap">
<link rel="stylesheet" href="{root}static/css/site.css">
<link rel="icon" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 16 16'%3E%3Ccircle cx='8' cy='8' r='5' fill='%230a6a9c'/%3E%3C/svg%3E">
{head}
</head>
<body data-root="{root}">
<a class="skip" href="#main">Skip to content</a>
<header class="topbar"><div class="inner">
<a class="brand" href="{root}index.html">go2-nav-sim</a>
<nav aria-label="Main">{nav}</nav>
<button class="theme-toggle" type="button" aria-label="Colour theme: auto">Theme: auto</button>
</div></header>
<main id="main">
{body}
</main>
<footer class="site"><div class="wrap">Simulation only. Source and issues on <a href="{REPO}">GitHub</a>.</div></footer>
<script type="module" src="{root}static/js/site.js"></script>
</body>
</html>
''')


def doc(label, side, article):
    """Sidebar and one text column. The sidebar is a <details>, open beside the text, folded to one line on phones."""
    return (f'<div class="wrap doc"><details class="side" open><summary>{esc(label)}</summary><nav aria-label="Contents">{side}</nav></details>'
            f'<article class="prose">{article}</article></div>')


def redirect(rel, target, keep_hash=True, hashes=None):
    to = url(target, rel)
    js = (f'var m={json.dumps({k: url(v, rel) for k, v in (hashes or {}).items()})},h=location.hash;'
          f'location.replace(m[h]||({str(keep_hash).lower()}&&h?{json.dumps(to.split("#")[0])}+h:{json.dumps(to)}));')
    (OUT / rel).parent.mkdir(parents=True, exist_ok=True)
    (OUT / rel).write_text(f'<!doctype html>\n<html lang="en"><head><meta charset="utf-8"><title>Moved</title>'
                           f'<meta http-equiv="refresh" content="0; url={to}"><link rel="canonical" href="{to}"><script>{js}</script></head>'
                           f'<body><p>This page moved to <a href="{to}">{to}</a>.</p></body></html>\n')


# --- markdown --------------------------------------------------------------------------------------------------------------
def md_convert(text):
    """Markdown to HTML without letting Markdown touch LaTeX: code is set aside first, then $$..$$ and $..$ math, then both are
    restored (code before conversion, math after). Returns (html, has_math, md)."""
    md = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc', 'sane_lists'])
    code, math = [], []
    def keep(store, tag):
        return lambda m: (store.append(m.group(0)), f'{tag}{len(store) - 1}X')[1]
    t = re.sub(r'```.*?```', keep(code, 'CODEPH'), text, flags=re.S)
    t = re.sub(r'`[^`\n]+`', keep(code, 'CODEPH'), t)
    t = re.sub(r'\$\$.+?\$\$', keep(math, 'MATHPH'), t, flags=re.S)
    t = re.sub(r'(?<![\\$\w])\$(?=[^\s${])([^$\n]+?)(?<=[^\s\\])\$(?!\w)', keep(math, 'MATHPH'), t)
    t = re.sub(r'CODEPH(\d+)X', lambda m: code[int(m.group(1))], t)
    h = md.convert(t)
    # LaTeX accepts q_\min (one token); KaTeX wants q_{\min}. ponytail: fixed list of operator names, extend it if KaTeX reports another
    math = [re.sub(r'([_^])\\(min|max|inf|sup|lim|log|exp|det|arg)\b', r'\1{\\\2}', x) for x in math]
    h = re.sub(r'MATHPH(\d+)X', lambda m: esc(math[int(m.group(1))], quote=False), h)
    return h, bool(math), md


def route(rel):
    """Site path for a repository path, or None when the site does not serve it."""
    rel = rel.rstrip('/')
    if rel in ROUTES:
        return ROUTES[rel]
    if rel.startswith('docs/img/'):
        rel = 'img/' + rel[len('docs/img/'):]
    return rel if (OUT / rel).is_file() else None


def fix_links(h, src_dir, out_rel):
    """Rewrite every relative href/src written for GitHub (relative to the markdown file) to the page it becomes on the site;
    anything the site does not serve links to GitHub."""
    def fix(m):
        attr, path, frag = m.group(1), m.group(2), m.group(3) or ''
        if not path or re.match(r'[a-z]+:', path):
            return m.group(0)
        rel = os.path.normpath(os.path.join(src_dir, path)).replace(os.sep, '/')
        if rel.startswith('..'):
            return m.group(0)
        target = route(rel)
        if target is None and attr != 'href' and not (ROOT / rel).exists():
            # an image or video the source names but that is not there: try its folder's figures/ and media/, and say so
            moved = next((f'{src_dir}/{d}/{os.path.basename(rel)}' for d in ('figures', 'media') if route(f'{src_dir}/{d}/{os.path.basename(rel)}')), None)
            print(f'warning: a page in {src_dir} names missing file {rel}' + (f'; using {moved}' if moved else ''))
            target = moved and route(moved)
        if target is None:
            return f'{attr}="{(TREE if (ROOT / rel).is_dir() else BLOB) + rel + frag}"'
        if frag:
            target = target.split('#')[0] + frag
        return f'{attr}="{url(target, out_rel)}"'
    return re.sub(r'\b(href|src|poster)="([^"#]*)(#[^"]*)?"', fix, h)


def toc_list(tokens):
    """Flatten markdown's nested toc tokens into [(level, id, name)]."""
    out = []
    for t in tokens:
        out.append((t['level'], t['id'], t['name'])); out += toc_list(t['children'])
    return out


def render(src, out_rel):
    """One markdown file to an HTML fragment for page `out_rel`: title split off, a trailing "Next: ..." line dropped (the
    layout has prev/next), links rewritten, tables wrapped so they scroll on a phone."""
    text = src.read_text()
    title, body = text.split('\n', 1) if text.startswith('#') else ('', text)
    body = re.sub(r'\n+Next: \[.*?\]\(.*?\)\s*$', '\n', body)
    h, has_math, md = md_convert(body)
    h = fix_links(h, str(src.parent.relative_to(ROOT)), out_rel)
    h = h.replace('<table>', '<div class="table-wrap"><table>').replace('</table>', '</table></div>').replace('<img ', '<img loading="lazy" ')
    return dict(title=title.lstrip('#').strip(), html=h, toc=toc_list(md.toc_tokens), math=has_math)


MEDIA_RE = r'(?:<p>)?<(?:img|video)\b[^>]*>(?:</video>)?(?:</p>)?\n?(?:<p><em>.*?</em></p>\n?)?'


def words(s):
    return {w.lower() for w in re.findall(r'[A-Za-z]{4,}', re.sub(r'<[^>]+>', ' ', s))}


def opening(r, src, project):
    """Chapters open with a Goal / Time / Before you start / You will learn table, projects with Goal, What you will learn and
    Before you start sections. Both become one <dl class="summary"> under the title; a video or figure inside them leads the
    page. On a project with no media before its first section, a copy of its first video (else first figure) leads the page,
    so the reader sees the outcome before the steps. Returns (lead, summary) and removes both from r['html']."""
    h, toc, rows, lead = r['html'], r['toc'], {}, ''
    m = re.search(r'(?:<div class="table-wrap">)?<table>\s*<thead>\s*<tr>\s*<th></th>\s*<th></th>\s*</tr>\s*</thead>\s*<tbody>(.*?)</tbody>\s*'
                  r'</table>(?:</div>)?\n?', h, re.S)
    if m and '<td>Goal</td>' in m.group(1):
        rows = dict(re.findall(r'<tr>\s*<td>(.*?)</td>\s*<td>(.*?)</td>\s*</tr>', m.group(1), re.S))
        intro, h = h[:m.start()], h[m.end():]
        # An intro that is one paragraph and mostly says the Goal row again is dropped. Measured on docs/ and projects/ on
        # 2026-11-28: chapter 4's intro holds 56 % of its Goal's words (31 % of its own); the kept intros hold at most 21 %, or
        # 57 % with only 16 % of their own words (project 11, which adds the mux priorities). ponytail: word overlap, not meaning
        a, b = words(intro), words(rows['Goal'])
        if intro.count('<p>') == 1 and not re.search(r'<(?:img|video)', intro) and b and len(a & b) >= .5 * len(b) and len(a & b) >= .25 * len(a):
            print(f'note: {src}: intro restates the Goal row, dropped from the page')
            intro = ''
        h = intro + h
    else:
        for sid, name in (('goal', 'Goal'), ('what-you-will-learn', 'You will learn'), ('before-you-start', 'Before you start')):
            s = re.search(rf'<h2 id="{sid}">.*?</h2>\n?(.*?)(?=<h2 |\Z)', h, re.S)
            if not s:
                continue
            body, keep = s.group(1), ''
            if sid == 'before-you-start':          # the prerequisites stay in the summary; the setup commands stay on the page
                body, _, rest = body.partition('</p>')
                body += '</p>'
                keep = f'<h2 id="set-up">Set up</h2>\n{rest.strip()}\n' if rest.strip() else ''
            lead += ''.join(x.group(0) for x in re.finditer(MEDIA_RE, body, re.S))
            rows[name] = re.sub(MEDIA_RE, '', body, flags=re.S).strip()
            h = h[:s.start()] + keep + h[s.end():]
            k = next((k for k, t in enumerate(toc) if t[1] == sid), None)
            if k is not None:
                toc[k:k + 1] = [(2, 'set-up', 'Set up')] if keep else []
    if not rows:
        return '', ''
    first_h2 = (h.find('<h2 ') + 1 or len(h) + 1) - 1
    early = re.search(MEDIA_RE, h[:first_h2], re.S)
    if early and project and not lead:     # media between the summary and the first section already shows the outcome: lift it
        lead, h = early.group(0), h[:early.start()] + h[early.end():]
    elif project and not lead:
        res = h.find('<h2 id="results"')
        pick = re.search(r'<video\b[^>]*>(?:</video>)?', h) or re.search(MEDIA_RE, h[res:] if res >= 0 else '', re.S) or re.search(MEDIA_RE, h, re.S)
        if pick:
            at = h.find(pick.group(0))
            tag = re.search(r'<(?:img|video)\b', h[at:]).group(0)
            h = h[:at] + h[at:].replace(tag, f'{tag} id="outcome"', 1)
            lead = f'<figure class="lead">{pick.group(0)}<figcaption>The run is described <a href="#outcome">further down</a>.</figcaption></figure>'
    r['html'] = h
    dl = ''.join(f'<div><dt>{k}</dt><dd>{rows[k]}</dd></div>' for k in ('Goal', 'Time', 'Before you start', 'You will learn') if rows.get(k))
    return lead, f'<dl class="summary">{dl}</dl>'


def copy_assets(d, dst):
    """figures/, media/ and images or videos at the top of a content folder, copied next to its page so relative links work."""
    dst.mkdir(parents=True, exist_ok=True)
    for sub in ('figures', 'media'):
        if (d / sub).is_dir():
            shutil.copytree(d / sub, dst / sub, dirs_exist_ok=True, ignore=shutil.ignore_patterns('*.py', '__pycache__'))
    for f in d.iterdir():
        if f.is_file() and f.suffix.lower() in MEDIA:
            shutil.copy2(f, dst / f.name)


# --- data read at build time -----------------------------------------------------------------------------------------------
def read_json(p):
    try:
        return json.loads(p.read_text())
    except (OSError, ValueError) as e:            # another team may be writing the file right now
        print(f'warning: skipped {p.relative_to(ROOT)}: {e}')
        return None


def stage_dir(n):
    return next((d for d in sorted(ROOT.glob(f'tasks/s{n:02d}_*')) if d.is_dir()), None)


def spec_stages():
    """Stages and task ids from curriculum/spec.md, with each task's status from its result file (none = spec)."""
    stages = []
    for m in re.finditer(r'^## Stage (\d+): (.+?)(?: \(.*\))?\n(.+)$', (ROOT / 'curriculum/spec.md').read_text(), re.M):
        n = int(m.group(1)); d = stage_dir(n); tasks = []
        for t in m.group(3).split(' | '):
            tm = re.match(r'(\d+\.\d+) (.+?)(?: \((.+)\))?$', t.strip())
            if not tm:
                continue
            r = read_json(d / 'results' / f'{tm.group(1)}.json') if d and (d / 'results' / f'{tm.group(1)}.json').exists() else None
            st = (r or {}).get('status') or {True: 'verified', False: 'failed'}.get((r or {}).get('pass'), 'spec')
            tasks.append(dict(id=tm.group(1), name=(r or {}).get('title') or tm.group(2)[0].upper() + tm.group(2)[1:],
                              shows=tm.group(3) or '', status=st, result=r))
        stages.append(dict(n=n, title=m.group(2)[0].upper() + m.group(2)[1:], dir=d, tasks=tasks))
    return stages + skill_stages(len(stages))


def skill_stages(n_last):
    """Stages 12 to 15 and the optional athletic laboratories from curriculum/skills-spec.md. A lettered section with
    '(stage N)' and a task table gives stage N; section E (a list, no ids, no stage) becomes the stage after the last one, its
    tasks numbered E01.. and always spec (none is presented as a validated capability)."""
    src = (ROOT / 'curriculum/skills-spec.md').read_text(); stages = []
    for m in re.finditer(r'^## ([A-Z])\. (.+?)(?: \((stage \d+|optional[^)]*)\))?\n(.*?)(?=^## |\Z)', src, re.M | re.S):
        letter, title, tag, body = m.groups()
        sm = re.match(r'stage (\d+)', tag or '')
        if sm:
            n = int(sm.group(1)); d = stage_dir(n); tasks = []
            for row in re.finditer(r'^\| ([A-Z]{2}\d{2}) \| (.+?) \| (.+?) \|$', body, re.M):
                tid = row.group(1); f = d / 'results' / f'{tid}.json' if d else None
                r = read_json(f) if f and f.exists() else None
                st = (r or {}).get('status') if (r or {}).get('status') in ('verified', 'failed') else 'spec'
                tasks.append(dict(id=tid, name=row.group(2)[0].upper() + row.group(2)[1:], shows=row.group(3), status=st, result=r))
            stages.append(dict(n=n, title=title, dir=d, tasks=tasks))
        elif letter == 'E':
            items = [x.strip() for x in body.split('\n\n')[0].replace('\n', ' ').split('.')[0].split(';')]     # the list ends at the first full stop
            tasks = [dict(id=f'E{i + 1:02d}', name=x[0].upper() + x[1:], shows='optional simulation laboratory', status='spec', result=None)
                     for i, x in enumerate(items) if x]
            stages.append(dict(n=max([s['n'] for s in stages] + [n_last]) + 1, title=f'{title} (optional)', dir=None, tasks=tasks))
    return stages


def runs():
    return [dict(id=p.stem[4:], **json.loads(p.read_text())) for p in sorted((ROOT / 'results').glob('run_*.json'))]


def missions():
    """RESULT lines of scripts/run_mission.sh, stored in site/evidence/missions.json by tools/collect_evidence.py."""
    p = SITE / 'evidence/missions.json'
    return json.loads(p.read_text()) if p.exists() else []


# --- learning path ---------------------------------------------------------------------------------------------------------
def find_item(key, stages):
    if key.startswith('docs/'):
        src = next(iter(sorted(ROOT.glob(f'docs/{key[5:]}-*.md'))), None)
        if not src:
            return None
        title = src.read_text().split('\n', 1)[0].lstrip('# ')
        num, name = title.split('. ', 1) if '. ' in title else ('', title)
        return dict(key=key, src=src, out=f'tutorial/{src.stem}.html', num=f'Ch {num}', kind=f'Chapter {num}', name=name, label=name)
    kind, n = key[0], int(key[1:])
    d = stage_dir(n) if kind == 's' else next((d for d in sorted(ROOT.glob(f'projects/p{n:02d}_*')) if d.is_dir()), None)
    if not d or not (d / 'README.md').exists():
        return None
    first = (d / 'README.md').read_text().split('\n', 1)[0]
    m = re.match(r'#\s+(?:Project|Stage)?\s*\d*[.:]?\s*(.*)', first); name = m.group(1).strip() if m else d.name
    name = name[:1].upper() + name[1:]
    if kind == 's' and not name:
        name = next(s['title'] for s in stages if s['n'] == n)
    return dict(key=key, src=d / 'README.md', dir=d, out=f'{d.parent.name}/{d.name}/index.html', num=f'{"Project" if kind == "p" else "Stage"} {n}',
                kind=f'{"Project" if kind == "p" else "Stage"} {n}' + (' tasks' if kind == 's' else ''), name=name, label=name.split(':')[0])


def learn_path(stages):
    parts = [(part, [it for it in (find_item(k, stages) for k in keys) if it]) for part, keys in PATH]
    listed = {k for _, keys in PATH for k in keys}
    extra = [find_item(f'{d.name[0]}{d.name[1:3]}', stages) for d in sorted(ROOT.glob('projects/p[0-9][0-9]_*')) + sorted(ROOT.glob('tasks/s[0-9][0-9]_*'))
             if f'{d.name[0]}{d.name[1:3]}' not in listed]
    for it in extra:
        if it:
            print(f'warning: {it["src"].relative_to(ROOT)} is not in PATH in site/build.py; it was added to the end of "{parts[-2][0]}". Place it.')
            parts[-2][1].append(it)
    return [(p, items) for p, items in parts if items]


def side_learn(parts, cur, toc):
    out = ''
    for part, items in parts:
        if any(it is cur for it in items):
            lis = ''
            for it in items:
                lis += f'<li><a href="{url(it["out"], cur["out"])}"{CUR if it is cur else ""}><span class="n">{it["num"]}</span><span>{esc(it["label"])}</span></a>'
                lis += (sections(toc, it['key'][0] == 's') if it is cur else '') + '</li>'
            out += f'<li class="open"><p class="part">{part}</p><ol>{lis}</ol></li>'
        else:
            out += f'<li><a class="part" href="{url(items[0]["out"], cur["out"])}">{part}</a></li>'
    return f'<ol class="parts">{out}</ol><p class="side-foot"><a href="{url("tasks/index.html", cur["out"])}">Task status by stage</a></p>'


def sections(toc, tasks=False):
    """The current page's sections for the sidebar: its level-2 headings and, on a stage page, its task headings (level 3,
    "4.01 One footstep"), which is where a stage keeps its tasks."""
    items = ''.join(f'<li><a href="#{i}"{" class=task" if lvl == 3 else ""}>{esc(html.unescape(n))}</a></li>' for lvl, i, n in toc
                    if lvl == 2 or (tasks and lvl == 3 and re.match(r'\d+\.\d+\s', html.unescape(n))))
    return f'<ul class="sections">{items}</ul>' if items else ''


def prevnext(seq, i, frm):
    a = f'<a class="pn" href="{url(seq[i-1]["out"], frm)}"><span>Previous · {seq[i-1]["kind"]}</span>{esc(seq[i-1]["name"])}</a>' if i else '<span></span>'
    b = f'<a class="pn next" href="{url(seq[i+1]["out"], frm)}"><span>Next · {seq[i+1]["kind"]}</span>{esc(seq[i+1]["name"])}</a>' if i + 1 < len(seq) else '<span></span>'
    return f'<nav class="prevnext" aria-label="Previous and next">{a}{b}</nav>'


def insert_section(h, toc, sid, title, inner):
    """Add a site-only section (an instrument or measured results) before the chapter's Exercise, or at the end."""
    block = f'<h2 id="{sid}">{esc(title)}</h2>\n{inner}\n'
    at = h.find('<h2 id="exercise"')
    toc_at = next((k for k, (lvl, i, _) in enumerate(toc) if i == 'exercise'), len(toc))
    toc.insert(toc_at, (2, sid, title))
    return h[:at] + block + h[at:] if at >= 0 else h + block


def embeds():
    """What each chapter gains on the site: the instruments where they teach, and the measured runs where scoring is taught."""
    rs, ms = runs(), missions(); byid = {m['run']: m for m in ms}; rows = ''
    for r in rs:
        m = byid.get(r['id'], {}); ok = m.get('result') == 'SUCCEEDED'
        rows += (f'<tr><td>{r["id"]}</td><td class="{"good" if ok else "bad"}">{esc(m.get("result", "not recorded").lower())}</td>'
                 f'<td class="n">{m.get("sim_time_s", "")}</td><td class="n">{r["path_m"]}</td><td class="n">{r["goal_error_m"]}</td>'
                 f'<td class="n">{r["odom_ate_aligned_cm"]}</td><td class="n">{r["odom_rpe_1m_pct"]}</td><td class="n">{r["amcl_rmse_cm"]}</td></tr>')
    tol = rs[0].get('goal_tolerance_m', 0.25) if rs else 0.25
    table = ('<div class="table-wrap"><table><thead><tr><th>Run</th><th>Nav2</th><th class="n">Time (s)</th><th class="n">Path (m)</th>'
             '<th class="n">To B (m)</th><th class="n">ATE (cm)</th><th class="n">RPE (%)</th><th class="n">AMCL (cm)</th>'
             f'</tr></thead><tbody>{rows}</tbody></table></div>'
             f'<p>{len(rs)} consecutive runs of <code>scripts/run_mission.sh</code> from a fresh start, scored by <code>bag_metrics.py</code> '
             f'(<a href="{BLOB}results">results/run_*.json</a>). Every estimate is paired with ground truth interpolated at its own timestamp. '
             'ATE is the RMSE of odometry position after the best rigid SE(2) alignment; RPE is its translational error over 1 m of path; '
             'AMCL is the RMSE of AMCL position, scored only at AMCL\'s own updates. To B is where the robot stopped, measured from B. '
             f'Nav2 stops once its own estimate is within {tol} m of B, so that distance mostly reflects the tolerance and the AMCL error at that moment.</p>')
    return {
        '00-overview': [('the-stack-node-by-node', 'The stack, node by node',
                        '<p>Select a node for what it does, the topics it publishes and the files that configure it.</p><div class="instrument" data-mount="arch"></div>')],
        '08-robot-and-sensors': [('one-lidar-sweep-in-3d', 'One lidar sweep in 3D',
                                 '<p>Six moments from run w2. Drag to orbit; the RGB and depth images were taken at the same instant as the sweep.</p>'
                                 '<div class="instrument" data-mount="cloud" data-run="w2"></div>')],
        '10-mapping-and-navigation': [('replay-a-recorded-run', 'Replay a recorded run',
                                       '<p>Ground truth, odometry and AMCL from the bags of runs w1 to w3 at 10 Hz. Scrub the timeline or click the error chart.</p>'
                                       '<div class="instrument" data-mount="replay" data-runs="w1,w2,w3" data-initial="w2"></div>')]
                                     + ([('measured-runs', 'Measured runs', table)] if rs else []),
    }


def build_learn(parts):
    seq = [it for _, items in parts for it in items]; part_of = {it['key']: p for p, items in parts for it in items}
    extra = embeds()
    for i, it in enumerate(seq):
        r = it['rendered']; head = KATEX if r['math'] else ''
        for e in (extra.get(it['src'].stem) or []) if it['key'].startswith('docs/') else []:
            r['html'] = insert_section(r['html'], r['toc'], *e)
            head += THREE if 'data-mount="cloud"' in e[2] else ''
        src = it['src'].relative_to(ROOT)
        lead, summary = opening(r, src, it['key'][0] == 'p')
        article = (f'<p class="where">{part_of[it["key"]]} · {it["kind"]}</p><h1>{esc(it["name"])}</h1>{lead}{summary}{r["html"]}'
                   f'{prevnext(seq, i, it["out"])}<p class="source">Source: <a href="{BLOB}{src}">{src}</a></p>')
        write_page(it['out'], f'{it["name"]} · go2-nav-sim', doc(it['label'], side_learn(parts, it, r['toc']), article), 'Learn', it['name'], head)
    return seq


# --- tasks -----------------------------------------------------------------------------------------------------------------
def stage_page(s, item):
    """A stage with a README is a Learn page (status added to each task heading); a stage with results only gets a page of
    its acceptance results; a stage with neither has no page."""
    if item:
        r = item['rendered']
        for t in s['tasks']:
            t['anchor'] = next((i for _, i, n in r['toc'] if re.match(rf'(?:Task\s+)?{re.escape(t["id"])}\b', n)), None)
            if t['anchor']:
                r['html'] = re.sub(rf'(<h\d id="{re.escape(t["anchor"])}">.*?)(</h\d>)',
                                   lambda m: f'{m.group(1)} <span class="st {t["status"]}">{t["status"]}</span>{m.group(2)}', r['html'], count=1)
        # the README's own summary table: its status cell is replaced by the one read from the result file
        st = {t['id']: t['status'] for t in s['tasks']}
        def row(m):
            first = re.match(r'<tr>\s*<td>([^<]*)</td>', m.group(0))
            if not first or first.group(1).strip() not in st:
                return m.group(0)
            k = st[first.group(1).strip()]
            return re.sub(r'<td>(?:verified|failed|spec|partial|validated|planned)</td>', f'<td class="st {k}">{k}</td>', m.group(0), count=1)
        r['html'] = link_paths(re.sub(r'<tr>.*?</tr>', row, r['html'], flags=re.S), s['dir'], item['out'])
        return item['out']
    done = [t for t in s['tasks'] if t['result']]
    if not done:
        return None
    rel = f'tasks/{s["dir"].name}/index.html'; copy_assets(s['dir'], OUT / 'tasks' / s['dir'].name); body = ''
    for t in done:
        t['anchor'] = 'task-' + t['id'].replace('.', '-'); res = t['result']
        raw = res.get('checks') or {}
        raw = raw if isinstance(raw, dict) else {str(i): c for i, c in enumerate(raw)}
        # stage agents write checks either as {"value", "rule", "passed"} or as a bare boolean/number
        norm = {k: c if isinstance(c, dict) else {'value': c, 'passed': c is True} for k, c in raw.items()}
        checks = ''.join(f'<tr><td><code>{esc(k)}</code></td><td class="n">{fmt(c.get("value"))}</td><td>{esc(str(c.get("rule", "")))}</td>'
                         f'<td class="{"good" if c.get("passed") else "bad"}">{"pass" if c.get("passed") else "fail"}</td></tr>' for k, c in norm.items())
        figs = ''.join(f'<img loading="lazy" src="{o}" alt="Result figure of task {t["id"]}, {esc(t["name"])}">' for o in res.get('outputs', [])
                       if o.lower().endswith(MEDIA[:4]) and (s['dir'] / o).is_file())
        body += (f'<h2 id="{t["anchor"]}">{t["id"]} {esc(t["name"])} <span class="st {t["status"]}">{t["status"]}</span></h2>'
                 + (f'<div class="table-wrap"><table><thead><tr><th>Check</th><th class="n">Measured</th><th>Rule</th><th>Result</th></tr></thead><tbody>{checks}</tbody></table></div>' if checks else '')
                 + figs + (f'<p class="source">Run with <code>{esc(res["command"])}</code> in <code>tasks/{s["dir"].name}</code>.</p>' if res.get('command') else ''))
    article = (f'<p class="where">Tasks · Stage {s["n"]}</p><h1>{esc(s["title"])}</h1><p>The write-up of this stage is not published yet. '
               f'These are the acceptance results recorded so far, read from <a href="{TREE}tasks/{s["dir"].name}/results">tasks/{s["dir"].name}/results</a>.</p>{body}')
    write_page(rel, f'Stage {s["n"]}. {s["title"]} · go2-nav-sim', doc(f'Stage {s["n"]}', stage_side(s), article), 'Learn')
    return rel


@functools.lru_cache(maxsize=None)
def tracked():
    """Files git tracks, the ones a GitHub link can reach; None when git is not available."""
    try:
        return frozenset(subprocess.run(['git', 'ls-files'], cwd=ROOT, capture_output=True, text=True, check=True).stdout.splitlines())
    except (OSError, subprocess.CalledProcessError):
        return None


def link_paths(h, d, out_rel):
    """A path a stage page names in code (run.py, figures/1-04_one_joint.png, results/*.json) becomes a link: to the
    copy on the site when there is one, otherwise to the file or folder on GitHub. Paths already inside a link are left alone."""
    def fix(m):
        if m.group(1):
            return m.group(1)
        p = html.unescape(m.group(2))
        if '/' not in p and '.' not in p:          # a bare word, not a file name
            return m.group(0)
        for base in ((d, ROOT) if '/' in p else (d,)):     # run.py is the stage's own; a path with a folder may be the repository's
            try:
                hits = sorted(base.glob(p))
            except (ValueError, NotImplementedError):
                hits = []
            if hits:
                break
        else:
            return m.group(0)
        rel = str((base / p).relative_to(ROOT)) if '*' not in p else str((base / p).parent.relative_to(ROOT))
        t = route(rel) if '*' not in p else None
        if not t and tracked() is not None and not any(f == rel or f.startswith(rel + '/') for f in tracked()):
            return m.group(0)                      # not in git (a log, a fetched asset): GitHub would answer 404
        href = url(t, out_rel) if t else (TREE if '*' in p or (ROOT / rel).is_dir() else BLOB) + rel
        return f'<a href="{href}">{m.group(0)}</a>'
    return re.sub(r'(<a\b[^>]*>.*?</a>)|<code>([\w*-][\w./*-]*[\w*])</code>', fix, h, flags=re.S)


def fmt(v):
    return f'{v:.4g}' if isinstance(v, float) else esc(str(v))


def stage_side(s):
    return '<ol class="parts"><li class="open"><a class="part" href="../index.html">Task status by stage</a><ol>' + ''.join(
        f'<li><a href="#{t["anchor"]}"><span class="n">{t["id"]}</span><span>{esc(t["name"])}</span></a></li>' for t in s['tasks'] if t.get('anchor')) + '</ol></li></ol>'


def build_tasks(stages, items):
    """tasks/index.html: one row per stage with its counts and a link; the tasks themselves are listed, with their status, on
    the stage pages. A stage with no page lists its tasks here."""
    rows, nopage = '', ''
    for s in stages:
        page = stage_page(s, items.get(f's{s["n"]:02d}'))
        n = {k: sum(t['status'] == k for t in s['tasks']) for k in ('verified', 'failed', 'spec')}
        title = f'<a href="{url(page, "tasks/index.html")}">{esc(s["title"])}</a>' if page else esc(s['title'])
        rows += (f'<tr id="stage-{s["n"]}"><td class="id">{s["n"]}</td><td>{title}</td>'
                 + ''.join(f'<td class="n{" st " + k if n[k] else " muted"}">{n[k]}</td>' for k in n) + '</tr>')
        if not page:
            nopage += (f'<h2 id="stage-{s["n"]}-tasks">Stage {s["n"]}. {esc(s["title"])}</h2><p>No page yet. Its tasks:</p><div class="table-wrap">'
                       '<table class="tasks"><thead><tr><th>Id</th><th>Task</th><th>Shows</th><th>Status</th></tr></thead><tbody>'
                       + ''.join(f'<tr><td class="id">{t["id"]}</td><td>{esc(t["name"])}</td><td class="muted">{esc(t["shows"])}</td>'
                                 f'<td class="st {t["status"]}">{t["status"]}</td></tr>' for t in s['tasks']) + '</tbody></table></div>')
    total = {k: sum(t['status'] == k for s in stages for t in s['tasks']) for k in ('verified', 'failed', 'spec')}
    legend = ''.join(f'<li><span class="st {k}">{k}</span>: {STATUS[k]}</li>' for k in total)
    article = (f'<p class="where">Learn</p><h1>Task status by stage</h1><p>Each practical task builds one capability and has an acceptance test. '
               f'Of the {sum(total.values())} tasks in <a href="{BLOB}curriculum/spec.md">the specification</a>, '
               f'{total["verified"]} are verified, {total["failed"]} failed and {total["spec"]} are not built yet. A stage page lists its tasks '
               f'with the measured number and the status read from its result file.</p><ul class="legend-list">{legend}</ul>'
               '<div class="table-wrap"><table class="tasks stages"><thead><tr><th>Stage</th><th>Title</th><th class="n">Verified</th>'
               f'<th class="n">Failed</th><th class="n">Spec</th></tr></thead><tbody>{rows}</tbody></table></div>{nopage}')
    write_page('tasks/index.html', 'Task status · go2-nav-sim', f'<div class="wrap narrow"><article class="prose">{article}</article></div>',
               'Learn', 'Every practical task of the Go2 course, counted by stage and status.')


# --- deep dives ------------------------------------------------------------------------------------------------------------
def module_status():
    """Status per module id from the status table in modules/README.md, which the module authors keep with their checks."""
    p = ROOT / 'modules/README.md'
    rows = re.findall(r'^\| \[(\d+) · [^]]*\]\([^)]*\) \| (\w+) \|', p.read_text(), re.M) if p.exists() else []
    return {k: {'validated': 'verified', 'planned': 'spec'}.get(v, v) for k, v in rows}


def build_deep_dives(mods):
    """modules/index.html: the roadmap's modules in dependency order. A module with a page links to it and shows the status its
    authors give it in modules/README.md; a module without one is spec and names the chapter that covers its topic for now."""
    r = json.loads((SITE / 'data/roadmap.json').read_text()); have = {d.name[1:3]: (d, it) for d, it in sorted(mods, key=lambda x: (x[0] / 'results.json').exists())}; given = module_status()   # two folders per id: the one with results.json is the module, the other its appendix
    entries = r['modules'] + [dict(id=k, title=it['name'], status='', levels=[], prereq=[], here='', next='', refs=[]) for k, (d, it) in have.items()
                              if k not in {m['id'] for m in r['modules']}]
    rows = ''
    for m in entries:
        d, it = have.get(m['id'], (None, None))
        st = (given.get(m['id']) or {'validated': 'verified', 'planned': 'partial'}.get(m['status'], m['status']) or 'partial') if d else 'spec'
        levels = ''.join(f'<li><span class="muted">{k}</span> {esc(v)}</li>' for k, v in zip(('Fundamental', 'Intermediate', 'Advanced'), m['levels']))
        chs = [(int(c[:2]), url(ROUTES[f"docs/{c}.md"], "modules/index.html")) for c in m.get('chapters') or [] if f'docs/{c}.md' in ROUTES]
        pre = ', '.join(f'<a href="#m{p}">{p}</a>' for p in m['prereq']) or 'none'
        if d:
            read = f'<a href="{d.name}/index.html">Read</a>'
        elif chs:
            links = [f'<a href="{u}">{n}</a>' for n, u in chs]
            read = f'See chapter{"s" if len(links) > 1 else ""} ' + ' and '.join([', '.join(links[:-1]), links[-1]] if len(links) > 1 else links)
        else:
            read = '<span class="muted">No page yet</span>'
        dl = ''.join(f'<dt>{k}</dt><dd>{v}</dd>' for k, v in (('Needs', pre), ('In this repo', esc(m['here'])), ('Next', esc(m['next']))) if v)
        refs = ''.join(f'<li>{esc(x)}</li>' for x in m['refs'])
        rows += (f'<li id="m{m["id"]}"><details><summary><span class="n">{m["id"]}</span><span class="t">{esc(m["title"])}</span>'
                 f'<span class="st {st}">{st}</span></summary><div class="body"><ul class="levels">{levels}</ul><dl>{dl}</dl>'
                 f'{"<p class=muted>References</p><ul class=refs>" + refs + "</ul>" if refs else ""}</div></details><p class="read">{read}</p></li>')
    legend = ''.join(f'<li><span class="st {k}">{k}</span>: {STATUS[k]}</li>' for k in ('verified', 'partial', 'spec'))
    article = (f'<h1>Deep dives</h1><p>Each module derives one piece of a legged robot from first principles and checks it with code and '
               f'measurements, on the Go2 in MuJoCo. No chapter depends on them. Modules are listed in dependency order; open a row for '
               f'what it covers and what it needs.</p>'
               f'<ul class="legend-list">{legend}</ul><ol class="modlist">{rows}</ol>')
    write_page('modules/index.html', 'Deep dives · go2-nav-sim', f'<div class="wrap narrow"><article class="prose">{article}</article></div>',
               'Deep dives', 'First-principles modules on the Unitree Go2: maths, anatomy, kinematics, state estimation.')
    side = '<ol class="parts"><li class="open"><a class="part" href="../index.html">All deep dives</a><ol>{}</ol></li></ol>'
    for d, it in mods:
        r_ = it['rendered']
        lis = ''.join(f'<li><a href="../{d2.name}/index.html"{CUR if d2 is d else ""}><span class="n">{d2.name[1:3]}</span><span>{esc(it2["label"])}</span></a>'
                      + (sections(r_['toc']) if d2 is d else '') + '</li>' for d2, it2 in mods)
        article = (f'<p class="where">Deep dive · module {d.name[1:3]}</p><h1>{esc(it["name"])}</h1>{r_["html"]}'
                   f'<p class="source">Source: <a href="{BLOB}modules/{d.name}/README.md">modules/{d.name}/README.md</a></p>')
        write_page(it['out'], f'{it["name"]} · go2-nav-sim', doc(it['label'], side.format(lis), article), 'Deep dives', it['name'], KATEX if r_['math'] else '')


# --- reference -------------------------------------------------------------------------------------------------------------
def table(cols, rows, code_cols=0):
    return ('<div class="table-wrap"><table><thead><tr>' + ''.join(f'<th>{c}</th>' for c in cols) + '</tr></thead><tbody>'
            + ''.join('<tr>' + ''.join(f'<td><code>{esc(str(v))}</code></td>' if i < code_cols else f'<td>{esc(str(v))}</td>' for i, v in enumerate(r)) + '</tr>' for r in rows)
            + '</tbody></table></div>')


def parameter_tables():
    """Parameters read from the files the robot actually uses."""
    cfg = ROOT / 'src/go2_nav_sim/config'; out = []
    lo = (ROOT / 'src/go2_nav_sim/scripts/lidar_odom.py').read_text()
    out.append(('lidar_odom.py', 'src/go2_nav_sim/scripts/lidar_odom.py', ['Parameter', 'Default', 'Note'],
                [(n, d, (c or '').strip(' #')) for n, d, c in re.findall(r"P\('(\w+)', ([^)]+)\)\.value[^\n#]*(#[^\n]*)?", lo)]))
    s = yaml.safe_load((cfg / 'scan.yaml').read_text())['pointcloud_to_laserscan']['ros__parameters']
    out.append(('pointcloud_to_laserscan', 'src/go2_nav_sim/config/scan.yaml', ['Parameter', 'Value'], list(s.items())))
    e = yaml.safe_load((cfg / 'ekf.yaml').read_text())['odom_ekf']['ros__parameters']
    out.append(('EKF (robot_localization)', 'src/go2_nav_sim/config/ekf.yaml', ['Parameter', 'Value'], list(e.items())))
    n = yaml.safe_load((cfg / 'nav2_params.yaml').read_text())
    fp = n['controller_server']['ros__parameters']['FollowPath']; lc = n['local_costmap']['local_costmap']['ros__parameters']
    vs = n['velocity_smoother']['ros__parameters']; am = n['amcl']['ros__parameters']; gb = n['planner_server']['ros__parameters']['GridBased']
    out.append(('Nav2, changes from the Humble defaults', 'src/go2_nav_sim/scripts/make_nav2_params.py', ['Parameter', 'Value'], [
        ('controller', fp['plugin'].split('::')[-1]), ('desired_linear_vel', fp['desired_linear_vel']), ('lookahead_dist', fp['lookahead_dist']),
        ('use_rotate_to_heading', fp['use_rotate_to_heading']), ('robot_radius', lc['robot_radius']),
        ('inflation_radius', lc['inflation_layer']['inflation_radius']), ('cost_scaling_factor', lc['inflation_layer']['cost_scaling_factor']),
        ('planner', gb['plugin']), ('use_astar', gb['use_astar']), ('velocity_smoother max_velocity', vs['max_velocity']),
        ('amcl laser_max_range', am['laser_max_range']), ('amcl max_beams', am['max_beams'])]))
    return ''.join(f'<h3>{esc(t)}</h3><p class="source">From <a href="{BLOB}{src}">{src}</a>.</p>{table(cols, rows, 2)}' for t, src, cols, rows in out)


COMMANDS = [('scripts/setup.sh', 'fetch upstream at the pinned commit, apply the patch, plugin overlay if needed, build'),
            ('source env.sh', 'ROS 2, workspace, Cyclone DDS on loopback, plugin paths, GPU offload, clean PATH'),
            ('scripts/up.sh', 'sim, estimation, then Nav2, with readiness checks; retries the Nav2 bring-up'),
            ('scripts/stop.sh [nav]', 'stop everything (or only Nav2), escalating to SIGKILL'),
            ('scripts/run_mission.sh bags/run1', 'fresh stack, record a bag, drive A to B, stop recording'),
            ('python3 src/go2_nav_sim/scripts/go_to_goal.py [x y yaw]', 'localise AMCL, send a goal, report the result against ground truth'),
            ('python3 src/go2_nav_sim/scripts/bag_metrics.py BAG', 'odometry ATE, drift, AMCL error, goal error'),
            ('python3 src/go2_nav_sim/scripts/render_dashboard.py BAG OUT.mp4 --cards', '1080p dashboard video from a bag'),
            ('python3 src/go2_nav_sim/scripts/export_run.py BAG DIR', 'compact JSON, map and snapshots for this site'),
            ('python3 -m pytest -q src/go2_nav_sim/test', 'unit tests, no ROS needed'),
            ('python3 site/build.py', 'build this site into _site/')]
TF_TREE = '''map                      AMCL (map -> odom)
└── odom                 EKF (odom -> base_footprint), from lidar odometry + gyro
    └── base_footprint   on the ground plane
        └── base_link    CHAMP base_to_footprint: here a constant (0, 0, 0.426), no tilt (real height ~0.217 m)
            ├── trunk, legs          robot_state_publisher
            ├── lidar_link           +0.10 m z
            ├── camera_link          +0.28 m x, +0.03 m z
            │   └── camera_optical   rpy (-pi/2, 0, -pi/2)
            └── chase_cam            video only
slam_map                 slam_toolbox, separate tree; never connected to map
world                    ground truth (/odom_gt), evaluation only'''


def build_reference(trouble):
    a = json.loads((SITE / 'data/architecture.json').read_text())
    topics = [(t['name'], t['type'], t['rate'], t['frame'], n['label']) for n in a['nodes'] for t in n.get('topics', [])]
    tb = trouble['html'] if trouble else ''
    tb = re.sub(r'<(/?)h([2-5])', lambda m: f'<{m.group(1)}h{int(m.group(2)) + 1}', tb)          # its sections sit under one h2 here
    secs = [('topics', 'Topics', table(['Topic', 'Type', 'Rate', 'Frame', 'Published by'], topics, 1)),
            ('frames', 'TF tree', f'<pre><code>{esc(TF_TREE)}</code></pre>'),
            ('parameters', 'Parameters', parameter_tables()),
            ('commands', 'Commands', table(['Command', 'What it does'], COMMANDS, 1))]
    if trouble:
        secs.append(('troubleshooting', 'Troubleshooting', tb + f'<p class="source">Source: <a href="{BLOB}docs/12-troubleshooting.md">docs/12-troubleshooting.md</a></p>'))
    side = '<ol class="parts"><li class="open"><ol>' + ''.join(f'<li><a href="#{i}"><span>{t}</span></a></li>' for i, t, _ in secs) + '</ol></li></ol>'
    article = ('<h1>Reference</h1><p>Look up a topic, a frame, a parameter or a command of the running stack, or find the row for a '
               'failure you see. Each parameter table names the file it comes from.</p>'
               + ''.join(f'<h2 id="{i}">{t}</h2>{h}' for i, t, h in secs))
    write_page('reference.html', 'Reference · go2-nav-sim', doc('Reference', side, article), 'Reference',
               'Topics, frames, parameters, commands and troubleshooting for the go2-nav-sim stack.', KATEX if trouble and trouble['math'] else '')


# --- home ------------------------------------------------------------------------------------------------------------------
def build_home(parts):
    path = ''.join(f'<li><h3><a href="{items[0]["out"]}">{part}</a></h3><ol>'
                   + ''.join(f'<li><a href="{it["out"]}"><span class="k">{it["kind"]}</span>{esc(it["name"])}</a></li>' for it in items)
                   + '</ol></li>' for part, items in parts)
    body = (f'<div class="wrap home"><h1>Learn ROS 2 on a simulated Unitree Go2</h1>'
            f'<p class="lede">From an empty terminal to a robot that walks, stops for obstacles, builds a map and navigates on its own.</p>'
            f'<p><a class="btn" href="{parts[0][1][0]["out"]}">Start with chapter 0</a></p>'
            f'<img class="hero" src="{HERO[0]}" alt="{esc(HERO[1])}">'
            f'<h2>The path</h2><ol class="path">{path}</ol>'
            f'<p class="muted">Every stage of practical tasks with its status: <a href="tasks/index.html">task status by stage</a>.</p></div>')
    write_page('index.html', 'go2-nav-sim · learn ROS 2 on a simulated Unitree Go2', body)


# --- main ------------------------------------------------------------------------------------------------------------------
def main():
    global OUT
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default=str(OUT)); OUT = pathlib.Path(ap.parse_args().out)
    if OUT.exists():
        shutil.rmtree(OUT)
    OUT.mkdir(parents=True)
    for src, dst in ((SITE / 'static', 'static'), (SITE / 'data', 'data'), (ROOT / 'media', 'media'), (ROOT / 'docs/img', 'img'),
                     (ROOT / 'skills/tutorials/media', 'skills/tutorials/media'), (ROOT / 'skills/tutorials/figures', 'skills/tutorials/figures')):
        shutil.copytree(src, OUT / dst, ignore=shutil.ignore_patterns('dev', '*.py', '__pycache__'))

    stages = spec_stages(); parts = learn_path(stages)
    learn = [it for _, items in parts for it in items]
    mods = [(d, dict(src=d / 'README.md', dir=d, out=f'modules/{d.name}/index.html')) for d in sorted(ROOT.glob('modules/m[0-9][0-9]_*')) if (d / 'README.md').exists()]
    trouble_src = next(iter(sorted(ROOT.glob('docs/12-*.md'))), None)
    # routes first, so a page can link to any other page; then copy assets, so links to figures resolve
    for it in learn + [it for _, it in mods]:
        ROUTES[str(it['src'].relative_to(ROOT))] = it['out']
        if 'dir' in it:
            ROUTES[str(it['dir'].relative_to(ROOT))] = it['out']; copy_assets(it['dir'], OUT / pathlib.Path(it['out']).parent)
    for s in stages:
        if s['dir'] and f'tasks/{s["dir"].name}' not in ROUTES and any(t['result'] for t in s['tasks']):
            ROUTES[f'tasks/{s["dir"].name}'] = f'tasks/{s["dir"].name}/index.html'
    ROUTES['modules'] = ROUTES['modules/README.md'] = 'modules/index.html'
    if trouble_src:
        ROUTES[str(trouble_src.relative_to(ROOT))] = 'reference.html#troubleshooting'

    for it in learn + [it for _, it in mods]:
        it['rendered'] = render(it['src'], it['out'])
        if it['src'].parent.parent.name == 'modules':
            title = it['rendered']['title']; it['name'] = re.sub(r'^(?:Module\s+)?\d+\s*[.:·]?\s*', '', title) or it['dir'].name; it['label'] = it['name'].split(':')[0]
    build_tasks(stages, {it['key']: it for it in learn if it['key'][0] == 's'})      # adds task status to stage headings first
    build_learn(parts)
    build_deep_dives(mods)
    build_reference(render(trouble_src, 'reference.html') if trouble_src else None)
    build_home(parts)

    # old URLs: every removed or merged page forwards to where its content went
    redirect('evidence.html', 'tutorial/10-mapping-and-navigation.html#measured-runs', keep_hash=False)
    redirect('explore.html', 'tutorial/08-robot-and-sensors.html#one-lidar-sweep-in-3d', keep_hash=False,
             hashes={'#architecture': 'tutorial/00-overview.html#the-stack-node-by-node'})
    redirect('roadmap.html', 'modules/index.html')
    if trouble_src:
        redirect(f'tutorial/{trouble_src.stem}.html', 'reference.html#troubleshooting')
    (OUT / '.nojekyll').write_text('')
    print(f'built {OUT}: {len(learn)} learn pages in {len(parts)} parts, {len(mods)} deep dives, '
          f'{sum(len(s["tasks"]) for s in stages)} tasks in {len(stages)} stages, 4 redirects')


if __name__ == '__main__':
    main()
