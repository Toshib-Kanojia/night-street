#!/usr/bin/env python3
# fsget.py <outdir> <short>=<freesound id> ... : fetch the sound's page (no login), read its licence, download the public HQ MP3 preview, append to SOURCES.tsv
import sys, re, html, os, time, subprocess, functools
print = functools.partial(print, flush=True)
def get(url):
    for k in range(4):
        r = subprocess.run(['curl', '-s', '-L', '-f', '-m', '120', '-A', 'asset-fetch', url], capture_output=True)
        if r.returncode == 0 and r.stdout: return r.stdout
        time.sleep(5 + 5 * k)
    raise RuntimeError('curl failed')
out = sys.argv[1]
for arg in sys.argv[2:]:
    short, sid = arg.split('=')
    dst = os.path.join(out, short + '.mp3')
    if os.path.exists(dst): print('have', short); continue
    try: h = get('https://freesound.org/s/%s/' % sid).decode('utf8', 'replace')
    except Exception as e: print('FAILED page', short, e); continue
    lic = re.search(r'href="(https?://creativecommons\.org/(?:publicdomain|licenses)/[^"]+)"', h)
    lic = lic.group(1) if lic else '?'
    name = 'CC0 1.0' if 'publicdomain/zero' in lic else ('CC BY ' + lic.rstrip('/').split('/')[-1] if '/licenses/by/' in lic else 'REJECT ' + lic)
    title = re.search(r'<meta property="og:audio:title" content="([^"]*)"', h); user = re.search(r'<meta property="og:audio:artist" content="([^"]*)"', h)
    title = html.unescape(title.group(1)) if title else ''; user = html.unescape(user.group(1)) if user else ''
    mp3 = re.search(r'(https://cdn\.freesound\.org/previews/\d+/%s_\d+-hq\.mp3)' % sid, h)
    page = re.search(r'<meta property="og:url" content="([^"]*)"', h)
    if name.startswith('REJECT') or not mp3: print('REJECTED', short, sid, name, bool(mp3)); continue
    try: data = get(mp3.group(1))
    except Exception as e: print('FAILED audio', short, e); continue
    open(dst, 'wb').write(data)
    open(os.path.join(out, 'SOURCES.tsv'), 'a').write('\t'.join([short + '.mp3', title, name, user, page.group(1) if page else 'https://freesound.org/s/%s/' % sid, lic, 'public HQ preview (MP3), no login']) + '\n')
    print('%s %.2fMB | %s | %s | %s' % (short, len(data) / 1e6, name, user, title))
    time.sleep(2.5)
