#!/usr/bin/env python3
# wmget.py <outdir> <short>=<Commons file title> ... : download the MP3 transcode, check the YouTube page still says CC-BY, append to <outdir>/SOURCES.tsv
import functools
import sys, json, re, html, time, os, urllib.request, urllib.parse
print = functools.partial(print, flush=True)
UA = {'User-Agent': 'asset-fetch', 'Accept-Language': 'en'}
import subprocess
def get(url, tries=3):
    for k in range(tries):
        r = subprocess.run(['curl', '-s', '-L', '-f', '-m', '180', '-A', 'asset-fetch', '-H', 'Accept-Language: en', url], capture_output=True)
        if r.returncode == 0 and r.stdout: return r.stdout
        time.sleep(3 + 3 * k)
    raise RuntimeError('curl failed %d' % r.returncode)
out = sys.argv[1]
for arg in sys.argv[2:]:
    short, title = arg.split('=', 1)
    dst = os.path.join(out, short + '.mp3')
    if os.path.exists(dst): print('have', short); continue
    r = json.loads(get('https://commons.wikimedia.org/w/api.php?' + urllib.parse.urlencode({'action': 'query', 'titles': 'File:' + title, 'prop': 'imageinfo|categories', 'iiprop': 'extmetadata|url|size', 'cllimit': 100, 'format': 'json'})))
    p = list(r['query']['pages'].values())[0]
    if 'imageinfo' not in p: print('MISSING', title); continue
    ii = p['imageinfo'][0]; m = ii['extmetadata']
    strip = lambda s: re.sub(r'\s+', ' ', html.unescape(re.sub('<[^>]+>', ' ', s or ''))).strip()
    lic = strip(m.get('LicenseShortName', {}).get('value', '')); artist = strip(m.get('Artist', {}).get('value', ''))
    url = ii['url'].split('?')[0]
    name = url.rsplit('/', 1)[1]
    tr = url.replace('/commons/', '/commons/transcoded/') + '/' + name + '.mp3'
    yt = re.search(r'YouTube[ _-]*?([A-Za-z0-9_ -]{11})\)', title)
    ytid = ''; yttitle = ''; ytcc = ''
    m2 = re.search(r'\(YouTube[- ]?(.{11})\)', title)
    if m2:
        ytid = m2.group(1).replace(' ', '_')
        try:
            h = get('https://www.youtube.com/watch?v=' + ytid, 2).decode('utf8', 'replace')
            t = re.search(r'"title":"((?:[^"\\]|\\.)*)"', h); yttitle = t.group(1) if t else ''
            ch = re.search(r'"ownerChannelName":"([^"]*)"', h)
            ytcc = ('CC-BY stated on YouTube page' if 'Creative Commons Attribution license' in h else 'NO CC statement found on YouTube page') + ' (channel: %s)' % (ch.group(1) if ch else '?')
        except Exception as e: ytcc = 'youtube check failed: %s' % e
    try: data = get(tr)
    except Exception as e: print('FAILED', short, tr, e); continue
    open(dst, 'wb').write(data)
    review = [c['title'] for c in p.get('categories', []) if 'review' in c['title'].lower()]
    line = '\t'.join([short + '.mp3', title, lic, artist, 'https://commons.wikimedia.org/wiki/File:' + urllib.parse.quote(title.replace(' ', '_')), 'https://www.youtube.com/watch?v=' + ytid if ytid else '', yttitle, ytcc, ';'.join(review)])
    open(os.path.join(out, 'SOURCES.tsv'), 'a').write(line + '\n')
    print('%s %.1fMB | %s | %s | YT: %s | %s' % (short, len(data) / 1e6, lic, artist, yttitle, ytcc))
    time.sleep(2)
