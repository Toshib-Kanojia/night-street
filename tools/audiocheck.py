#!/usr/bin/env python3
"""Numerical check of the game's sound (python3 standard library only).

  NS_AUDIOTEST=script NS_AUDIOWAV=out.wav ./build/nightstreet     # renders out.wav, out.wav.music.wav, out.wav.txt
  python3 tools/audiocheck.py out.wav

Reads the WAV and the list of named stretches beside it and measures what should be true of each: the engines' firing
frequencies, the limiter's stutter, the turbo whistle, the pops on the overrun, tyre squeal pitch and level against slip,
wet-road hiss, wind, knocks, the echo's decay under a roof, the town's sounds, and every radio station. Prints PASS/FAIL.
"""
import array, cmath, math, os, re, sys, wave

SR = 44100
def load(path):
    w = wave.open(path, 'rb'); assert w.getframerate() == SR and w.getsampwidth() == 2
    a = array.array('h'); a.frombytes(w.readframes(w.getnframes())); ch = w.getnchannels()
    if ch == 2: return [x / 32768 for x in a[0::2]], [x / 32768 for x in a[1::2]], a
    m = [x / 32768 for x in a]; return m, m, a

def fft(x):
    n = len(x); j = 0; x = list(x)
    for i in range(1, n):
        bit = n >> 1
        while j & bit: j ^= bit; bit >>= 1
        j ^= bit
        if i < j: x[i], x[j] = x[j], x[i]
    m = 2
    while m <= n:
        wm = cmath.exp(-2j * math.pi / m); h = m // 2
        ws = [1] * h
        for k in range(1, h): ws[k] = ws[k - 1] * wm
        for s in range(0, n, m):
            for k in range(h):
                t = ws[k] * x[s + k + h]; u = x[s + k]; x[s + k] = u + t; x[s + k + h] = u - t
        m <<= 1
    return x

_win = {}
def spectrum(x, n=8192, hops=6):
    """Averaged power spectrum (Hann) of a list of samples; bin width SR / n."""
    if n not in _win: _win[n] = [0.5 - 0.5 * math.cos(2 * math.pi * i / n) for i in range(n)]
    w = _win[n]; acc = [0.0] * (n // 2); cnt = 0
    if len(x) < n: x = x + [0.0] * (n - len(x))
    step = max(1, (len(x) - n) // max(1, hops - 1))
    for s in range(0, len(x) - n + 1, step):
        X = fft([x[s + i] * w[i] for i in range(n)])
        for k in range(n // 2): acc[k] += (X[k].real ** 2 + X[k].imag ** 2)
        cnt += 1
        if cnt >= hops: break
    return [v / cnt for v in acc], SR / n

def band(spec, df, lo, hi): return sum(spec[int(lo / df):int(hi / df) + 1])
def peak_in(spec, df, lo, hi):
    a, b = int(lo / df), int(hi / df); k = max(range(a, b + 1), key=lambda i: spec[i]); return k * df
def centroid(spec, df, lo=40, hi=12000):
    a, b = int(lo / df), int(hi / df); s = sum(spec[a:b]); return sum(spec[k] * k * df for k in range(a, b)) / s if s else 0
def rms(x): return math.sqrt(sum(v * v for v in x) / max(1, len(x)))
def db(v): return 20 * math.log10(max(v, 1e-9))
def env(x, hop=220):   # short-time RMS, 5 ms steps
    return [rms(x[i:i + hop]) for i in range(0, len(x) - hop, hop)]
def goertzel(x, f, rate):
    w = 2 * math.pi * f / rate; c = 2 * math.cos(w); s1 = s2 = 0.0
    for v in x: s0 = v + c * s1 - s2; s2 = s1; s1 = s0
    return math.sqrt(max(0.0, s1 * s1 + s2 * s2 - c * s1 * s2)) * 2 / len(x)
def bandpass(x, lo, hi):   # crude: difference of two one-pole low-passes, twice
    def lp(x, f):
        a = 1 - math.exp(-2 * math.pi * f / SR); y = 0.0; o = []
        for v in x: y += (v - y) * a; o.append(y)
        return o
    h = lp(lp(x, hi), hi); l = lp(lp(h, lo), lo); return [a - b for a, b in zip(h, l)]

results = []
def check(name, ok, detail):
    results.append(ok); print(('PASS ' if ok else 'FAIL ') + name + ': ' + detail)

def main():
    path = sys.argv[1]
    L, R, raw = load(path)
    M = [(a + b) * 0.5 for a, b in zip(L, R)]
    marks = {}
    for line in open(path + '.txt'):
        n, a, b = line.split(); marks[n] = (float(a), float(b))
    def seg(name, a=0.0, b=None, src=None):
        t0, t1 = marks[name]; src = src if src is not None else M
        return src[int((t0 + a) * SR):int((t0 + b) * SR) if b is not None else int(t1 * SR)]

    # ---- the whole file ----
    pk = max(abs(min(raw)), max(raw)); full = sum(1 for v in raw if abs(v) >= 32767)
    check('no clipping', pk < 32767 and full == 0, 'peak %.3f of full scale, %d samples at the rail' % (pk / 32768, full))
    check('not silent', rms(M) > 0.01, 'overall RMS %.1f dB' % db(rms(M)))
    check('no DC offset', abs(sum(M) / len(M)) < 0.003, 'mean %.5f' % (sum(M) / len(M)))

    if 'hold0' not in marks:   # a drive recording: per-stretch levels only
        for n, (a, b) in marks.items():
            x = seg(n); s, df = spectrum(x)
            print('  %-10s %5.1f s  RMS %6.1f dB  peak %.3f  centroid %5.0f Hz  L/R %.2f' % (n, b - a, db(rms(x)), max(abs(v) for v in x), centroid(s, df), rms(seg(n, src=L)) / max(1e-9, rms(seg(n, src=R)))))
        print('%d of %d checks passed' % (sum(results), len(results))); return

    # ---- engines ----
    # the cars the synthesiser offered (written by the test beside the WAV): index, id, idle, redline, firing pulses per turn
    cars = []
    try:
        for line in open(path + '.cars.txt'): f = line.split(); cars.append((int(f[0]), f[1], float(f[2]), float(f[3]), float(f[4])))
    except OSError: cars = [(0, 'rotary', 900, 9000, 2), (1, 'six', 950, 8000, 3), (2, 'bigsix', 780, 7000, 3), (3, 'four', 900, 7600, 2)]
    # the bank's own listing: each loop's engine speed and what the tool measured at its seam
    loops = {}; seams = []; bank = None
    for cand in (os.path.join(os.path.dirname(os.path.abspath(sys.argv[0])), '..', 'assets', 'audio', 'cars.txt'),):
        if os.path.exists(cand): bank = cand
    if bank:
        cur = None
        for line in open(bank):
            m = re.match(r'engine (\d+) (\S+)', line)
            if m: cur = m.group(2); loops[cur] = {'on': [], 'off': []}; continue
            m = re.match(r'\s+(on|off)\s+(\d+) rev/min.*match (-?[\d.]+), step ([\d.]+) x.*flux ([\d.]+)', line)
            if m and cur: loops[cur][m.group(1)].append(float(m.group(2))); seams.append((cur + ' ' + m.group(1) + ' ' + m.group(2), float(m.group(3)), float(m.group(4)), float(m.group(5))))
            m = re.match(r'loop (\S+).*match (-?[\d.]+), step ([\d.]+), flux ([\d.]+)', line)
            if m: seams.append((m.group(1), float(m.group(2)), float(m.group(3)), float(m.group(4))))
        if seams:
            ws = max(seams, key=lambda q: q[2]); wf = max(seams, key=lambda q: q[3])
            check('loop seams (measured by tools/soundbank.cpp on every loop in the bank)', ws[2] < 1.5 and wf[3] < 4, '%d loops; worst step across a seam %.2f x that loop\'s own 99.9th-percentile sample step (%s); worst spectral flux at a seam %.2f x the loop\'s median flux (%s)' % (len(seams), ws[2], ws[0], wf[3], wf[0]))
    def fire_at(x, fe, n=8192):
        """Where the firing line is near fe: the strongest of the line itself and its first harmonics, as a frequency scaled back to the fundamental."""
        sp, df = spectrum(x, n, 1); best = (0, fe)
        for h in (1, 2, 3):
            lo, hi = fe * h * 0.88, fe * h * 1.12
            if hi > SR / 2.2: break
            k = max(range(int(lo / df), int(hi / df) + 1), key=lambda i: sp[i])
            # refine between bins
            a_, b_, c_ = sp[k - 1], sp[k], sp[k + 1]; den = a_ - 2 * b_ + c_; off = 0.5 * (a_ - c_) / den if den else 0
            if sp[k] > best[0]: best = (sp[k], (k + off) * df / h)
        return best[1]
    cents = {}
    for e, name, idle, red, ppr in cars:
        k = str(e); nm = '%d %s' % (e, name)
        fo = lambda r: max(idle, r * red) / 60 * ppr
        if 'run' + k + '_idle' in marks:
            x = seg('run' + k + '_idle', 0.8); f = fire_at(x, fo(0), 32768)
            check('%s idle: firing line' % nm, abs(f / fo(0) - 1) < 0.06 and rms(x) > 0.003, 'expected %.1f Hz (%.0f rev/min), found %.1f Hz; idle level %.1f dB RMS' % (fo(0), idle, f, db(rms(x))))
            # the slow pull: the firing line against the revs asked for, every quarter second
            errs = []; worst = (0, 0, 0)
            for i in range(2, 35):
                tc = i * 0.25; r = 0.10 + 0.90 * (tc - 0.04) / 9; fe = fo(r); f = fire_at(seg('slow' + k, tc - 0.093, tc + 0.093), fe)
                er = f / fe - 1; errs.append(abs(er))
                if abs(er) > abs(worst[0]): worst = (er, r * red, f)
            se = sorted(errs)
            check('%s slow pull: firing line follows the revs' % nm, se[len(se) // 2] < 0.03 and sum(1 for v in errs if v < 0.05) >= 0.8 * len(errs), 'median error %.1f %%, %d of %d points within 5 %%, worst %+.1f %% at %.0f rev/min (found %.1f Hz)' % (100 * se[len(se) // 2], sum(1 for v in errs if v < 0.05), len(errs), 100 * worst[0], worst[1], worst[2]))
            errs = []; worst = (0, 0, 0)
            for i in range(2, 22):
                tc = i * 0.25; r = 1 - 0.9 * (tc - 0.04) / 6; fe = fo(r); f = fire_at(seg('slowoff' + k, tc - 0.093, tc + 0.093), fe)
                er = f / fe - 1; errs.append(abs(er))
                if abs(er) > abs(worst[0]): worst = (er, r * red, f)
            se = sorted(errs)
            check('%s slow run-down, throttle shut: firing line follows the revs' % nm, se[len(se) // 2] < 0.03 and sum(1 for v in errs if v < 0.05) >= 0.8 * len(errs), 'median error %.1f %%, %d of %d points within 5 %%, worst %+.1f %% at %.0f rev/min (found %.1f Hz)' % (100 * se[len(se) // 2], sum(1 for v in errs if v < 0.05), len(errs), 100 * worst[0], worst[1], worst[2]))
            # across each crossover between two loops: level and brightness 0.15 s before against 0.15 s after
            def steps(segname, t_of_rpm, pts):
                out = []
                for rp in pts:
                    tc = t_of_rpm(rp)
                    if tc < 0.4 or tc > marks[segname][1] - marks[segname][0] - 0.4: continue
                    a_ = seg(segname, tc - 0.32, tc - 0.02); b_ = seg(segname, tc + 0.02, tc + 0.32)
                    sa, df = spectrum(a_, 4096, 2); sb, _ = spectrum(b_, 4096, 2)
                    out.append((rp, db(rms(b_)) - db(rms(a_)), centroid(sb, df, 40, 4000) / max(1.0, centroid(sa, df, 40, 4000))))
                return out
            lp = loops.get(name, {'on': [], 'off': []})
            on = sorted(lp['on']); mids = [math.sqrt(a_ * b_) for a_, b_ in zip(on, on[1:])]
            st = steps('slow' + k, lambda rp: (rp / red - 0.10) / 0.90 * 9, on + mids)
            if st:
                wl = max(st, key=lambda q: abs(q[1])); wc = max(st, key=lambda q: abs(math.log(q[2])))
                check('%s on-throttle crossovers: no jump in level or tone' % nm, abs(wl[1]) < 3.5 and abs(math.log(wc[2])) < math.log(1.6), '%d points (at each loop and midway between neighbours); largest change of level from the 0.3 s before to the 0.3 s after %+.1f dB at %.0f rev/min; largest change of 40-4000 Hz spectral centroid x%.2f at %.0f rev/min' % (len(st), wl[1], wl[0], wc[2], wc[0]))
            off = sorted(lp['off']); mids = [math.sqrt(a_ * b_) for a_, b_ in zip(off, off[1:])]
            st = steps('slowoff' + k, lambda rp: (1 - rp / red) / 0.9 * 6, off + mids)
            if st:
                wl = max(st, key=lambda q: abs(q[1])); wc = max(st, key=lambda q: abs(math.log(q[2])))
                check('%s off-throttle crossovers: no jump in level or tone' % nm, abs(wl[1]) < 3.5 and abs(math.log(wc[2])) < math.log(1.6), '%d points; largest change of level over 0.3 s %+.1f dB at %.0f rev/min; largest change of 40-4000 Hz centroid x%.2f at %.0f rev/min' % (len(st), wl[1], wl[0], wc[2], wc[0]))
            # clicks: the largest sample-to-sample step in the pull against the 99.99th percentile of its steps
            x = seg('slow' + k); d = sorted(abs(x[i + 1] - x[i]) for i in range(len(x) - 1)); big = d[-1] / max(1e-9, d[int(len(d) * 0.9999)])
            check('%s slow pull: no clicks' % nm, big < 4, 'largest sample step %.4f, %.1f x the 99.99th percentile' % (d[-1], big))
            # a change up: the revs drop to meet the next gear
            f1 = fire_at(seg('run' + k + '_g1', 1.75, 1.93), fo(0.22 + 0.74 * 1.84 / 2.0)); f2 = fire_at(seg('run' + k + '_g2', 0.12, 0.30), fo(0.62 + 0.34 * 0.21 / 2.8))
            exp = (0.62 + 0.34 * 0.21 / 2.8) / (0.22 + 0.74 * 1.84 / 2.0)
            check('%s change up 1-2: the note drops with the revs' % nm, abs((f2 / f1) / exp - 1) < 0.06, 'firing line %.0f Hz before, %.0f Hz after: ratio %.3f, the gearbox asked for %.3f' % (f1, f2, f2 / f1, exp))
            # a change down: the revs rise
            f1 = fire_at(seg('run' + k + '_lift', 2.75, 2.93), fo(0.92 - 0.32 * 2.84 / 3.0)); f2 = fire_at(seg('run' + k + '_c3', 0.10, 0.28), fo(0.80 - 0.25 * 0.19 / 1.6))
            exp = (0.80 - 0.25 * 0.19 / 1.6) / (0.92 - 0.32 * 2.84 / 3.0)
            lv = db(rms(seg('run' + k + '_d43'))) - db(rms(seg('run' + k + '_lift', 2.6)))
            check('%s change down 4-3: the note rises, with a blip' % nm, abs((f2 / f1) / exp - 1) < 0.06 and lv > 0, 'firing line %.0f -> %.0f Hz: ratio %.3f, asked %.3f; level through the change %+.1f dB against the overrun before it' % (f1, f2, f2 / f1, exp, lv))
            cr = db(rms(seg('run' + k + '_g4', 1.0))) ; cc = db(rms(seg('part' + k, 1.6)))
            print('     %s levels: idle %.1f dB, 60 %% revs on a whiff of throttle %.1f dB, wide open %.1f dB, fourth gear pull %.1f dB, overrun %.1f dB' % (nm, db(rms(seg('run' + k + '_idle', 0.8))), cc, db(rms(seg('full' + k, 0.5))), cr, db(rms(seg('run' + k + '_lift', 0.5)))))
        x = seg('hold' + k, 0.5); sp, df = spectrum(x, 16384, 4); cents[e] = centroid(sp, df)
        # load: same revs, throttle open against a whiff
        on = seg('full' + k, 0.5); offx = seg('part' + k, 1.6)
        so, df = spectrum(on, 8192, 3); sf, _ = spectrum(offx, 8192, 3)
        d_rms = db(rms(on)) - db(rms(offx)); d_c = centroid(so, df) - centroid(sf, df)
        top = 10 * math.log10((band(so, df, 1000, 8000) / band(so, df, 40, 1000)) / (band(sf, df, 1000, 8000) / band(sf, df, 40, 1000)))
        check('%s load: wide open is louder and brighter than a whiff of throttle at the same revs' % nm, d_rms > 3 and d_c > 0, 'level %+.1f dB, centroid %+.0f Hz (%.0f against %.0f), share of the sound above 1 kHz %+.1f dB' % (d_rms, d_c, centroid(so, df), centroid(sf, df), top))
        # limiter: the level is chopped 12.5 times a second
        el = env(seg('limit' + k, 0.3)); eh = env(seg('hold' + k, 0.3))
        ml = goertzel([v - sum(el) / len(el) for v in el], 12.5, SR / 220) / (sum(el) / len(el)); mh = goertzel([v - sum(eh) / len(eh) for v in eh], 12.5, SR / 220) / (sum(eh) / len(eh))
        check('%s rev limiter: 12.5 Hz stutter' % nm, ml > 0.15 and ml > 3 * mh, 'modulation depth %.2f on the limiter, %.3f at steady revs' % (ml, mh))
        # lift-off: a burst from the turbo in the first 0.35 s, then pops
        hf = bandpass(seg('bov' + k), 600, 6000)
        b0 = rms(hf[int(0.01 * SR):int(0.30 * SR)]); b1 = rms(hf[int(0.9 * SR):int(1.25 * SR)])
        check('%s blow-off on lift-off' % nm, b0 > 1.6 * b1, '0.6-6 kHz level %.1f dB in the first 0.3 s after the lift against %.1f dB a second later' % (db(b0), db(b1)))
        def pops(x):
            e2 = env(x, 88); med = sorted(e2)[len(e2) // 2]; c = 0; up = False
            for v in e2:
                if v > 2.5 * med and not up: c += 1; up = True
                elif v < 1.5 * med: up = False
            return c
        pl = pops(seg('lift' + k, 0.4, 2.4)); ph = pops(seg('hold' + k, 0.3))
        check('%s overrun pops' % nm, pl >= 2 and pl > ph, '%d bursts in 2 s of overrun, %d in 1.2 s of steady running' % (pl, ph))
    if len(cents) >= 4:
        print('     spectral centroid at half revs: ' + ', '.join('%s %.0f Hz' % (c[1], cents[c[0]]) for c in cars))
    # ---- tyres ----
    def sq(name):
        x = seg(name, 0.5); s, df = spectrum(x, 8192, 6); return band(s, df, 500, 4000), centroid(s, df, 700, 5000), s, df
    c0, _, _, _ = sq('coast'); lo, flo, _, _ = sq('squeal_lo'); hi, fhi, _, _ = sq('squeal_hi'); wt, _, _, _ = sq('squeal_wet')
    check('tyre squeal level follows slip', hi > 3 * lo and lo > 2 * c0, '0.5-2.6 kHz power: no slip %.1f dB, slip 0.2 rad %+.1f dB, slip 0.5 rad %+.1f dB' % (10 * math.log10(c0), 10 * math.log10(lo / c0), 10 * math.log10(hi / c0)))
    check('tyre squeal pitch follows slip', fhi > flo * 1.08, '0.7-5 kHz centroid %.0f Hz (slip 0.2) and %.0f Hz (slip 0.5); the recording is played faster as the slide deepens' % (flo, fhi))
    check('squeal is duller on a wet road', wt < hi * 0.5, '%.1f dB against the dry slide' % (10 * math.log10(wt / hi)))
    # ---- road, wind, wet ----
    def bl(name, lo_, hi_): s, df = spectrum(seg(name, 0.8), 8192, 6); return band(s, df, lo_, hi_)
    w10, w30, w55 = bl('dry10', 300, 3000), bl('dry30', 300, 3000), bl('dry55', 300, 3000)
    lr55 = sum(x * y for x, y in zip(seg('dry55', 0.8, src=L), seg('dry55', 0.8, src=R))) / math.sqrt(sum(x * x for x in seg('dry55', 0.8, src=L)) * sum(y * y for y in seg('dry55', 0.8, src=R)))
    check('wind rises with speed', w55 > w30 * 2 and w30 > w10 * 1.1, '0.3-3 kHz power at 10 / 30 / 55 m/s: %.1f / %.1f / %.1f dB (same engine note throughout); left/right correlation at 55 m/s %.2f' % (*(10 * math.log10(v) for v in (w10, w30, w55)), lr55))
    r10, r55 = bl('dry10', 20, 120), bl('dry55', 20, 120)
    check('road rumble rises with speed', r55 > r10 * 1.5, '20-120 Hz power %+.1f dB from 10 to 55 m/s' % (10 * math.log10(r55 / r10)))
    h_dry, h_wet, h_wet0 = bl('dry30', 3000, 9000), bl('wet30', 3000, 9000), bl('wet0', 3000, 9000)
    check('wet-road hiss in rain', h_wet > 4 * h_dry and h_wet > 2 * h_wet0, '3-9 kHz power at 30 m/s: wet %+.1f dB over dry; rain alone (standing still) is %.1f dB below' % (10 * math.log10(h_wet / h_dry), 10 * math.log10(h_wet / h_wet0)))
    # ---- other vehicles ----
    if 'traf_kei' in marks:
        q0 = rms(seg('traf_none', 2.5))
        for nm_, lbl in (('traf_kei', 'kei car'), ('traf_scooter', 'scooter')):
            far = rms(seg(nm_, 0.1, 0.7)); near = rms(seg(nm_, 2.7, 3.3))
            lr0 = db(rms(seg(nm_, 1.8, 2.6, src=L))) - db(rms(seg(nm_, 1.8, 2.6, src=R))); lr1 = db(rms(seg(nm_, 3.4, 4.2, src=L))) - db(rms(seg(nm_, 3.4, 4.2, src=R)))
            sa, df = spectrum(seg(nm_, 1.6, 2.6), 16384, 3); sb, _ = spectrum(seg(nm_, 3.4, 4.4), 16384, 3)
            # Doppler: the same spectrum, shifted. The shift that best lines up the log-spectra before and after the pass
            best = (0, 1.0)
            for c100 in range(-12, 13):
                r_ = 2 ** (c100 / 100.0); acc = 0.0
                for kk in range(int(60 / df), int(1500 / df)):
                    j = int(kk * r_ + 0.5)
                    if j < len(sb): acc += math.sqrt(sa[kk] * sb[j])
                if acc > best[0]: best = (acc, r_)
            check('traffic: a %s going by' % lbl, near > 4 * far and near > 6 * q0 and lr0 > 2 and lr1 < -2 and best[1] < 0.995, 'level %+.1f dB at its nearest (4 m) against 40 m away, %.1f dB over the empty street; left-right balance %+.1f dB coming, %+.1f dB going; the spectrum after the pass lines up best when shifted x%.3f (lower = it drops in pitch as it goes)' % (db(near) - db(far), db(near) - db(q0), lr0, lr1, best[1]))
        sb_, df = spectrum(seg('traf_bus', 1.0), 8192, 4); sk_, _ = spectrum(seg('traf_kei', 2.5, 3.5), 8192, 4)
        check('traffic: a bus idling 8 m away is audible, and deeper than the kei car', rms(seg('traf_bus', 1.0)) > 4 * q0, 'level %.1f dB (empty street %.1f dB); centroid %.0f Hz against %.0f Hz for the kei car' % (db(rms(seg('traf_bus', 1.0))), db(q0), centroid(sb_, df), centroid(sk_, df)))
        hb = bandpass(seg('traf_horn'), 1200, 6000); bb = bandpass(seg('traf_bus', 1.0), 1200, 6000); eh = env(hb, 441)
        check('traffic: a horn from the vehicle the player is blocking', max(eh) > 5 * rms(bb), 'loudest 10 ms of the 1.2-6 kHz band %.1f dB against %.1f dB without the horn; first at %.2f s' % (db(max(eh)), db(rms(bb)), next(i for i, v in enumerate(eh) if v > 0.5 * max(eh)) / 100.0))
    if 'menu_on' in marks:
        a_ = rms(seg('menu_off', 0.8)); b_ = rms(seg('menu_on', 1.5)); c_ = rms(seg('menu_back', 1.0))
        check('menu flag ducks the car', b_ < a_ * 0.15 and c_ > a_ * 0.5, 'idling car %.1f dB; with AudioExt::menu set %.1f dB; back to %.1f dB within a second of clearing it' % (db(a_), db(b_), db(c_)))
    # ---- knocks ----
    def bursts(name, times, lo_, hi_):
        x = bandpass(seg(name), lo_, hi_); out = []
        for t in times: out.append((rms(x[int((t + 0.0) * SR):int((t + 0.12) * SR)]), rms(x[int((t - 0.2) * SR):int((t - 0.02) * SR)])))
        return out
    th = bursts('thumps', (0.3, 0.9, 1.5), 30, 160)
    check('suspension thumps scale with the bump', th[0][0] < th[1][0] < th[2][0] and all(a > 1.5 * b for a, b in th), 'low-band level after each: ' + ', '.join('%.1f dB (%.1f before)' % (db(a), db(b)) for a, b in th))
    ht = bursts('hits', (0.3, 1.0, 1.7), 30, 3000)
    gain = [math.sqrt(max(1e-12, a * a - b * b)) for a, b in ht]
    check('impact thuds scale with the impact', gain[0] < gain[1] < gain[2] and gain[2] > 2 * gain[0] and all(a > 1.3 * b for a, b in ht), 'level after impacts of 0.15 / 0.5 / 1.0: ' + ', '.join('%.1f dB (%.1f before)' % (db(a), db(b)) for a, b in ht))
    # ---- echo ----
    def tail(name):
        x = seg(name); e = env(x, 441); i0 = int(0.8 * 100); pkv = max(e[i0:i0 + 30]); late = rms(x[int(1.5 * SR):int(2.0 * SR)]); early = rms(x[int(1.2 * SR):int(1.45 * SR)])
        t30 = next((i for i in range(i0 + 3, len(e)) if all(v < pkv * 0.0316 for v in e[i:i + 5])), len(e)); return early, late, (t30 - i0) / 100.0
    eo, lo_, to = tail('echo_open'); eb, lb, tb = tail('echo_bridge'); et, lt, tt = tail('echo_tunnel')
    check('echo under a bridge (short)', eb > 1.6 * eo and tb > to and lb < lt / 3, 'a thud falls 30 dB in %.2f s in the open, %.2f s under a bridge; level 0.4-0.65 s after it %.1f against %.1f dB' % (to, tb, db(eb), db(eo)))
    check('echo in a tunnel (long)', lt > 4 * lo_ and tt > tb + 0.2, '30 dB decay %.2f s; level 0.7-1.2 s after the thud %.1f dB (open %.1f, bridge %.1f)' % (tt, db(lt), db(lo_), db(lb)))
    def corr(name):
        a, b = seg(name, 0.8, src=L), seg(name, 0.8, src=R); return sum(x * y for x, y in zip(a, b)) / math.sqrt(sum(x * x for x in a) * sum(y * y for y in b))
    r_out, r_in = rms(seg('tunnel_out', 0.8)), rms(seg('tunnel_in', 0.8))
    check('driving through a tunnel: louder and wider', r_in > 1.1 * r_out and corr('tunnel_in') < corr('tunnel_out') - 0.02, 'level %+.1f dB; left/right correlation %.3f in the open, %.3f in the tunnel; back to %+.1f dB afterwards' % (db(r_in) - db(r_out), corr('tunnel_out'), corr('tunnel_in'), db(rms(seg('tunnel_after', 1.2))) - db(r_out)))
    # ---- the town ----
    q = rms(seg('amb_quiet', 1.0)); c = rms(seg('amb_city', 1.0))
    check('distant traffic / city bed', c > 4 * q and c > 0.002, 'city %.1f dB, with the town turned off %.1f dB' % (db(c), db(q)))
    s, df = spectrum(seg('amb_piyo', 0.5), 4096, 8); f = peak_in(s, df, 500, 6000)
    lr = db(rms(seg('amb_piyo', 0.5, src=L))) - db(rms(seg('amb_piyo', 0.5, src=R)))
    check('crossing chirp "piyo"', 1700 < f < 2800 and lr > 3 and rms(seg('amb_piyo', 0.5)) > 5 * q, 'strongest at %.0f Hz, %.1f dB; from the left by %.1f dB (signal placed on the left)' % (f, db(rms(seg('amb_piyo', 0.5))), lr))
    s, df = spectrum(seg('amb_kakko', 0.5), 8192, 6); a_, b_ = band(s, df, 1215, 1275), band(s, df, 960, 1015); o_ = band(s, df, 1050, 1180)
    lr = db(rms(seg('amb_kakko', 0.5, src=R))) - db(rms(seg('amb_kakko', 0.5, src=L)))
    check('crossing chirp "kakko"', a_ > 10 * o_ and b_ > 10 * o_ and lr > 3, 'two notes, 1245 Hz %+.0f dB and 988 Hz %+.0f dB over the gap between them; from the right by %.1f dB' % (10 * math.log10(a_ / o_), 10 * math.log10(b_ / o_), lr))
    s, df = spectrum(seg('amb_store', 0.3, 3.0), 8192, 8); a_, b_ = band(s, df, 645, 673), band(s, df, 510, 537); o_ = band(s, df, 570, 620)
    e2 = env(seg('amb_store'), 441); first = next((i for i, v in enumerate(e2) if v > 6 * q + 0.002), -1) / 100.0
    check('convenience-store door chime', a_ > 10 * o_ and b_ > 10 * o_ and 0 < first < 2.5, 'notes at 659 Hz (%+.0f dB) and 523 Hz (%+.0f dB); first chime %.2f s after arriving; %.1f dB' % (10 * math.log10(a_ / o_), 10 * math.log10(b_ / o_), first, db(rms(seg('amb_store', 0.3, 3.0)))))
    x = seg('amb_pachi', 1.0); s, df = spectrum(x, 8192, 6)
    check('pachinko hall', rms(x) > 10 * q and band(s, df, 2500, 7500) > 0.2 * band(s, df, 100, 2500), '%.1f dB; ball clatter (2.5-7.5 kHz) %+.1f dB relative to everything below' % (db(rms(x)), 10 * math.log10(band(s, df, 2500, 7500) / band(s, df, 100, 2500))))
    r1, r2 = seg('amb_rain', 1.5), seg('amb_rain_cover', 1.5)
    s1, df = spectrum(r1, 8192, 6); s2, _ = spectrum(r2, 8192, 6)
    check('rain, and rain on the roof (gone under cover)', rms(r1) > 10 * q and band(s1, df, 300, 3000) > 4 * band(s2, df, 300, 3000), 'rain %.1f dB; under a roof %.1f dB; the roof-drumming band (0.3-3 kHz) falls %.1f dB' % (db(rms(r1)), db(rms(r2)), 10 * math.log10(band(s1, df, 300, 3000) / band(s2, df, 300, 3000))))
    # ---- radio ----
    mus, _, _ = load(path + '.music.wav')
    n = sum(1 for k in marks if k.startswith('radio') and k[5:].isdigit())
    check('radio stations found', n >= 3, '%d stations' % n)
    off = rms(seg('radio_off', 0.5, src=mus)); paused = rms(seg('radio_paused', 0.6, src=mus)); end = rms(seg('radio_end', 0.8, src=mus))
    check('radio off / paused is silent', off < 1e-4 and end < 1e-4 and paused < 1e-4, 'music bus: off %.1f dB, paused %.1f dB, off again %.1f dB' % (db(off), db(paused), db(end)))
    sp = []
    for i in range(n):
        x = seg('radio%d' % i, 1.0, src=mus); e2 = env(seg('radio%d' % i, src=mus), 441)
        start = next((j for j, v in enumerate(e2) if v > 0.003), -1) / 100.0
        s, df = spectrum(x, 4096, 10); tot = sum(s)
        sp.append([band(s, df, a, b) / tot for a, b in ((20, 120), (120, 400), (400, 1500), (1500, 5000), (5000, 16000))])
        mix = seg('radio%d' % i, 1.0)
        check('radio station %d plays' % i, rms(x) > 0.01 and 0 <= start < 1.0, 'music %.1f dB RMS, peak %.2f, starts %.2f s after tuning; full mix peak %.2f; spectrum shares %s' % (db(rms(x)), max(abs(v) for v in x), start, max(abs(v) for v in mix), ' '.join('%.2f' % v for v in sp[-1])))
    diff = min(sum(abs(a - b) for a, b in zip(sp[i], sp[j])) for i in range(n) for j in range(i + 1, n)) if n > 1 else 1
    check('stations play different music', diff > 0.05, 'smallest difference between two stations\' spectra: %.2f' % diff)
    print('%d of %d checks passed' % (sum(results), len(results)))
    sys.exit(0 if all(results) else 1)

main()
