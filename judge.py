"""Truth, wipe and score for one card image.

    python3 judge.py truth IMAGE            -> IMAGE.truth.json (every video file: size, sha256, clusters), from the intact tables
    python3 judge.py wipe IMAGE OUT         -> copy of the card with the FATs and root directory zeroed (a quick format)
    python3 judge.py score IMAGE DIR...     -> for each tool's output folder: clips back byte for byte, and the share of each clip that is right
"""
import hashlib, json, os, re, struct, subprocess, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fat

VID = re.compile(r'(^|/)[^./][^/]*\.(mp4|mov)$', re.I)   # not macOS "._" side files


class Local:
    def __init__(s, p): s.f = open(p, 'rb'); s.n = 0
    def read(s, a, n): s.f.seek(a); return s.f.read(n)


def truth(img):
    d = Local(img); v = fat.Vol(d); out = []
    for p, sz, fc, de, dr, nc in v.tree():
        if dr or de or not VID.search(p) or sz == 0: continue
        cl = []
        for a, n in v.runs(fc, sz, nc): cl += range(a, a + n)
        h = hashlib.sha256(); left = sz
        for c in cl:
            b = d.read(v.off(c), min(v.f['cs'], left)); h.update(b); left -= len(b)
            if left <= 0: break
        out.append(dict(path=p, size=sz, sha=h.hexdigest(), pieces=len(v.runs(fc, sz, nc)), cl=cl[:(sz + v.f['cs'] - 1) // v.f['cs']]))
        print(p, sz, len(v.runs(fc, sz, nc)), 'pieces', flush=True)
    json.dump(dict(cs=v.f['cs'], heap=v.f['heap'], files=out), open(img + '.truth.json', 'w'))


def wipe(img, out):
    d = Local(img); f = fat.fs(d)
    subprocess.run(['cp', '--sparse=always', img, out], check=True)
    with open(out, 'r+b') as w:
        m = d.read(f['st'], 512); bps, spc, rs, nf = struct.unpack('<HBHB', m[11:17])
        fz = struct.unpack('<I', m[36:40])[0] * bps
        for i in range(nf):
            w.seek(f['fat'] + i * fz)
            left = fz
            while left > 0:
                k = min(left, 1 << 22); w.write(b'\0' * k); left -= k
        w.seek(f['fat']); w.write(b'\xf8\xff\xff\x0f\xff\xff\xff\x0f\xf8\xff\xff\x0f')   # media byte, end marks, a fresh root at cluster 2
        w.seek(f['heap'] + (f['root'] - 2) * f['cs']); w.write(b'\0' * f['cs'])
    print('wiped', out)


def score(img, dirs):
    T = json.load(open(img + '.truth.json')); cs = T['cs']
    want = {t['sha']: t for t in T['files']}
    for d in dirs:
        got = []
        for r, _, fs in os.walk(d):
            for n in fs:
                p = os.path.join(r, n)
                if os.path.getsize(p) < 1 << 20: continue
                h = hashlib.sha256(); first = None
                with open(p, 'rb') as f:
                    while True:
                        b = f.read(1 << 24)
                        if not b: break
                        h.update(b)
                got.append((p, os.path.getsize(p), h.hexdigest()))
        exact = [t for t in T['files'] if t['sha'] in {g[2] for g in got}]
        print('== %s: %d files over 1 MB; %d of %d clips back byte for byte (%.1f of %.1f GB)' % (
            d, len(got), len(exact), len(T['files']), sum(t['size'] for t in exact) / 1e9, sum(t['size'] for t in T['files']) / 1e9))
        for t in T['files']:
            print('   %s %s %d pieces' % ('EXACT' if t in exact else 'miss ', t['path'], t['pieces']))


if __name__ == '__main__':
    a = sys.argv
    {'truth': lambda: truth(a[2]), 'wipe': lambda: wipe(a[2], a[3]), 'score': lambda: score(a[2], a[3:])}[a[1]]()
