"""Rebuild camera clips from a FAT32/exFAT card image whose file tables are gone (quick format).

Uses only what a quick format leaves: the boot sector's geometry and the data area. Each clip's own index (moov)
says where every frame starts inside the file and how long it is. A card cluster is placed at a position in the
file only if every frame that starts in that part of the file starts there on the card too: a 4-byte NAL length
that fits the frame, a valid NAL header, and lengths that add up. Where the next frame start fails, the break lies
between the last cluster that proved itself and this one; every break point and every jump ahead is tried, and the
one that proves the most of what follows wins.

    python3 rebuild.py IMAGE OUTDIR
"""
import mmap, os, re, struct, sys, time, json, hashlib

# Inside H.264/H.265 frames these never occur (emulation prevention). Real video clusters show at most a few
# hundred (around length prefixes); an empty or text cluster shows thousands.
FORBID = re.compile(rb'\x00\x00[\x00-\x02]')
JUNK = 2000
JPEG_MARK = re.compile(rb'\xff[^\x00\xd0-\xd7\xff]')


def geometry(m):
    b = m[0:512]; st = 0
    if b[3:11] != b'EXFAT   ' and b[82:87] != b'FAT32':
        st = struct.unpack('<I', b[454:458])[0] * 512; b = m[st:st + 512]
    if b[3:11] == b'EXFAT   ':
        ho, cc = struct.unpack('<II', b[88:96]); ss = 1 << b[108]
        return dict(heap=st + ho * ss, cs=ss << b[109], n=cc)
    bps, spc, rs, nf = struct.unpack('<HBHB', b[11:17]); fz = struct.unpack('<I', b[36:40])[0]
    ts = struct.unpack('<I', b[32:36])[0]; data = rs + nf * fz
    return dict(heap=st + data * bps, cs=spc * bps, n=(ts - data) // spc)


def atoms(b, o, end):
    while o + 8 <= end:
        s, k = struct.unpack('>I4s', b[o:o + 8]); h = 8
        if s == 1: s = struct.unpack('>Q', b[o + 8:o + 16])[0]; h = 16
        if s < h or o + s > end: return
        yield k, o + h, o + s
        o += s


def find(b, o, end, path):
    for k, a, z in atoms(b, o, end):
        if k == path[0]:
            if len(path) == 1: return a, z
            r = find(b, a + (8 if k == b'stsd' else 0), z, path[1:])
            if r: return r
    return None


def tracks(b, a, z):
    """Every sample of every track: (file offset, size, track kind, codec, NAL length size)."""
    out = []
    for k, ta, tz in atoms(b, a, z):
        if k != b'trak': continue
        md = find(b, ta, tz, [b'mdia']); hd = find(b, md[0], md[1], [b'hdlr'])
        kind = b[hd[0] + 8:hd[0] + 12].decode('latin1')
        st = find(b, md[0], md[1], [b'minf', b'stbl'])
        if not st: continue
        sa, sz_ = st
        sd = find(b, sa, sz_, [b'stsd'])
        codec = b[sd[0] + 12:sd[0] + 16].decode('latin1') if sd else '?'
        nal = 4
        if codec in ('avc1', 'hvc1', 'hev1'):
            e = sd[0] + 8; es, _ = struct.unpack('>I4s', b[e:e + 8])
            c = find(b, e + 8 + 78, e + es, [b'avcC' if codec == 'avc1' else b'hvcC'])
            if c: nal = (b[c[0] + 4] & 3) + 1 if codec == 'avc1' else (b[c[0] + 21] & 3) + 1
        x = find(b, sa, sz_, [b'stsz']); ss_, cnt = struct.unpack('>II', b[x[0] + 4:x[0] + 12])
        sizes = [ss_] * cnt if ss_ else list(struct.unpack('>%dI' % cnt, b[x[0] + 12:x[0] + 12 + 4 * cnt]))
        co = find(b, sa, sz_, [b'stco']); wide = False
        if not co: co = find(b, sa, sz_, [b'co64']); wide = True
        n = struct.unpack('>I', b[co[0] + 4:co[0] + 8])[0]
        offs = list(struct.unpack('>%d%s' % (n, 'Q' if wide else 'I'), b[co[0] + 8:co[0] + 8 + n * (8 if wide else 4)]))
        sc = find(b, sa, sz_, [b'stsc']); m = struct.unpack('>I', b[sc[0] + 4:sc[0] + 8])[0]
        ent = [struct.unpack('>III', b[sc[0] + 8 + 12 * i:sc[0] + 20 + 12 * i]) for i in range(m)]
        si = 0
        for ci in range(n):
            per = [e[1] for e in ent if e[0] <= ci + 1][-1]; o = offs[ci]
            for _ in range(per):
                if si >= len(sizes): break
                out.append((o, sizes[si], kind, codec, nal)); o += sizes[si]; si += 1
    return out


def video_info(b, a, z):
    """For the first H.264/H.265 track: codec, its parameter sets as an Annex-B header, and its sync samples (1-based)."""
    for k, ta, tz in atoms(b, a, z):
        if k != b'trak': continue
        st = find(b, ta, tz, [b'mdia', b'minf', b'stbl'])
        if not st: continue
        sd = find(b, st[0], st[1], [b'stsd'])
        if not sd: continue
        codec = b[sd[0] + 12:sd[0] + 16].decode('latin1')
        if codec not in ('avc1', 'hvc1', 'hev1'): continue
        e = sd[0] + 8; es, _ = struct.unpack('>I4s', b[e:e + 8])
        c = find(b, e + 8 + 78, e + es, [b'avcC' if codec == 'avc1' else b'hvcC'])
        if not c: return None
        hdr = b''; p = c[0]
        if codec == 'avc1':
            n = b[p + 5] & 31; p += 6
            for _ in range(n):
                ln = struct.unpack('>H', b[p:p + 2])[0]; hdr += b'\x00\x00\x00\x01' + b[p + 2:p + 2 + ln]; p += 2 + ln
            n = b[p]; p += 1
            for _ in range(n):
                ln = struct.unpack('>H', b[p:p + 2])[0]; hdr += b'\x00\x00\x00\x01' + b[p + 2:p + 2 + ln]; p += 2 + ln
        else:
            p += 22; arrays = b[p]; p += 1
            for _ in range(arrays):
                n = struct.unpack('>H', b[p + 1:p + 3])[0]; p += 3
                for _ in range(n):
                    ln = struct.unpack('>H', b[p:p + 2])[0]; hdr += b'\x00\x00\x00\x01' + b[p + 2:p + 2 + ln]; p += 2 + ln
        ss = find(b, st[0], st[1], [b'stss'])
        sync = None
        if ss:
            n = struct.unpack('>I', b[ss[0] + 4:ss[0] + 8])[0]
            sync = set(struct.unpack('>%dI' % n, b[ss[0] + 8:ss[0] + 8 + 4 * n]))
        return codec, hdr, sync
    return None


def nal_ok(codec, h0, h1):
    if codec == 'avc1':
        return h0 & 0x80 == 0 and (h0 & 31) in (1, 5, 6, 7, 8, 9, 12)
    t = (h0 >> 1) & 63
    return h0 & 0x80 == 0 and (t <= 21 or 32 <= t <= 40) and (h1 & 7) >= 1


class Clip:
    def __init__(s, img, moov_at, mlen, buf=None, tail=()):
        """buf: the index's bytes when it lies in more than one piece; tail: the card clusters after its first one."""
        s.img = img; s.tail = list(tail)
        if buf is None: m, base = img.m, moov_at
        else: m, base = buf, 0
        s.samples = tracks(m, base + 8, base + mlen)
        moov_at_ = moov_at; moov_at = base
        last = max(o + z for o, z, *_ in s.samples)
        s.moov_off = last          # the moov follows the last sample: true for every camera seen so far
        s.size = last + mlen; cs = img.cs
        s.n = (s.size + cs - 1) // cs
        s.first = min(o for o, *_ in s.samples)
        # frame starts and NAL boundaries that a cluster at each file position must show
        s.checks = {}
        for o, z, kind, codec, nal in s.samples:
            if kind != 'vide' or codec not in ('avc1', 'hvc1', 'hev1'): continue
            s.checks.setdefault(o // cs, []).append((o % cs, z, codec, nal))
        # file clusters where a frame start can actually be read
        s.tells = {k for k, L in s.checks.items() if any(r + nal + 2 <= cs for r, z, codec, nal in L)}
        # file clusters made only of video frames
        s.allvideo = set(); iv = []
        for o, z, kind, codec, nal in sorted(s.samples):
            if kind != 'vide' or codec not in ('avc1', 'hvc1', 'hev1'): continue
            if iv and o <= iv[-1][1]: iv[-1][1] = max(iv[-1][1], o + z)
            else: iv.append([o, o + z])
        for a, b in iv: s.allvideo.update(range((a + cs - 1) // cs, b // cs))
        try: s.vinfo = video_info(m, moov_at + 8, moov_at + mlen)
        except Exception: s.vinfo = None
        if s.vinfo:
            vs = [(o, z, nal) for o, z, kind, codec, nal in s.samples if codec == s.vinfo[0]]
            s.vs = vs; s.vsync = [i for i in range(len(vs)) if s.vinfo[2] is None or (i + 1) in s.vinfo[2]]

    def decode_errors(s, place, lo, hi):
        """Decode the frames from the last sync frame before file offset lo to the first frame after hi, with file
        cluster i read from card cluster place(i). Returns the decoder's error count, or None if it cannot tell."""
        import bisect, subprocess
        if not s.vinfo: return None
        cs = s.img.cs; m = s.img.m; vs = s.vs
        i0 = bisect.bisect_right([o for o, z, n in vs], lo) - 1
        if i0 < 0: i0 = 0
        j = bisect.bisect_right(s.vsync, i0) - 1
        i0 = s.vsync[j] if j >= 0 else 0
        i1 = bisect.bisect_right([o for o, z, n in vs], hi)
        while i1 > i0 + 1 and vs[i1 - 1][0] + vs[i1 - 1][1] > hi + 2 * cs: i1 -= 1   # little past what is placed
        def rd(o, n):
            out = b''
            while n > 0:
                k, r = divmod(o, cs); c = place(k)
                if c is None: return None
                t = min(n, cs - r); out += m[s.img.off(c) + r:s.img.off(c) + r + t]; o += t; n -= t
            return out
        data = [s.vinfo[1]]; total = 0
        for o, z, nal in vs[i0:min(i1, len(vs))]:
            f = rd(o, z)
            if f is None: return None
            p = 0
            while p + nal <= len(f):
                ln = int.from_bytes(f[p:p + nal], 'big'); data.append(b'\x00\x00\x00\x01' + f[p + nal:p + nal + ln]); p += nal + ln
            total += z
            if total > 96 << 20: return None
        # Errors the decoder reports, then how hard the picture jumps from frame to frame: misplaced data tears it.
        W, H = 96, 54
        r = subprocess.run(['ffmpeg', '-v', 'verbose', '-threads', '1', '-err_detect', 'crccheck+bitstream+buffer+careful', '-f', 'h264' if s.vinfo[0] == 'avc1' else 'hevc', '-i', '-',
                            '-vf', 'scale=%d:%d,format=gray' % (W, H), '-f', 'rawvideo', '-'], input=b''.join(data), capture_output=True)
        # The decoder hides most damage: it conceals the broken blocks and says so only at warning/verbose level.
        # Count every concealed block, every corrupt frame and every reported error.
        errs = 0
        for l in r.stderr.decode('latin1', 'replace').splitlines():
            mc = re.search(r'concealing (\d+) DC', l)
            if mc: errs += int(mc.group(1)); continue
            if re.search(r'corrupt|error|invalid', l, re.I): errs += 1
        f = r.stdout; n = len(f) // (W * H); jump = 0
        for i in range(1, n):
            a = f[(i - 1) * W * H:i * W * H]; b2 = f[i * W * H:(i + 1) * W * H]
            jump = max(jump, sum(abs(x - y) for x, y in zip(a, b2)) / (W * H))
        return (errs, round(jump, 1), n, len(data) - 1)

    def ok(s, k, c, strict=True):
        """Can card cluster c be file cluster k? None = nothing here to tell."""
        mk = s.moov_off // s.img.cs
        if k == mk and hasattr(s, 'at'):
            return c == s.img.cl(s.at)            # the index itself was found on the card: its cluster is known
        if s.tail and mk < k <= mk + len(s.tail):
            return c == s.tail[k - mk - 1]
        L = s.checks.get(k)
        if not L: return None
        cs = s.img.cs; base = s.img.off(c); m = s.img.m; told = False
        for r, z, codec, nal in L:
            p = r; left = z
            while left > 0 and p + nal + 2 <= cs:
                ln = int.from_bytes(m[base + p:base + p + nal], 'big')
                if ln < 2 or ln + nal > left or not nal_ok(codec, m[base + p + nal], m[base + p + nal + 1]): return False
                p += nal + ln; left -= nal + ln; told = True
        return True if told else None      # a frame starting in the last bytes of a cluster proves nothing


class Img:
    def __init__(s, path):
        f = open(path, 'rb'); s.m = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
        g = geometry(s.m); s.heap, s.cs, s.N = g['heap'], g['cs'], g['n']

    def off(s, c): return s.heap + (c - 2) * s.cs

    def junk(s, c):
        j = s.__dict__.setdefault('_junk', {})
        if c not in j:
            d = s.m[s.off(c):s.off(c) + s.cs]
            # empty or text clusters, and clusters that begin another file (photo, clip, document)
            j[c] = len(FORBID.findall(d)) > JUNK or d[:3] == b'\xff\xd8\xff' or d[4:8] == b'ftyp' or d[:4] in (b'RIFF', b'%PDF', b'PK\x03\x04', b'\x89PNG')
        return j[c]

    def jpeg_body(s, c):
        """Is cluster c the middle or end of a JPEG? JPEG image data stuffs every 0xff, so it never shows a marker other
        than a restart or its end, while video frames show one every few hundred bytes. Only a test for clusters that
        must hold video frames: some clips carry a JPEG preview of their own (DJI Phantom 4 MOV)."""
        j = s.__dict__.setdefault('_jb', {})
        if c not in j:
            d = s.m[s.off(c):s.off(c) + s.cs]; mk = JPEG_MARK.search(d)
            j[c] = mk is None or (mk.start() >= 4096 and d[mk.start():mk.start() + 2] == b'\xff\xd9')
        return j[c]

    # Cameras start new runs on a grid counted from the clip's first cluster. Learn it from breaks that had only one
    # possible place.
    def learn(s, start):
        s.seen = getattr(s, 'seen', []); s.seen.append(start)

    def grid(s):
        seen = getattr(s, 'seen', [])
        if len(seen) < 20: return None
        best = None
        for M in (8, 16, 32, 64, 128):
            cnt = {}
            for x in seen: cnt[x % M] = cnt.get(x % M, 0) + 1
            r, n = max(cnt.items(), key=lambda kv: kv[1])
            if n >= 0.9 * len(seen): best = (M, r)
        return best

    def pick(s, good, start_of):
        g = s.grid()
        if g:
            on = [b for b in good if start_of(b) % g[0] == g[1]]
            if len(on) == 1: return on[0], True
            if on: return max(on), False
        return max(good), len(good) == 1

    def cl(s, pos): return (pos - s.heap) // s.cs + 2

    def moovs(s):
        m = s.m; i = s.heap; out = []
        while True:
            i = m.find(b'moov\x00\x00\x00\x6cmvhd', i)
            if i < 0: break
            mlen = struct.unpack('>I', m[i - 4:i])[0]
            out.append((i - 4, mlen)); i += 4
        return out

    def headers(s):
        """Clusters that start a clip: ftyp at the start of a cluster."""
        m = s.m; out = {}
        for c in range(2, s.N + 2):
            a = s.off(c)
            if m[a + 4:a + 8] == b'ftyp': out[c] = a
        return out


def rebuild(clip, start, used, reach=None):
    """Place every file cluster. Returns the cluster list, breaks found, breaks whose exact place was a guess, why it stopped."""
    img = clip.img; N = img.N + 2; doubt = clip.doubt = set()
    out = [start]; proved = 0; breaks = 0; unsure = 0
    k = 1
    while k < clip.n:
        mk = clip.moov_off // img.cs
        if clip.tail and mk < k <= mk + len(clip.tail) and len(out) == k:
            out.append(clip.tail[k - mk - 1]); k += 1; continue     # the mended index's own clusters are known
        c = out[-1] + 1
        # the index's own clusters are full of zeros: the empty-cluster test is for the video part only
        bad = lambda pos, x: x in used or (pos < clip.moov_off // img.cs and (img.junk(x) or (pos in clip.allvideo and img.jpeg_body(x))))
        v = clip.ok(k, c) if c < N and not bad(k, c) else False
        if v is not False:
            out.append(c)
            if v: proved = k
            k += 1; continue
        # The run ended after file cluster `proved`. Aim at the next file cluster that can prove itself, and find the
        # nearest card cluster T that can be it and whose next three frame starts hold too.
        while k < clip.n and k not in clip.tells and k != clip.moov_off // img.cs: k += 1
        if k >= clip.n: return out, breaks, unsure, 'no frame start left to aim at'
        out = out[:proved + 1]
        base = out[proved]; hit = None
        for T in list(range(base + (k - proved), N)) + list(range(2, base)):
            if clip.ok(k, T) is not True or bad(k, T): continue     # the cheap frame test first
            kk, cc, seen, wall = k + 1, T + 1, 0, False
            while kk < clip.n and seen < 3:
                if cc >= N or bad(kk, cc): wall = True; break   # the run meets something else: a short run
                r = clip.ok(kk, cc)
                if r is False:
                    wall = seen >= 1                                       # one more proof, then the next break
                    break
                if r: seen += 1
                kk += 1; cc += 1
            if seen == 3 or kk >= clip.n or wall:
                hit = T; break
        if hit is None:
            return out, breaks, unsure, 'lost at file cluster %d of %d' % (k, clip.n)
        # Where between `proved` and k did the old run stop? Neither part may use a taken cluster. The old run is
        # assumed to go on as long as it can: a camera writes a run until it meets something already there.
        def plan(b, skip):
            # the old run going on from base and the new run ending at hit; with skip, both step over foreign clusters
            old = []; x = base
            while len(old) < b - proved - 1:
                x += 1
                if x >= N: return None
                if bad(proved + 1 + len(old), x):
                    # a card's allocator hands out the lowest free cluster: a run that meets something taken goes on
                    # at the next free one, however far that is
                    if skip: continue
                    return None
                old.append(x)
            new = []; x = hit + 1
            while len(new) < k - b + 1:
                x -= 1
                if x < 2 or (old and x <= old[-1]) or x <= base: return None
                if bad(k - len(new), x):
                    if skip: continue
                    return None
                new.append(x)
            return old + new[::-1]
        plans = {}
        for skip in (False, True):
            for b in range(proved + 1, k + 1):
                pl = plan(b, skip)
                if pl is not None and len(set(pl)) == len(pl): plans[b] = pl
            if plans: break
        good = sorted(plans)
        if not good:
            return out, breaks, unsure, 'no break place fits at file cluster %d' % k
        if len(good) == 1:
            img.learn(plans[good[0]][good[0] - proved - 1] - out[0])
        b, settled = img.pick(good, lambda b: plans[b][b - proved - 1] - out[0])
        if len(good) > 1 and not settled and clip.vinfo:
            # Let the decoder judge: the true break gives a clean picture around it.
            errs = {}
            for g in good:
                lay = out + plans[g]
                place = lambda i, lay=lay: lay[i] if i < len(lay) else (lay[-1] + i - len(lay) + 1)
                errs[g] = clip.decode_errors(place, (proved + 1) * img.cs, (k + 1) * img.cs)
            if None not in errs.values():
                # A misplaced cluster often makes the decoder drop or repeat the damaged frame instead of reporting an
                # error, and a repeated frame looks smooth. So: fewest errors, then most frames decoded, then smoothest.
                ranked = sorted(good, key=lambda g: (errs[g][0], -errs[g][2], errs[g][1]))
                a1, a2 = errs[ranked[0]], errs[ranked[1]]
                if a1[0] < a2[0] or a1[2] > a2[2] or (a1[2] == a2[2] and a1[1] < 0.8 * a2[1]): b, settled = ranked[0], True
                if os.environ.get('RB_TRACE'): print('      decoder at file cluster %d: %s' % (k, errs), flush=True)
        if len(good) > 1 and not settled:
            unsure += 1
            common = set.intersection(*(set(v) for v in plans.values()))
            for v in plans.values(): doubt.update(set(v) - common)
        if os.environ.get('RB_TRACE2'):
            print('      break proved=%d k=%d hit=%d good=%s pick=%d settled=%s grid=%s' % (proved, k, hit, good, b, settled, img.grid()), flush=True)
            for g in good: print('        plan b=%d skips %s' % (g, sorted(set(range(base + 1, hit + 1)) - set(plans[g]))), flush=True)
        out = out + plans[b]
        assert len(out) == k + 1, (len(out), k)
        breaks += 1; proved = k; k += 1
    return out, breaks, unsure, 'ok'


def heads_after(b, a, z, cut, out):
    """Where atom headers must fall beyond `cut`, as far as the bytes before it can tell."""
    o = a
    while o + 8 <= z:
        if o >= cut: out.append(o); return
        if o + 8 > cut: return
        sz = struct.unpack('>I', b[o:o + 4])[0]
        if sz < 8: return
        if b[o + 4:o + 8] in (b'trak', b'mdia', b'minf', b'stbl', b'edts', b'dinf', b'udta', b'moov'):
            heads_after(b, o + 8, min(o + sz, z), cut, out)
        o += sz
    return


def mend(img, at, mlen):
    """An index cut by breaks: every chain of clusters that carries on its atom structure and reads as an index.
    The pieces need not sit side by side (the allocator may have filled small holes with them): each next cluster
    is found where the next atom header falls; clusters no header falls in are taken to run on unbroken up to it."""
    cs = img.cs; r = (at - img.heap) % cs; h = cs - r
    if h >= mlen: return []
    need = (mlen - h + cs - 1) // cs
    known = (b'stco', b'co64', b'stss', b'stsc', b'stsz', b'stts', b'ctts', b'sdtp', b'sgpd', b'sbgp', b'trak', b'udta', b'meta', b'free', b'mdia', b'minf', b'stbl', b'edts', b'tkhd', b'mdhd', b'hdlr', b'vmhd', b'smhd', b'dinf', b'stsd', b'nmhd', b'gmhd')
    m = img.m; first = img.cl(at)
    chains = [(bytes(m[at:at + h]), [])]
    done = []; seen = {}
    while chains:
        new = []
        for buf, tail in chains:
            if len(tail) >= need: done.append((buf, tail)); continue
            want = []; heads_after(buf + bytes(mlen - len(buf)), 8, mlen, len(buf), want)
            if not want:                                    # nothing left to test: the rest follows on the card
                k = need - len(tail); c0 = (tail[-1] if tail else first) + 1
                new.append((buf + bytes(m[img.off(c0):img.off(c0 + k)]), tail + list(range(c0, c0 + k)))); continue
            k, p = divmod(want[0] - len(buf), cs)           # the header falls k clusters on, at p: those k run on unbroken
            k = min(k, need - len(tail) - 1)
            c0 = (tail[-1] if tail else first) + 1          # most often the index simply goes on in the next cluster
            if tail and c0 + k < img.N + 2 and m[img.off(c0 + k) + p + 4:img.off(c0 + k) + p + 8] in known: cands = [c0]
            else:                                           # a break: look over the whole card, once per place
                if (k, p) not in seen:
                    seen[k, p] = [c for c in range(2, img.N + 2 - k) if m[img.off(c + k) + p + 4:img.off(c + k) + p + 8] in known]
                cands = [c for c in seen[k, p] if first not in range(c, c + k + 1) and not set(tail) & set(range(c, c + k + 1))]
            new += [(buf + bytes(m[img.off(c):img.off(c + k + 1)]), tail + list(range(c, c + k + 1))) for c in cands]
        chains = new[:64]
    got = []
    for buf, tail in done[:64]:
        try: got.append(Clip(img, at, mlen, buf=buf[:mlen], tail=tail))
        except Exception: continue
    return got


def main(path, outdir):
    t = time.time(); img = Img(path); os.makedirs(outdir, exist_ok=True)
    mv = img.moovs(); hd = img.headers()
    print('card: cluster %d, %d clusters, %d indexes, %d clip starts (%.0f s)' % (img.cs, img.N, len(mv), len(hd), time.time() - t), flush=True)
    # Each clip's start: an ftyp cluster whose mdat ends where its index begins. An index that read without error
    # but matches no start may have been cut by a break and read on into foreign data: mend it and look again.
    def find_starts(c):
        c.starts = []; loose = {}
        for hc, a in hd.items():
            b = img.m[a:a + 64]; o = 0
            while o + 8 <= 64:
                s_, k = struct.unpack('>I4s', b[o:o + 8])
                if k == b'mdat':
                    s2 = struct.unpack('>Q', b[o + 8:o + 16])[0] if s_ == 1 else s_
                    e = o + s2
                    if e == c.moov_off: c.starts.append(hc)
                    # Some cameras (DJI Mavic 2) leave data the index does not list after the last frame: the mdat
                    # then ends past the last frame, at the very place in its cluster where the index lies.
                    elif 0 < e - c.moov_off <= 256 << 20 and (c.at - img.heap) % img.cs == e % img.cs:
                        loose.setdefault(e, []).append(hc)
                    break
                if s_ < 8: break
                o += s_
        if not c.starts and len(loose) == 1:
            (e, hs), = loose.items()
            c.starts = hs; c.moov_off = e; c.size = e + c.mlen; c.n = (c.size + img.cs - 1) // img.cs
    clips = []
    for at, ml in mv:
        try: c = Clip(img, at, ml)
        except Exception as e:
            ms = mend(img, at, ml)
            for mc in ms: mc.at = at; mc.mlen = ml; find_starts(mc)
            if len(ms) > 1 and sum(1 for mc in ms if mc.starts) == 1: ms = [mc for mc in ms if mc.starts]
            if len(ms) != 1: print('  index at %d unreadable: %r (%d mends fit)' % (at, e, len(ms))); continue
            c = ms[0]; print('  index at %d lies in pieces: mended with clusters %s' % (at, c.tail), flush=True)
        c.at = at; c.mlen = ml; clips.append(c)
    for i, c in enumerate(clips):
        find_starts(c)
        if not c.starts and not c.tail:
            fits = []
            for mc in mend(img, c.at, c.mlen):
                mc.at = c.at; mc.mlen = c.mlen; find_starts(mc)
                if mc.starts: fits.append(mc)
            if len(fits) == 1:
                print('  index at %d lies in pieces: mended with clusters %s' % (c.at, fits[0].tail), flush=True)
                clips[i] = c = fits[0]
            elif fits: print('  index at %d: %d mends fit, not guessing' % (c.at, len(fits)))
        if not c.starts: print('  index at %d: no matching start found' % c.at)
    clips = [c for c in clips if c.starts]
    # Rounds: a clip may not use what another clip has placed for sure. Where a break could fall in more than one
    # place, the clusters in question are not sure yet, and the next round settles them with the others' help.
    sure = {}; got = {}
    for rnd in range(6):
        before = {id(c): got.get(id(c), (None,))[0] for c in clips}
        for c in sorted(clips, key=lambda c: c.size):
            used = set().union(*(v for k_, v in sure.items() if k_ != id(c))) if len(sure) > 1 or (sure and id(c) not in sure) else set()
            best = None
            for hc in c.starts:
                if hc in used: continue
                r = rebuild(c, hc, used)
                if best is None or len(r[0]) > len(best[0]): best = r
            if best is None: continue
            # A clip that could not be finished is not trusted to hold anyone else back.
            got[id(c)] = best; sure[id(c)] = set(best[0]) - c.doubt if best[3] == 'ok' else set()
            if os.environ.get('RB_TRACE'): print('    round %d clip %.0f MB: %s, %d clusters, %d guesses' % (rnd + 1, c.size / 1e6, best[3], len(best[0]), best[2]), flush=True)
        after = {id(c): got.get(id(c), (None,))[0] for c in clips}
        done = sum(1 for c in clips if got.get(id(c)) and got[id(c)][3] == 'ok')
        print('round %d: %d of %d clips whole, %d breaks placed by guess, grid %s from %d sure breaks' % (rnd + 1, done, len(clips), sum(g[2] for g in got.values()), img.grid(), len(getattr(img, 'seen', []))), flush=True)
        if os.environ.get('RB_TRACE'):
            import collections; print('    residues', collections.Counter(x % 32 for x in img.seen).most_common(5))
        if after == before: break
    res = []
    for c in sorted(clips, key=lambda c: c.size):
        if id(c) not in got: continue
        out, br, un, why = got[id(c)]
        tail = len(out) == c.n and img.cl(c.at) == out[-1] and (c.at - img.heap) % img.cs == c.moov_off % img.cs
        name = os.path.join(outdir, 'clip_%09d.mp4' % out[0])
        with open(name, 'wb') as f:
            for x in out: f.write(img.m[img.off(x):img.off(x) + img.cs])
            f.truncate(c.size)
        res.append(dict(file=name, size=c.size, clusters=len(out), of=c.n, breaks=br, guessed=un, cl=out, why=why, index_in_place=bool(tail), start=out[0]))
        print('  %s %.0f MB, %d of %d clusters, %d breaks (%d placed by guess), %s, index in place %s' % (name, c.size / 1e6, len(out), c.n, br, un, why, tail), flush=True)
    json.dump(res, open(os.path.join(outdir, 'result.json'), 'w'), indent=1)
    print('done in %.0f s' % (time.time() - t))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
