#!/usr/bin/env python3
# Synthetic Real3D frames for tb_r3d_geo (no Supermodel dumps are available here).
# Writes DIR/fNNNNN.gz (culling RAM lo 4 MiB, hi 1 MiB, polygon RAM 4 MiB, little-endian words)
# and DIR/vrom.bin. Step 1.5+ layout (ten-word nodes, 13.11 vertices: run the bench with --step 20).
#   gen_scene.py DIR KIND FRAMES SEED      KIND = snow (SR2 snow / spectators) | race (D2-like race)
import gzip, math, os, random, struct, sys
import numpy as np

def fb(x): return struct.unpack('<I', struct.pack('<f', float(x)))[0]

OUT, KIND, NF, SEED = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
os.makedirs(OUT, exist_ok=True)

# ---------------------------------------------------------------- models (VROM)
vrom = np.zeros(0x200000, dtype=np.uint32)
vp = [0x100000]   # next free VROM word (VROM addresses >= 0x100000)

def vtx(x, y, z, n, u, v):
    def c(a, nb):
        i = int(round(a * 2048.0))
        assert -(1 << 23) <= i < (1 << 23)
        return ((i & 0xffffff) << 8) | (int(round(nb * 127.0)) & 0xff)
    return [c(x, n[0]), c(y, n[1]), c(z, n[2]), ((int(u) & 0xffff) << 16) | (int(v) & 0xffff)]

def norm(a):
    l = math.sqrt(sum(t * t for t in a)) or 1.0
    return [t / l for t in a]

def cross(a, b): return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
def sub(a, b): return [a[i]-b[i] for i in range(3)]

def poly_words(rng, verts, share, fn, last, opts):
    # verts: the new vertices (x, y, z, n, u, v); share: h0 bits 0-3 (reused slots); fn face normal
    quad = opts.get('quad', True)
    h0 = share | (0x40 if quad else 0)
    smooth = 0x8 if opts.get('smooth', True) else 0
    dbl = 0x10 if opts.get('dbl', False) else 0
    fl = 0x2 | smooth | dbl | (0x4 if last else 0) | 0x40
    h = [h0,
         ((int(round(fn[0] * 4194304.0)) & 0xffffff) << 8) | fl,
         ((int(round(fn[1] * 4194304.0)) & 0xffffff) << 8) | 0,
         ((int(round(fn[2] * 4194304.0)) & 0xffffff) << 8) | (opts.get('tw', 3) << 3) | opts.get('th', 3),
         (opts.get('col', 0x808080) << 8) | (rng.randrange(32)),
         (16384 << 8) | rng.randrange(32),
         0]
    h6 = 0x800000 if opts.get('opaque', True) else ((opts.get('trans', 16) & 0x3f) << 18)
    if opts.get('tex', True): h6 |= 0x400 | (rng.randrange(7) << 7)
    if not opts.get('lit', True): h6 |= 0x10000
    h[6] = h6
    w = list(h)
    for (x, y, z, n, u, v) in verts: w += vtx(x, y, z, n, u, v)
    return w

def put_model(words):
    a = vp[0]
    vrom[a:a + len(words)] = np.array(words, dtype=np.uint32)
    vp[0] += len(words) + 4
    return a

def box_polys(rng, cx, cy, cz, sx, sy, sz, opts):
    # a box: a strip of four side quads (each reusing two vertices of the last), then top and bottom
    out = []
    corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    ring = [(cx + sx * a, cz + sz * b) for a, b in corners] + [(cx + sx * corners[0][0], cz + sz * corners[0][1])]
    for k in range(4):
        x0, z0 = ring[k]; x1, z1 = ring[k + 1]
        fn = norm(cross(sub([x1, cy, z1], [x0, cy, z0]), [0, 1, 0]))
        if k == 0:
            vs = [(x0, cy - sy, z0, fn, 0, 0), (x0, cy + sy, z0, fn, 0, 255), (x1, cy + sy, z1, fn, 255, 255), (x1, cy - sy, z1, fn, 255, 0)]
            out.append((vs, 0, fn))
        else:
            # reuse slots 2 (x0 top) and 3 (x0 bottom) of the last quad
            vs = [(x1, cy + sy, z1, fn, 255, 255), (x1, cy - sy, z1, fn, 255, 0)]
            out.append((vs, 0xC, fn))
    for sgn in (1, -1):
        fn = [0, sgn, 0]
        vs = [(cx + sx * a, cy + sgn * sy, cz + sz * b * sgn, fn, 128 * (a + 1), 128 * (b + 1)) for a, b in corners]
        out.append((vs, 0, fn))
    return out

def make_model(rng, polys, opts_f):
    words = []
    for i, (vs, share, fn) in enumerate(polys):
        words += poly_words(rng, vs, share, fn, i == len(polys) - 1, opts_f(i))
    return put_model(words)

def person(rng, s):
    # torso, head, legs: three boxes, 18 quads
    p = []
    p += box_polys(rng, 0, 1.1 * s, 0, 0.25 * s, 0.35 * s, 0.15 * s, {})
    p += box_polys(rng, 0, 1.6 * s, 0, 0.12 * s, 0.13 * s, 0.12 * s, {})
    return p

def terrain(rng, nx, nz, dx, dz, bump):
    # nz strips of nx quads along x, each strip's quads reusing two vertices
    p = []
    for j in range(nz):
        z0, z1 = -j * dz, -(j + 1) * dz
        for i in range(nx):
            x0, x1 = (i - nx / 2) * dx, (i + 1 - nx / 2) * dx
            y = lambda x, z: bump * math.sin(0.37 * x + 0.11 * z) * math.cos(0.21 * z)
            fn = norm([-(y(x1, z0) - y(x0, z0)) / dx, 1.0, (y(x0, z1) - y(x0, z0)) / dz])
            if i == 0:
                vs = [(x0, y(x0, z0), z0, fn, 0, 0), (x0, y(x0, z1), z1, fn, 0, 255), (x1, y(x1, z1), z1, fn, 255, 255), (x1, y(x1, z0), z0, fn, 255, 0)]
                p.append((vs, 0, fn))
            else:
                vs = [(x1, y(x1, z1), z1, fn, 255, 255), (x1, y(x1, z0), z0, fn, 255, 0)]
                p.append((vs, 0xC, fn))
    return p

rng0 = random.Random(SEED)
def std_opts(rng, tex_p=0.8, dbl_p=0.03, trans_p=0.04, unlit_p=0.05):
    def f(i):
        return {'tex': rng.random() < tex_p, 'dbl': rng.random() < dbl_p, 'opaque': rng.random() >= trans_p,
                'lit': rng.random() >= unlit_p, 'tw': rng.randrange(6), 'th': rng.randrange(6),
                'col': rng.randrange(1 << 24), 'smooth': rng.random() < 0.8}
    return f

people = [make_model(rng0, person(rng0, rng0.uniform(0.8, 1.1)), std_opts(rng0)) for _ in range(16)]
banners = [make_model(rng0, box_polys(rng0, 0, 1.5, 0, 2.0, 0.6, 0.05, {}), std_opts(rng0, dbl_p=0.3)) for _ in range(6)]
snowbits = [make_model(rng0, box_polys(rng0, 0, 0.2, 0, rng0.uniform(0.2, 1.5), 0.2, rng0.uniform(0.2, 1.5), {})[:3],
                       std_opts(rng0, tex_p=0.5, trans_p=0.3)) for _ in range(10)]
roads = [make_model(rng0, terrain(rng0, rng0.choice([8, 12, 16]), rng0.choice([2, 3, 4]), 4.0, 6.0, 0.6), std_opts(rng0, tex_p=0.95, dbl_p=0, trans_p=0))
         for _ in range(12)]
cars = [make_model(rng0, sum((box_polys(rng0, rng0.uniform(-0.5, 0.5), rng0.uniform(0.3, 1.0), rng0.uniform(-1.5, 1.5),
                                        rng0.uniform(0.3, 0.9), rng0.uniform(0.2, 0.5), rng0.uniform(0.3, 1.2), {}) for _ in range(6)), []),
                   std_opts(rng0, tex_p=0.9)) for _ in range(6)]
trees = [make_model(rng0, sum((box_polys(rng0, 0, 1 + 1.5 * k, 0, 1.5 - 0.4 * k, 0.8, 1.5 - 0.4 * k, {}) for k in range(3)), []),
                    std_opts(rng0, tex_p=1.0, trans_p=0.2)) for _ in range(6)]
VROM_END = vp[0]

# ---------------------------------------------------------------- frames (culling RAM)
def frame(fi):
    rng = random.Random(SEED * 7919 + fi)
    lo = np.zeros(0x100000, dtype=np.uint32)
    hi = np.zeros(0x40000, dtype=np.uint32)
    poly = np.zeros(0x100000, dtype=np.uint32)
    MB = 0x80000
    nm = [1]
    def mat(R, t):
        k = nm[0]; nm[0] += 1
        assert k < 0xfff
        w = [t[0], t[1], t[2], R[0][0], R[1][0], R[2][0], R[0][1], R[1][1], R[2][1], R[0][2], R[1][2], R[2][2]]
        lo[MB + 12 * k: MB + 12 * k + 12] = [fb(x) for x in w]
        return k
    # matrix 0: the coordinate matrix (rows (0 1 0) (0 0 1) (-1 0 0)), so the model's cm is the identity
    lo[MB:MB + 12] = [fb(x) for x in [0, 0, 0, 0, 0, -1, 1, 0, 0, 0, 1, 0]]
    ap = [0x1000]
    def alloc(n):
        a = ap[0]; ap[0] += n; return a
    def r16(R):
        e = max(0, int(math.ceil(math.log2(max(R, 1.0)))))
        return (e << 10)
    def node(matrix=None, trans=None, child=0, sib=0, R=4.0):
        a = alloc(10)
        w0, w3 = 0, (0x7f << 12)
        w = [0] * 10
        if trans is not None:
            w0 |= 0x10; w[4], w[5], w[6] = fb(trans[0]), fb(trans[1]), fb(trans[2])
        elif matrix is not None: w3 |= matrix
        w[0], w[3], w[7], w[8], w[9] = w0, w3, child, sib, r16(R)
        lo[a:a + 10] = w
        return a
    def plist(entries):
        a = alloc(len(entries) + 1)
        for i, e in enumerate(entries):
            lo[a + i] = e | (0x02000000 if i == len(entries) - 1 else 0)
        return a
    def yaw(th):
        c, s = math.cos(th), math.sin(th)
        return [[c, 0, -s], [0, 1, 0], [s, 0, c]]
    groups = []
    cam_yaw = rng.uniform(-0.2, 0.2)
    if KIND == 'snow':
        # spectators in groups along the road: a group node (yaw, position) and a list of people (translation nodes)
        ngr = rng.randint(300, 360)
        for g in range(ngr):
            d = rng.uniform(12, 650) ** 1.0
            ang = rng.uniform(-0.75, 0.75)
            gm = mat(yaw(rng.uniform(0, 6.28)), [d * math.sin(ang), -2.5 + rng.uniform(-1, 3), -d * math.cos(ang)])
            ppl = []
            for k in range(rng.randint(3, 9)):
                ppl.append(node(trans=[rng.uniform(-3, 3), 0, rng.uniform(-2, 2)], child=0x01000000 | rng.choice(people), R=2.0))
            if rng.random() < 0.3:
                ppl.append(node(matrix=mat(yaw(rng.uniform(0, 6.28)), [0, 0, -3]), child=0x01000000 | rng.choice(banners), R=3.0))
            groups.append(node(matrix=gm, child=0x04000000 | plist(ppl), R=12.0))
        # snow detail and trees: one node each with its own matrix
        for k in range(rng.randint(900, 1100)):
            d = rng.uniform(5, 500); ang = rng.uniform(-0.9, 0.9)
            m = mat(yaw(rng.uniform(0, 6.28)), [d * math.sin(ang), -3 + rng.uniform(-0.5, 0.5), -d * math.cos(ang)])
            groups.append(node(matrix=m, child=0x01000000 | rng.choice(snowbits + snowbits + trees), R=3.0))
        for k in range(rng.randint(40, 60)):
            d = 8 + 24 * k * rng.uniform(0.9, 1.1)
            m = mat(yaw(rng.uniform(-0.1, 0.1)), [rng.uniform(-3, 3), -3.2, -d])
            groups.append(node(matrix=m, child=0x01000000 | rng.choice(roads), R=40.0))
    else:
        # a race: cars (a node per car, four sub-nodes of parts), road chunks, trackside objects
        for c in range(rng.randint(30, 40)):
            d = rng.uniform(8, 300); ang = rng.uniform(-0.4, 0.4)
            m = mat(yaw(rng.uniform(-0.3, 0.3)), [d * math.sin(ang), -2.5, -d * math.cos(ang)])
            parts = [node(matrix=mat(yaw(rng.uniform(0, 0.1)), [rng.uniform(-0.5, 0.5), 0, rng.uniform(-1, 1)]),
                          child=0x01000000 | rng.choice(cars), R=4.0) for _ in range(4)]
            groups.append(node(matrix=m, child=0x04000000 | plist(parts), R=6.0))
        for k in range(rng.randint(140, 170)):
            d = 6 + 10 * k * rng.uniform(0.9, 1.1)
            m = mat(yaw(rng.uniform(-0.3, 0.3)), [rng.uniform(-6, 6), -3.2, -d])
            groups.append(node(matrix=m, child=0x01000000 | rng.choice(roads), R=40.0))
        for k in range(rng.randint(500, 650)):
            d = rng.uniform(10, 600); ang = rng.uniform(-0.9, 0.9)
            m = mat(yaw(rng.uniform(0, 6.28)), [d * math.sin(ang), -3, -d * math.cos(ang)])
            groups.append(node(matrix=m, child=0x01000000 | rng.choice(trees + banners + people), R=6.0))
    rng.shuffle(groups)
    # lists of at most 64 entries under the camera node (the walker's lists: depth 2 here)
    lists = []
    for i in range(0, len(groups), 64):
        lists.append(node(matrix=mat(yaw(0), [0, 0, 0]), child=0x04000000 | plist(groups[i:i + 64]), R=4000.0))
    top = plist(lists)
    cam = node(matrix=mat(yaw(cam_yaw), [0, -0.5, 0]), child=0x04000000 | top, R=4000.0)
    # the viewport at 0x800000 (culling RAM hi, word 0)
    v = [0] * 0x30
    v[0] = 0; v[1] = 0x01000000; v[2] = cam
    v[3] = fb(1.0)
    L = norm([0.3, 0.8, 0.5])
    v[4], v[5], v[6], v[7] = fb(L[0]), fb(L[1]), fb(L[2]), fb(0.8)
    v[8], v[9], v[10], v[11] = fb(0.866), fb(0.866), fb(0.5), fb(0.5)
    s, c = 0.5, 0.866
    v[12], v[13], v[14], v[15], v[16], v[17], v[18], v[19] = fb(s), fb(-c), fb(s), fb(-c), fb(s), fb(c), fb(s), fb(c)
    v[20] = ((384 * 4) << 16) | (496 * 4)
    v[22] = MB
    v[0x17] = 0
    v[26] = 0
    v[36] = 0x40 << 8
    hi[0:0x30] = v
    return lo, hi, poly

for fi in range(NF):
    lo, hi, poly = frame(fi)
    with gzip.open(os.path.join(OUT, 'f%05d.gz' % fi), 'wb', compresslevel=1) as f:
        f.write(lo.astype('<u4').tobytes()); f.write(hi.astype('<u4').tobytes()); f.write(poly.astype('<u4').tobytes())
vrom[:VROM_END].astype('<u4').tofile(os.path.join(OUT, 'vrom.bin'))
print('wrote', NF, 'frames, VROM words', VROM_END - 0x100000)
