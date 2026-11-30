# Regenerates docs/src/assets/logo.svg and favicon.ico: python3 docs/make_logo.py
# Logo: an isometric mesh cube standing on a LiDAR-style point cloud, with a
# trajectory sweeping around it (Turbo colors, as in the renderer).
import math, random, struct, zlib, sys

def turbo(t):
    # polynomial approximation of Google's Turbo colormap
    t = min(max(t, 0.0), 1.0)
    r = 0.13572138 + t*(4.61539260 + t*(-42.66032258 + t*(132.13108234 + t*(-152.94239396 + t*59.28637943))))
    g = 0.09140261 + t*(2.19418839 + t*(4.84296658 + t*(-14.18503333 + t*(4.27729857 + t*2.82956604))))
    b = 0.10667330 + t*(12.64194608 + t*(-60.58204836 + t*(110.36276771 + t*(-89.90310912 + t*27.34824973))))
    return tuple(int(round(255*min(max(c, 0), 1))) for c in (r, g, b))

def hexc(c): return '#%02x%02x%02x' % c

# geometry in a 128×128 box
top   = [(64, 22), (92, 38), (64, 54), (36, 38)]
left  = [(36, 38), (64, 54), (64, 86), (36, 70)]
right = [(64, 54), (92, 38), (92, 70), (64, 86)]
faces = [(left, (201, 128, 63)), (right, (168, 99, 43)), (top, (240, 172, 104))]

def bez(p0, p1, p2, p3, n=60):
    out = []
    for i in range(n + 1):
        t = i / n; u = 1 - t
        out.append((u**3*p0[0] + 3*u*u*t*p1[0] + 3*u*t*t*p2[0] + t**3*p3[0],
                    u**3*p0[1] + 3*u*u*t*p1[1] + 3*u*t*t*p2[1] + t**3*p3[1]))
    return out
P0, P1, P2, P3 = (10, 76), (22, 124), (106, 124), (118, 70)
curve = bez(P0, P1, P2, P3)

def inside(poly, x, y):
    c = False; n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c

# point cloud: jittered isometric lattice on a ground rhombus, colored by height
random.seed(4)
ground = [(64, 56), (124, 86), (64, 116), (4, 86)]
dots = []
for i in range(-14, 15):
    for j in range(-14, 15):
        x = 64 + (i - j) * 4.3 + random.uniform(-1, 1)
        y = 86 + (i + j) * 2.15 + random.uniform(-0.6, 0.6)
        if not inside(ground, x, y) or any(inside(f, x, y) for f, _ in faces):
            continue
        h = 0.5 + 0.5 * math.sin(x / 13) * math.cos(y / 9)        # gentle terrain
        dots.append((x, y - 3 * h, h))

def svg():
    o = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 128 128" width="128" height="128">',
         '<title>SpatialRender.jl</title>',
         '<defs><linearGradient id="traj" gradientUnits="userSpaceOnUse" x1="10" y1="0" x2="118" y2="0">']
    for k in range(6):
        o.append('<stop offset="%.2f" stop-color="%s"/>' % (k / 5, hexc(turbo(0.1 + 0.85 * k / 5))))
    o.append('</linearGradient></defs>')
    for x, y, h in dots:
        o.append('<circle cx="%.1f" cy="%.1f" r="1.5" fill="%s"/>' % (x, y, hexc(turbo(0.15 + 0.55 * h))))
    for f, c in faces:
        o.append('<polygon points="%s" fill="%s" stroke="#5a3a1c" stroke-width="1" stroke-linejoin="round"/>'
                 % (' '.join('%g,%g' % p for p in f), hexc(c)))
    o.append('<path d="M%g %g C%g %g, %g %g, %g %g" fill="none" stroke="url(#traj)" stroke-width="5" stroke-linecap="round"/>'
             % (*P0, *P1, *P2, *P3))
    o.append('</svg>')
    return '\n'.join(o) + '\n'

# ---- raster favicon (simplified: no point cloud) ----
def seg_dist(px, py, a, b):
    ax, ay = a; bx, by = b; dx, dy = bx - ax, by - ay
    t = max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)

def raster(size, ss=6):
    img = []
    s = 128 / size
    for row in range(size):
        line = []
        for col in range(size):
            acc = [0, 0, 0, 0]
            for sy in range(ss):
                for sx in range(ss):
                    x = (col + (sx + 0.5) / ss) * s; y = (row + (sy + 0.5) / ss) * s
                    c = None
                    for f, fc in faces:
                        if inside(f, x, y): c = fc
                    # trajectory on top (thicker at small sizes so it stays visible)
                    w = 5 if size >= 48 else 9
                    for k in range(len(curve) - 1):
                        if seg_dist(x, y, curve[k], curve[k + 1]) <= w / 2:
                            c = turbo(0.1 + 0.85 * (x - 10) / 108); break
                    if c is not None:
                        acc[0] += c[0]; acc[1] += c[1]; acc[2] += c[2]; acc[3] += 255
            n = ss * ss; a = acc[3] / n
            line.append((tuple(int(v / (acc[3] / 255)) if acc[3] else 0 for v in acc[:3])) + (int(a),))
        img.append(line)
    return img

def png(img):
    h, w = len(img), len(img[0])
    raw = b''.join(b'\x00' + bytes(v for px in r for v in px) for r in img)
    chunk = lambda t, d: struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 6, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))

def ico(sizes):
    pngs = [png(raster(s)) for s in sizes]
    out = struct.pack('<HHH', 0, 1, len(pngs)); off = 6 + 16 * len(pngs)
    for s, p in zip(sizes, pngs):
        out += struct.pack('<BBBBHHII', s % 256, s % 256, 0, 0, 1, 32, len(p), off); off += len(p)
    return out + b''.join(pngs), pngs

out = sys.argv[1] if len(sys.argv) > 1 else "docs/src/assets"
open(out + '/logo.svg', 'w').write(svg())
data, pngs = ico([16, 32, 48])
open(out + '/favicon.ico', 'wb').write(data)


print(len(dots), 'dots;', len(data), 'bytes ico')
