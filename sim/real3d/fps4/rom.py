import re, sys
FIELDS = [('valid', 1), ('div', 1), ('absr', 1), ('lanes', 4), ('aside', 1), ('ra', 7), ('rb', 7),
          ('bsel', 1), ('csel', 2), ('negc', 1), ('bc0', 7), ('bc1', 7), ('post', 2),
          ('dst', 7), ('wrf', 1), ('wbc', 1), ('dstb', 5), ('wside', 1), ('astk', 1), ('dstk', 1), ('tr', 1)]
POS = {}; p = 0
for n, w in FIELDS: POS[n] = (p, w); p += w
def f(w, n): lo, wd = POS[n]; return (w >> lo) & ((1 << wd) - 1)
rom = {}
for m in re.finditer(r"rom\[(\d+)\] = \d+'h([0-9a-f]+);", open(sys.argv[1]).read()): rom[int(m.group(1))] = int(m.group(2), 16)
ents = {}
for m in re.finditer(r"localparam logic \[9:0\] (K_\w+) = 10'd(\d+);", open(sys.argv[2]).read()): ents[int(m.group(2))] = m.group(1)
for e in sorted(ents):
    if ents[e] == 'K_FACE': continue
    a, c, L, Ld, ws = e, 0, -1, -1, set()
    nwait_tail = None
    while True:
        w = rom[a]
        if not f(w, 'valid') and f(w, 'rb') & 1 and f(w,'ra')==0 and True:
            # end word iff valid=0, rb bit
            break
        if f(w, 'valid'):
            L = c
            if f(w, 'div'): Ld = c
            if f(w, 'wrf') and not f(w, 'dstk'): ws.add(f(w, 'dst'))
            c += 1
        else:
            c += f(w, 'ra') + 1
        a += 1
    end = c
    tailw = rom[a - 1]
    tail_is_wait = not f(tailw, 'valid')
    tr = sorted(x for x in ws if 16 <= x <= 19)
    print('%-10s entry %4d end %4d last issue %4d last div %4d tail %2d (wait word %s) end-16 = %4d  writes TR %s' % (ents[e], e, end, L, Ld, end - L - 1, tail_is_wait, end - 16, tr))
# MODEL: TR write cycles
e = [k for k, v in ents.items() if v == 'K_MODEL'][0]
a, c = e, 0
wl = []
while True:
    w = rom[a]
    if not f(w, 'valid') and f(w, 'rb') & 1: break
    if f(w, 'valid'):
        if f(w, 'wrf') and not f(w, 'dstk') and 16 <= f(w, 'dst') <= 19: wl.append((c, c + 14, f(w, 'dst'), f(w, 'lanes'), f(w,'div')))
        c += 1
    else: c += f(w, 'ra') + 1
    a += 1
print('MODEL TR writes (issue, write, dst, lanes, div):', wl, 'end', c)
