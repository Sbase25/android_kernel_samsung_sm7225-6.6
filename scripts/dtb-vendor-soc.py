#!/usr/bin/env python3
"""Give the vendor software of a 4.19 phone the device names it knows.

Upstream device trees call the chip bus /soc@0 and use two cells for an
address; the old Qualcomm trees call it /soc and use one. Paths such as
/dev/block/platform/soc/1d84000.ufshc and thousands of SELinux rules in the
vendor image depend on that. Convert a compiled tree: scripts/dtb-vendor-soc.py in.dtb out.dtb
"""
import struct, sys

RENAME = {'ufs@1d84000': 'ufshc@1d84000'}
be = lambda *v: struct.pack('>%dI' % len(v), *v)
cells = lambda b: list(struct.unpack('>%dI' % (len(b) // 4), b))

class Node:
    def __init__(self, name): self.name, self.props, self.kids = name, [], []
    def get(self, k, d=None): return next((v for n, v in self.props if n == k), d)
    def set(self, k, v):
        for i, (n, _) in enumerate(self.props):
            if n == k: self.props[i] = (k, v); return
        self.props.append((k, v))
    def drop(self, k): self.props = [p for p in self.props if p[0] != k]
    def kid(self, name): return next((c for c in self.kids if c.name == name), None)

def read(d):
    magic, total, ost, oss, orv, ver, lc, cpu, ss, sst = struct.unpack('>10I', d[:40]); assert magic == 0xd00dfeed
    rsv = d[orv:]; n = 0
    while rsv[n:n + 16] != bytes(16): n += 16
    p = ost; stack = []; root = None
    while True:
        t, = struct.unpack('>I', d[p:p + 4]); p += 4
        if t == 1:
            e = d.index(b'\0', p); nd = Node(d[p:e].decode()); p = (e + 4) & ~3
            if stack: stack[-1].kids.append(nd)
            else: root = nd
            stack.append(nd)
        elif t == 2: stack.pop()
        elif t == 3:
            ln, off = struct.unpack('>2I', d[p:p + 8]); p += 8; e = d.index(b'\0', oss + off)
            stack[-1].props.append((d[oss + off:e].decode(), d[p:p + ln])); p = (p + ln + 3) & ~3
        elif t == 9: return root, rsv[:n + 16], cpu

def write(root, rsv, cpu):
    strs = bytearray(); idx = {}; out = bytearray()
    def off(k):
        if k not in idx: idx[k] = len(strs); strs.extend(k.encode() + b'\0')
        return idx[k]
    pad = lambda b: b + bytes(-len(b) % 4)
    def go(n):
        out.extend(be(1) + pad(n.name.encode() + b'\0'))
        for k, v in n.props: out.extend(be(3, len(v), off(k)) + pad(v))
        for c in n.kids: go(c)
        out.extend(be(2))
    go(root); out.extend(be(9)); o1 = 40; o2 = o1 + len(rsv); o3 = o2 + len(out); tot = o3 + len(strs)
    return be(0xd00dfeed, tot, o2, o3, o1, 17, 16, cpu, len(strs), len(out)) + rsv + out + strs

root, rsv, cpu = read(open(sys.argv[1], 'rb').read())
soc = root.kid('soc@0')
if not soc and root.kid('soc'): print('dtsoc: nothing to do'); open(sys.argv[2], 'wb').write(open(sys.argv[1], 'rb').read()); sys.exit()
assert soc and cells(soc.get('#address-cells')) == [2] and cells(soc.get('#size-cells')) == [2]
soc.name = 'soc'; soc.set('#address-cells', be(1)); soc.set('#size-cells', be(1)); soc.set('ranges', be(0, 0, 0, 0xffffffff)); soc.drop('dma-ranges')
regs = rng = 0
for c in soc.kids:
    r = c.get('reg')
    if r is not None:
        v = cells(r); assert len(v) % 4 == 0 and not any(v[0::2]), (c.name, [hex(x) for x in v]); c.set('reg', be(*v[1::2])); regs += 1
    r = c.get('ranges')
    if r:
        na, ns = cells(c.get('#address-cells'))[0], cells(c.get('#size-cells'))[0]; w = na + 2 + ns; v = cells(r); assert len(v) % w == 0, c.name; o = []
        for i in range(0, len(v), w): assert v[i + na] == 0, c.name; o += v[i:i + na] + v[i + na + 1:i + w]
        c.set('ranges', be(*o)); rng += 1
    assert c.get('dma-ranges') is None, c.name
    c.name = RENAME.get(c.name, c.name)
def path(b):
    s = b.decode()
    if s == '/soc@0' or s.startswith('/soc@0/'): s = '/soc' + s[6:]
    for a, z in RENAME.items(): s = s.replace('/' + a, '/' + z)
    return s.encode()
n = 0
for name in ('__symbols__', 'aliases', 'chosen'):
    nd = root.kid(name)
    if nd:
        for i, (k, v) in enumerate(nd.props):
            if v.startswith(b'/soc@0'): nd.props[i] = (k, path(v)); n += 1
open(sys.argv[2], 'wb').write(write(root, rsv, cpu)); print('dtsoc: %d reg, %d ranges, %d paths' % (regs, rng, n))
