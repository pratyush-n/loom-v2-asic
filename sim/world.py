"""Pin-level world: resolves LOOM + bus-functional models (BFMs) every 60 MHz cycle."""
from loom import Loom, NPINS

class World:
    def __init__(self, loom, pull=None):
        self.loom = loom; self.bfms = []; self.cycle = 0
        self.pull = [1] * NPINS
        for p, v in (pull or {}).items(): self.pull[p] = v
        self.resolved = list(self.pull)
        self.contention = []
        self.trace_pins = []; self.trace = {}

    def add(self, *bfms):
        self.bfms.extend(bfms); return self

    def resolve(self):
        drv = [[] for _ in range(NPINS)]
        for p, (oe, v) in self.loom.drives().items():
            if oe: drv[p].append(v)
        for b in self.bfms:
            for p, (oe, v) in b.drives().items():
                if oe: drv[p].append(v)
        res = []
        for p in range(NPINS):
            d = drv[p]
            if 0 in d and 1 in d:
                self.contention.append((self.cycle, p))
            res.append(0 if 0 in d else (1 if 1 in d else self.pull[p]))
        return res

    def step(self):
        res = self.resolve(); self.resolved = res
        for p in self.trace_pins:
            self.trace.setdefault(p, []).append(res[p])
        for b in self.bfms: b.step(res, self.cycle)
        self.loom.step(res)
        self.cycle += 1

    def run(self, n, until=None):
        for _ in range(n):
            self.step()
            if until and until():
                return True
        return False

class BFM:
    def __init__(self): self.out = {}
    def drives(self): return self.out
    def od(self, pin, level):            # open-drain helper: drive low or release
        if level: self.out.pop(pin, None)
        else: self.out[pin] = (1, 0)
    def pp(self, pin, level): self.out[pin] = (1, level)
