"""Print a summary of the detailed-routing DRC markers into the job log.

The cancelled/failed GDS runs left no readable report, so this runs after the
Build GDS step (even when it fails) and prints counts by type, layer and net,
a coarse location histogram, and the first markers in full.
"""
import collections
import glob
import os
import re
import sys

root = sys.argv[1] if len(sys.argv) > 1 else "runs/wokwi"
dirs = sorted(glob.glob(os.path.join(root, "*-openroad-detailedrouting*")))
print("detailed-routing dirs:", dirs)
for d in dirs:
    for dp, _, fs in os.walk(d):
        for f in fs:
            p = os.path.join(dp, f)
            print(f"  {p} ({os.path.getsize(p)} bytes)")

files = []
for d in dirs:
    files += glob.glob(os.path.join(d, "**", "*.drc"), recursive=True)
    files += glob.glob(os.path.join(d, "**", "*drc*.rpt"), recursive=True)
if not files:
    files = glob.glob(os.path.join(root, "**", "*.drc"), recursive=True)
if not files:
    print("no DRC report found")
    sys.exit(0)
path = max(files, key=os.path.getmtime)
print("using", path)
text = open(path, errors="replace").read()

# TritonRoute format:
#   violation type: Short
#       srcs: net:a net:b
#       bbox = ( x1, y1 ) - ( x2, y2 ) on Layer Metal4
pat = re.compile(r"violation type:\s*(?P<t>[^\n]+)\n\s*srcs:\s*(?P<s>[^\n]*)\n"
                 r"(?:[^\n]*\n)*?\s*bbox = \(\s*(?P<x1>[-\d.]+),\s*(?P<y1>[-\d.]+)\s*\) - "
                 r"\(\s*(?P<x2>[-\d.]+),\s*(?P<y2>[-\d.]+)\s*\) on Layer (?P<l>\S+)")
ms = list(pat.finditer(text))
print(f"{len(ms)} markers parsed")
if not ms:
    print(text[:6000])
    sys.exit(0)
by_tl = collections.Counter((m["t"].strip(), m["l"]) for m in ms)
print("by type/layer:", by_tl.most_common(20))
nets = collections.Counter()
for m in ms:
    for s in m["s"].split():
        nets[s] += 1
print("most frequent sources:", nets.most_common(25))
special = sum(1 for m in ms if re.search(r"VPWR|VGND|VDD|VSS", m["s"]))
print(f"markers touching a power net: {special} of {len(ms)}")
grid = collections.Counter()
for m in ms:
    x = (float(m["x1"]) + float(m["x2"])) / 2
    y = (float(m["y1"]) + float(m["y2"])) / 2
    grid[(int(x // 25) * 25, int(y // 25) * 25)] += 1
print("25 um bins (x0, y0): count, top 40:", grid.most_common(40))
xs = collections.Counter(round((float(m["x1"]) + float(m["x2"])) / 2, 1) for m in ms)
print("most common marker x centres:", xs.most_common(25))
print("first 40 markers:")
for m in ms[:40]:
    print(" ", m["t"].strip(), "|", m["s"].strip(), "|", m["x1"], m["y1"], m["x2"], m["y2"], m["l"])
