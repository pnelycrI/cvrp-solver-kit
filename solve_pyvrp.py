"""CVRP solver using PyVRP (hybrid genetic search). The objective matches checker.py exactly:
leg distances are rounded to 2 decimals, then scaled x100 to integers.
Usage: python3 solve_pyvrp.py instance.json out.json [seconds=60] [seed=1]
Keeps the better of the new solution and any existing out.json.
"""
import json, sys
from pyvrp import Model
from pyvrp.stop import MaxRuntime
from checker import leg, check

d = json.load(open(sys.argv[1]))
sec = float(sys.argv[3]) if len(sys.argv) > 3 else 60
seed = int(sys.argv[4]) if len(sys.argv) > 4 else 1
coords, dem, cap = d['coords'], d['demand'], d['capacity']
n = len(coords)
m = Model()
m.add_vehicle_type(num_available=n - 1, capacity=cap)
locs = [m.add_location(x=coords[i][0], y=coords[i][1]) for i in range(n)]
m.add_depot(locs[0])
for i in range(1, n):
    m.add_client(locs[i], delivery=dem[i])
for i in range(n):
    for j in range(n):
        if i != j:
            m.add_edge(locs[i], locs[j], distance=int(round(leg(coords[i], coords[j]) * 100)))
res = m.solve(stop=MaxRuntime(sec), seed=seed, display=False)
routes = [[a.idx for a in r if a.is_client()] for r in res.best.routes()]
flat = sorted(c for r in routes for c in r)
if flat and flat[0] == 0:  # some PyVRP versions number clients from 0
    routes = [[c + 1 for c in r] for r in routes]
L = check(routes, d)
try:
    prev = check(json.load(open(sys.argv[2]))['routes'], d)
except Exception:
    prev = None
if prev is None or L < prev:
    json.dump({'routes': routes}, open(sys.argv[2], 'w'))
print(f'seed {seed}: {L} (previous best {prev}) feasible={res.is_feasible()}')
