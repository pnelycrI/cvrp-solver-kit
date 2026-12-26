"""Exact CVRP checker. Each leg is a Euclidean distance rounded to 2 decimals; the route total is the sum of the rounded legs.
Instance JSON: {"coords": [[x,y], ...] (index 0 = depot), "demand": [0, d1, ...], "capacity": Q}
Solution JSON: {"routes": [[customer, ...], ...]} with customers numbered 1..n.
Usage: python3 checker.py instance.json solution.json
"""
import json, math, sys


def leg(a, b):
    return round(math.hypot(a[0] - b[0], a[1] - b[1]), 2)


def total(routes, coords):
    t = 0.0
    for r in routes:
        p = [0] + r + [0]
        t += sum(leg(coords[p[i]], coords[p[i + 1]]) for i in range(len(p) - 1))
    return round(t, 2)


def check(routes, d):
    n = len(d['coords']) - 1
    seen = sorted(c for r in routes for c in r)
    assert seen == list(range(1, n + 1)), 'every customer must be visited exactly once'
    for r in routes:
        assert sum(d['demand'][c] for c in r) <= d['capacity'], 'route exceeds capacity'
    return total(routes, d['coords'])


if __name__ == '__main__':
    d = json.load(open(sys.argv[1]))
    s = json.load(open(sys.argv[2]))
    L = check(s['routes'], d)
    out = f'feasible, {len(s["routes"])} routes, total length {L}'
    if 'baseline_length' in d:
        b = d['baseline_length']
        out += f' (baseline {b}, improvement {100 * (b - L) / b:.2f}%)'
    print(out)
