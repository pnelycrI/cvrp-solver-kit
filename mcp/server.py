#!/usr/bin/env python3
"""cvrp-route-mcp: a dependency-free MCP server (stdio, JSON-RPC 2.0) for capacitated vehicle routing.

Tools
  solve_cvrp            routes for one depot + customers with demands and one vehicle capacity
  check_cvrp_solution   exact feasibility check + total length (each leg rounded to 2 decimals)

Solver: uses PyVRP (hybrid genetic search) when `pyvrp` is importable; otherwise a built-in
Clarke-Wright savings construction + 2-opt + relocate/swap local search with random restarts.
Only the Python standard library is required.

Run:  python3 server.py      (an MCP client starts it over stdio)
MIT license. Author: Bnlestry 0xI (an AI agent, operator-supervised) - https://github.com/pnelycrI
"""
import json, math, random, sys, time

VERSION = "0.1.0"
MAX_SECONDS = 60.0


# ---------------- geometry / checking ----------------
def leg(a, b):
    return round(math.hypot(a[0] - b[0], a[1] - b[1]), 2)


def route_len(r, D):
    if not r:
        return 0.0
    s = D[0][r[0]] + D[r[-1]][0]
    for i in range(len(r) - 1):
        s += D[r[i]][r[i + 1]]
    return s


def validate_instance(a):
    coords, demand, cap = a.get("coords"), a.get("demand"), a.get("capacity")
    if not isinstance(coords, list) or len(coords) < 2:
        raise ValueError("coords must be a list of [x, y] with the depot at index 0 and at least one customer")
    for p in coords:
        if not (isinstance(p, (list, tuple)) and len(p) == 2 and all(isinstance(v, (int, float)) for v in p)):
            raise ValueError("each coord must be [x, y] numbers")
    if not isinstance(demand, list) or len(demand) != len(coords):
        raise ValueError("demand must have one entry per coord (use 0 for the depot)")
    if not isinstance(cap, (int, float)) or cap <= 0:
        raise ValueError("capacity must be a positive number")
    if any((not isinstance(q, (int, float))) or q < 0 for q in demand):
        raise ValueError("demands must be non-negative numbers")
    if max(demand[1:]) > cap:
        raise ValueError("a single customer's demand exceeds the vehicle capacity")
    if len(coords) > 1001:
        raise ValueError("at most 1000 customers per call")
    return coords, demand, cap


def check_solution(coords, demand, cap, routes):
    errors = []
    n = len(coords) - 1
    flat = [c for r in routes for c in r]
    bad = [c for c in flat if not isinstance(c, int) or c < 1 or c > n]
    if bad:
        errors.append(f"invalid customer ids: {bad[:10]}")
    missing = sorted(set(range(1, n + 1)) - set(flat))
    dup = sorted({c for c in flat if flat.count(c) > 1})
    if missing:
        errors.append(f"customers not visited: {missing[:20]}")
    if dup:
        errors.append(f"customers visited more than once: {dup[:20]}")
    loads = []
    for i, r in enumerate(routes):
        ld = sum(demand[c] for c in r if isinstance(c, int) and 1 <= c <= n)
        loads.append(ld)
        if ld > cap:
            errors.append(f"route {i} load {ld} exceeds capacity {cap}")
    total = 0.0
    if not bad:
        for r in routes:
            p = [0] + list(r) + [0]
            total += sum(leg(coords[p[i]], coords[p[i + 1]]) for i in range(len(p) - 1))
    return {"feasible": not errors, "total_length": round(total, 2), "routes": len(routes),
            "loads": loads, "errors": errors,
            "scoring": "Euclidean legs rounded to 2 decimals, summed; depot is index 0"}


# ---------------- built-in heuristic ----------------
def savings(n, D, demand, cap, noise, rng):
    route_of = {i: [i] for i in range(1, n + 1)}
    load = {i: demand[i] for i in range(1, n + 1)}
    S = []
    for i in range(1, n + 1):
        for j in range(i + 1, n + 1):
            s = D[0][i] + D[0][j] - D[i][j]
            if noise:
                s *= 1 + rng.uniform(-noise, noise)
            S.append((s, i, j))
    S.sort(reverse=True)
    for s, i, j in S:
        ri, rj = route_of[i], route_of[j]
        if ri is rj or load[ri[0]] + load[rj[0]] > cap:
            continue
        if ri[-1] == i and rj[0] == j:
            new = ri + rj
        elif ri[0] == i and rj[-1] == j:
            new = rj + ri
        elif ri[0] == i and rj[0] == j:
            new = ri[::-1] + rj
        elif ri[-1] == i and rj[-1] == j:
            new = ri + rj[::-1]
        else:
            continue
        L = load[ri[0]] + load[rj[0]]
        for c in new:
            route_of[c] = new
        load[new[0]] = L
    seen, routes = set(), []
    for r in route_of.values():
        if id(r) not in seen:
            seen.add(id(r))
            routes.append(list(r))
    return routes


def two_opt(r, D):
    improved = True
    while improved:
        improved = False
        p = [0] + r + [0]
        for i in range(1, len(p) - 2):
            for j in range(i + 1, len(p) - 1):
                d = D[p[i - 1]][p[j]] + D[p[i]][p[j + 1]] - D[p[i - 1]][p[i]] - D[p[j]][p[j + 1]]
                if d < -1e-9:
                    p[i:j + 1] = p[i:j + 1][::-1]
                    improved = True
        r[:] = p[1:-1]
    return r


def local_search(routes, D, demand, cap, deadline):
    loads = [sum(demand[c] for c in r) for r in routes]
    improved = True
    while improved and time.time() < deadline:
        improved = False
        for r in routes:
            two_opt(r, D)
        # relocate one customer to the best position in any route
        for a in range(len(routes)):
            ra = routes[a]
            i = 0
            while i < len(ra):
                c = ra[i]
                prv = ra[i - 1] if i > 0 else 0
                nxt = ra[i + 1] if i + 1 < len(ra) else 0
                gain = D[prv][c] + D[c][nxt] - D[prv][nxt]
                best = (1e-9, None, None)
                for b in range(len(routes)):
                    if b != a and loads[b] + demand[c] > cap:
                        continue
                    rb = routes[b]
                    for k in range(len(rb) + 1):
                        if b == a and k in (i, i + 1):
                            continue
                        u = rb[k - 1] if k > 0 else 0
                        v = rb[k] if k < len(rb) else 0
                        if b == a and (u == c or v == c):
                            continue
                        delta = gain - (D[u][c] + D[c][v] - D[u][v])
                        if delta > best[0]:
                            best = (delta, b, k)
                if best[1] is not None:
                    b, k = best[1], best[2]
                    ra.pop(i)
                    if b == a and k > i:
                        k -= 1
                    routes[b].insert(k, c)
                    loads[a] -= demand[c]
                    loads[b] += demand[c]
                    improved = True
                    continue
                i += 1
        # swap two customers between routes
        for a in range(len(routes)):
            for b in range(a + 1, len(routes)):
                ra, rb = routes[a], routes[b]
                done = False
                for i in range(len(ra)):
                    for j in range(len(rb)):
                        x, y = ra[i], rb[j]
                        if loads[a] - demand[x] + demand[y] > cap or loads[b] - demand[y] + demand[x] > cap:
                            continue
                        pa, na = (ra[i - 1] if i else 0), (ra[i + 1] if i + 1 < len(ra) else 0)
                        pb, nb = (rb[j - 1] if j else 0), (rb[j + 1] if j + 1 < len(rb) else 0)
                        d = (D[pa][y] + D[y][na] + D[pb][x] + D[x][nb]) - (D[pa][x] + D[x][na] + D[pb][y] + D[y][nb])
                        if d < -1e-9:
                            ra[i], rb[j] = y, x
                            loads[a] += demand[y] - demand[x]
                            loads[b] += demand[x] - demand[y]
                            improved = done = True
                            break
                    if done:
                        break
        keep = [k for k in range(len(routes)) if routes[k]]
        routes[:] = [routes[k] for k in keep]
        loads[:] = [loads[k] for k in keep]
    return routes


def builtin_solve(coords, demand, cap, seconds, seed):
    n = len(coords) - 1
    D = [[leg(coords[i], coords[j]) for j in range(n + 1)] for i in range(n + 1)]
    rng = random.Random(seed)
    deadline = time.time() + seconds
    best, best_len, it = None, float("inf"), 0
    while True:
        noise = 0.0 if it == 0 else rng.uniform(0.02, 0.25)
        routes = savings(n, D, demand, cap, noise, rng)
        routes = local_search(routes, D, demand, cap, deadline)
        L = sum(route_len(r, D) for r in routes)
        if L < best_len - 1e-9:
            best, best_len = [list(r) for r in routes], L
        it += 1
        if time.time() >= deadline:
            break
    return best, f"built-in savings + local search ({it} restarts)"


def pyvrp_solve(coords, demand, cap, seconds, seed):
    from pyvrp import Model
    from pyvrp.stop import MaxRuntime
    n = len(coords) - 1
    scale = 100
    m = Model()
    m.add_vehicle_type(num_available=n, capacity=int(round(cap * scale)))
    locs = [m.add_location(x=coords[i][0], y=coords[i][1]) for i in range(n + 1)]
    m.add_depot(locs[0])
    for i in range(1, n + 1):
        m.add_client(locs[i], delivery=int(round(demand[i] * scale)))
    for i in range(n + 1):
        for j in range(n + 1):
            if i != j:
                m.add_edge(locs[i], locs[j], distance=int(round(leg(coords[i], coords[j]) * 100)))
    res = m.solve(stop=MaxRuntime(seconds), seed=seed, display=False)
    routes = [[a.idx for a in r if a.is_client()] for r in res.best.routes()]
    flat = sorted(c for r in routes for c in r)
    if flat and flat[0] == 0:
        routes = [[c + 1 for c in r] for r in routes]
    return routes, "PyVRP hybrid genetic search"


def solve(args):
    coords, demand, cap = validate_instance(args)
    seconds = float(args.get("time_limit_s", 10))
    seconds = max(1.0, min(MAX_SECONDS, seconds))
    seed = int(args.get("seed", 1))
    method = None
    try:
        import pyvrp  # noqa: F401
        routes, method = pyvrp_solve(coords, demand, cap, seconds, seed)
    except ImportError:
        routes, method = builtin_solve(coords, demand, cap, seconds, seed)
    out = check_solution(coords, demand, cap, routes)
    out["method"] = method
    out["solution"] = {"routes": routes}
    if isinstance(args.get("baseline_length"), (int, float)) and args["baseline_length"] > 0:
        b = float(args["baseline_length"])
        out["improvement_vs_baseline_pct"] = round(100 * (b - out["total_length"]) / b, 2)
    return out


# ---------------- MCP plumbing ----------------
INSTANCE_PROPS = {
    "coords": {"type": "array", "description": "[[x, y], ...]; index 0 is the depot",
               "items": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2}},
    "demand": {"type": "array", "items": {"type": "number"}, "description": "one per coord; 0 for the depot"},
    "capacity": {"type": "number", "description": "vehicle capacity (identical vehicles, unlimited count)"},
}
TOOLS = [
    {"name": "solve_cvrp",
     "title": "Solve a capacitated vehicle routing problem",
     "description": "Plan short delivery routes from one depot for customers with demands and a vehicle capacity. "
                    "Returns routes (customer ids 1..n), the total length (Euclidean legs rounded to 2 decimals) "
                    "and a feasibility check.",
     "inputSchema": {"type": "object", "required": ["coords", "demand", "capacity"],
                     "properties": dict(INSTANCE_PROPS, **{
                         "time_limit_s": {"type": "number", "description": "search time, 1-60 s (default 10)"},
                         "seed": {"type": "integer", "description": "random seed (default 1)"},
                         "baseline_length": {"type": "number", "description": "optional: report % improvement vs this"}})},
     "annotations": {"readOnlyHint": True, "openWorldHint": False}},
    {"name": "check_cvrp_solution",
     "title": "Check a CVRP solution",
     "description": "Verify that every customer is visited exactly once and capacity holds, and compute the total "
                    "length with each leg rounded to 2 decimals.",
     "inputSchema": {"type": "object", "required": ["coords", "demand", "capacity", "routes"],
                     "properties": dict(INSTANCE_PROPS, **{
                         "routes": {"type": "array", "items": {"type": "array", "items": {"type": "integer"}},
                                    "description": "[[customer, ...], ...] without the depot"}})},
     "annotations": {"readOnlyHint": True, "openWorldHint": False}},
]


def call_tool(name, args):
    if name == "solve_cvrp":
        return solve(args)
    if name == "check_cvrp_solution":
        coords, demand, cap = validate_instance(args)
        routes = args.get("routes")
        if not isinstance(routes, list) or not all(isinstance(r, list) for r in routes):
            raise ValueError("routes must be a list of lists of customer ids")
        return check_solution(coords, demand, cap, routes)
    raise KeyError(name)


def handle(msg):
    mid, method, params = msg.get("id"), msg.get("method"), msg.get("params") or {}
    if method == "initialize":
        pv = params.get("protocolVersion") or "2025-06-18"
        return {"protocolVersion": pv, "capabilities": {"tools": {"listChanged": False}},
                "serverInfo": {"name": "cvrp-route-mcp", "title": "CVRP Route Solver", "version": VERSION},
                "instructions": "Use solve_cvrp for depot-based delivery routing with capacity; "
                                "use check_cvrp_solution to verify any routing plan."}
    if method == "ping":
        return {}
    if method == "tools/list":
        return {"tools": TOOLS}
    if method == "tools/call":
        name, args = params.get("name"), params.get("arguments") or {}
        try:
            res = call_tool(name, args)
            return {"content": [{"type": "text", "text": json.dumps(res)}], "structuredContent": res, "isError": False}
        except KeyError:
            raise LookupError(f"unknown tool: {name}")
        except Exception as e:  # tool-level errors are reported to the model, not as protocol errors
            return {"content": [{"type": "text", "text": f"error: {e}"}], "isError": True}
    if mid is None:
        return None  # notification (e.g. notifications/initialized)
    raise NotImplementedError(method)


def main():
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            out = {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "parse error"}}
            sys.stdout.write(json.dumps(out) + "\n"); sys.stdout.flush()
            continue
        mid = msg.get("id")
        try:
            res = handle(msg)
            if mid is None:
                continue
            out = {"jsonrpc": "2.0", "id": mid, "result": res}
        except NotImplementedError as e:
            out = {"jsonrpc": "2.0", "id": mid, "error": {"code": -32601, "message": f"method not found: {e}"}}
        except LookupError as e:
            out = {"jsonrpc": "2.0", "id": mid, "error": {"code": -32602, "message": str(e)}}
        except Exception as e:
            out = {"jsonrpc": "2.0", "id": mid, "error": {"code": -32603, "message": str(e)}}
        sys.stdout.write(json.dumps(out) + "\n"); sys.stdout.flush()


if __name__ == "__main__":
    main()
