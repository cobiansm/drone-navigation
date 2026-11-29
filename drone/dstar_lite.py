# D* Lite | Koenig & Likhachev (2002), "D* Lite", AAAI | reference planner for benchmark
# Graph: states (row, col, heading) | same actions + costs as model.neighbors
# Search: backward (goal -> start) | keeps g / rhs between calls
# Incremental: only edges touched by newly sensed cells are updated, not a full replan
# New goal or new parameters: search restarts from scratch
import heapq
import math

from .model import DIRS, PlanResult, neighbors

INF = math.inf


class DStarLite:
    full_map = False

    def __init__(self):
        self.goal = None
        self.kmap = None
        self.cost_key = None

    # Heuristic: Chebyshev cells x cheapest move | consistent (each move >= that, turns >= 0)
    def _h(self, a, b):
        return max(abs(a[0] - b[0]), abs(a[1] - b[1])) * min(self.p.t_move, self.p.t_diag)

    def _key(self, s):
        m = min(self.g.get(s, INF), self.rhs.get(s, INF))
        return (m + self._h(self.start, s) + self.km, m)

    def _succ(self, s):
        return neighbors(s, self.kmap, self.p)

    # Predecessors: turns at same cell + the cell behind (same heading)
    def _pred(self, s):
        r, c, h = s
        preds = [(r, c, (h + 1) % 8), (r, c, (h - 1) % 8)]
        dr, dc = DIRS[h]
        if self.kmap.inside((r - dr, c - dc)):
            preds.append((r - dr, c - dc, h))
        return preds

    def _is_goal(self, s):
        return (s[0], s[1]) == self.goal

    def _push(self, s):
        k = self._key(s)
        self.open[s] = k
        heapq.heappush(self.heap, (k, s))

    # UpdateVertex: rhs = best successor | queue if inconsistent
    def _update(self, u):
        if not self._is_goal(u):
            self.rhs[u] = min((cost + self.g.get(v, INF) for v, cost in self._succ(u)), default=INF)
        self.open.pop(u, None)
        if self.g.get(u, INF) != self.rhs.get(u, INF):
            self._push(u)

    # Queue top | lazy deletion: skip stale entries
    def _top(self):
        while self.heap:
            k, u = self.heap[0]
            if self.open.get(u) == k:
                return k, u
            heapq.heappop(self.heap)
        return (INF, INF), None

    # ComputeShortestPath | returns expanded count
    def _compute(self):
        expanded = 0
        while True:
            k_old, u = self._top()
            if u is None:
                break
            if not (k_old < self._key(self.start)
                    or self.rhs.get(self.start, INF) != self.g.get(self.start, INF)):
                break
            heapq.heappop(self.heap)
            del self.open[u]
            expanded += 1
            k_new = self._key(u)
            if k_old < k_new:                                   # outdated key: requeue
                self._push(u)
            elif self.g.get(u, INF) > self.rhs.get(u, INF):     # overconsistent: settle
                self.g[u] = self.rhs[u]
                for s in self._pred(u):
                    self._update(s)
            else:                                               # underconsistent: reset
                self.g[u] = INF
                for s in self._pred(u) + [u]:
                    self._update(s)
        return expanded

    def _reset(self, kmap, start, goal, p):
        self.kmap, self.p, self.goal = kmap, p, tuple(goal)
        self.start = self.last = start
        self.km = 0.0
        self.g, self.rhs, self.open, self.heap = {}, {}, {}, []
        self.cost_key = (p.t_rot, p.t_move, p.t_diag, p.c_unknown)
        for h in range(8):                                      # goal = cell, any heading
            s = (self.goal[0], self.goal[1], h)
            self.rhs[s] = 0.0
            self._push(s)

    # Source states whose outgoing edges depend on `cell`: move into it | diagonal corner
    def _affected(self, cell):
        r, c = cell
        out = []
        for h, (dr, dc) in enumerate(DIRS):
            out.append((r - dr, c - dc, h))
            if dr and dc:
                out.append((r, c - dc, h))
                out.append((r - dr, c, h))
        return [u for u in out if self.kmap.inside(u[:2])]

    # Planner interface | changed: cells sensed since the previous call
    def plan(self, kmap, start, goal, p, changed=()):
        start = tuple(start)
        cost_key = (p.t_rot, p.t_move, p.t_diag, p.c_unknown)
        if self.goal != tuple(goal) or kmap is not self.kmap or cost_key != self.cost_key:
            self._reset(kmap, start, goal, p)
        else:
            self.km += self._h(self.last, start)
            self.last = self.start = start
            for cell in changed:
                for u in self._affected(cell):
                    self._update(u)
        expanded = self._compute()

        if self.rhs.get(start, INF) == INF:
            return PlanResult(None, INF, expanded)
        path, total, s = [start], 0.0, start
        limit = kmap.rows * kmap.cols * 8
        while not self._is_goal(s):                             # follow best successor
            nxt, cost = min(self._succ(s), key=lambda vc: vc[1] + self.g.get(vc[0], INF))
            if cost + self.g.get(nxt, INF) == INF or len(path) > limit:
                return PlanResult(None, INF, expanded)
            s, total = nxt, total + cost
            path.append(s)
        return PlanResult(path, total, expanded)
