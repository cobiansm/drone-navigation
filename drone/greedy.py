# Greedy best-first search: always expands the state that looks closest to the goal
# Same state graph and heuristic as A*, but the priority is only h (the cost so far is ignored)
# Fast and usually expands few nodes, but the route is not guaranteed to be the cheapest
import heapq
import math
from itertools import count

from . import astar
from .model import PlanResult, neighbors, path_cost


def greedy(kmap, start, goal, p):
    goal = tuple(goal)

    # previous state (also marks discovered states) | visited (expanded) states
    previous = {start: None}
    visited = set()

    # frontier: heap of (h, cost so far, order, state) | ties: cheaper first, then oldest
    order = count()
    frontier = [(astar.heuristic(start, goal, p), 0.0, next(order), start)]
    expanded = 0
    end = None

    while frontier:
        _, cost, _, node = heapq.heappop(frontier)
        if node in visited:
            continue
        visited.add(node)

        # stop when the goal cell is reached (any heading)
        if node[:2] == goal:
            end = node
            break
        expanded += 1

        # first time a state is discovered its parent is fixed (no cost updates, unlike A*)
        for neighbor, step in neighbors(node, kmap, p):
            if neighbor not in previous:
                previous[neighbor] = node
                heapq.heappush(frontier, (astar.heuristic(neighbor, goal, p), cost + step, next(order), neighbor))

    if end is None:
        return PlanResult(None, math.inf, expanded)

    path = [end]
    while path[-1] != start:
        path.append(previous[path[-1]])
    path.reverse()
    return PlanResult(path, path_cost(path, kmap, p), expanded)
