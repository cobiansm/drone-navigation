# A* search: finds the cheapest route (turns and moves) to the goal cell, guided by the octile distance
# Octile distance: the time to reach the goal moving diagonally first and then straight, ignoring walls and turns
#
# HOW TO TEST
# -----------
#   py -m unittest tests.test_astar -v
#   py main.py   (select "A*" in the dashboard)
import heapq
import math

from .model import PlanResult, neighbors


# Octile distance in time: diagonals first, then straight
# Admissible + consistent with 8 directions (ignores walls, turns, unknown penalty)
def heuristic(state, goal, p):
    dr = abs(state[0] - goal[0])
    dc = abs(state[1] - goal[1])
    diag = min(dr, dc)
    straight = max(dr, dc) - diag
    return diag * p.t_diag + straight * p.t_move


def a_star(kmap, start, goal, p):
    goal = tuple(goal)

    # g per state | previous state | visited (closed) states
    distances = {start: 0.0}
    previous = {start: None}
    visited = set()

    # frontier: heap of (priority = g + h, state)
    frontier = [(heuristic(start, goal, p), start)]
    expanded = 0
    end = None

    while frontier:
        # remove the state with the lowest priority
        priority, node = heapq.heappop(frontier)

        # skip if already visited (old heap entry)
        if node in visited:
            continue
        visited.add(node)

        # stop when the goal cell is reached (any heading)
        if node[:2] == goal:
            end = node
            break
        expanded += 1

        # explore the actions from the current state
        for neighbor, step in neighbors(node, kmap, p):
            if neighbor in visited:
                continue
            new_cost = distances[node] + step

            # update if a cheaper path is found
            if new_cost < distances.get(neighbor, math.inf):
                distances[neighbor] = new_cost
                previous[neighbor] = node
                heapq.heappush(frontier, (new_cost + heuristic(neighbor, goal, p), neighbor))

    # no path: the goal was never reached
    if end is None:
        return PlanResult(None, math.inf, expanded)

    # rebuild the path going back from the goal state to the start
    path = [end]
    while path[-1] != start:
        path.append(previous[path[-1]])
    path.reverse()

    return PlanResult(path, distances[end], expanded)
