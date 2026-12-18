'''
astar.py

A* sobre una rejilla booleana (True = transitable), 8-conectividad con
costes 1 y sqrt(2) y heurística octil (diap. 4.1-23/37/45; Hart, Nilsson y
Raphael, 1968). No permite cortar esquinas entre dos celdas bloqueadas.
Pensado para reutilizarse en la práctica A3.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import heapq
import math

import numpy as np

SQRT2 = math.sqrt(2.0)
NEIGHBORS = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))


def octile(a, b):
    dy, dx = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (SQRT2 - 1.0) * min(dx, dy)


def astar(passable, start, goal, max_expansions=400000):
    '''Camino de start a goal como lista de celdas (fila, columna) o None.

    passable: array 2D bool. start, goal: tuplas (fila, columna).
    '''
    rows, cols = passable.shape
    if not (passable[start] and passable[goal]):
        return None
    g = np.full(passable.shape, np.inf)
    parent = {}
    g[start] = 0.0
    heap = [(octile(start, goal), 0.0, start)]
    closed = np.zeros(passable.shape, dtype=bool)
    expansions = 0
    while heap:
        _, gc, cur = heapq.heappop(heap)
        if closed[cur]:
            continue
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            return path[::-1]
        closed[cur] = True
        expansions += 1
        if expansions > max_expansions:
            return None
        r, c = cur
        for dr, dc, cost in NEIGHBORS:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < rows and 0 <= nc < cols):
                continue
            if not passable[nr, nc] or closed[nr, nc]:
                continue
            if dr and dc and not (passable[r, nc] and passable[nr, c]):
                continue
            ng = gc + cost
            if ng < g[nr, nc]:
                g[nr, nc] = ng
                parent[(nr, nc)] = cur
                heapq.heappush(heap, (ng + octile((nr, nc), goal), ng,
                                      (nr, nc)))
    return None


def path_length(path):
    '''Longitud en celdas de un camino de celdas.'''
    total = 0.0
    for a, b in zip(path, path[1:]):
        total += SQRT2 if (a[0] != b[0] and a[1] != b[1]) else 1.0
    return total
