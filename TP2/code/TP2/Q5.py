import networkx as nx
import heapq
import random
import time
import matplotlib.pyplot as plt
import math

# ================================
# Heuristique (distance euclidienne)
# ================================
def heuristic(pos, u, v):
    return math.dist(pos[u], pos[v])


# ================================
# Dijkstra bidirectionnel
# ================================
def bidirectional_dijkstra(graph, start, goal):
    dist_fwd = {node: float('inf') for node in graph}
    dist_bwd = {node: float('inf') for node in graph}

    parent_fwd = {}
    parent_bwd = {}

    dist_fwd[start] = 0
    dist_bwd[goal] = 0

    pq_fwd = [(0, start)]
    pq_bwd = [(0, goal)]

    visited_fwd = set()
    visited_bwd = set()

    meeting_node = None
    best = float('inf')

    while pq_fwd and pq_bwd:
        # Forward
        if pq_fwd:
            d, u = heapq.heappop(pq_fwd)
            if u not in visited_fwd:
                visited_fwd.add(u)

                if u in visited_bwd and dist_fwd[u] + dist_bwd[u] < best:
                    best = dist_fwd[u] + dist_bwd[u]
                    meeting_node = u

                for v, w in graph[u]:
                    if dist_fwd[v] > dist_fwd[u] + w:
                        dist_fwd[v] = dist_fwd[u] + w
                        parent_fwd[v] = u
                        heapq.heappush(pq_fwd, (dist_fwd[v], v))

        # Backward
        if pq_bwd:
            d, u = heapq.heappop(pq_bwd)
            if u not in visited_bwd:
                visited_bwd.add(u)

                if u in visited_fwd and dist_fwd[u] + dist_bwd[u] < best:
                    best = dist_fwd[u] + dist_bwd[u]
                    meeting_node = u

                for v, w in graph[u]:
                    if dist_bwd[v] > dist_bwd[u] + w:
                        dist_bwd[v] = dist_bwd[u] + w
                        parent_bwd[v] = u
                        heapq.heappush(pq_bwd, (dist_bwd[v], v))

        if meeting_node is not None:
            break

    if meeting_node is None:
        return float('inf'), [], len(visited_fwd) + len(visited_bwd)

    # Reconstruction chemin
    path = []

    node = meeting_node
    while node != start:
        path.append(node)
        node = parent_fwd[node]
    path.append(start)
    path.reverse()

    node = meeting_node
    while node != goal:
        node = parent_bwd[node]
        path.append(node)

    explored = len(visited_fwd) + len(visited_bwd)

    return best, path, explored


# ================================
# A* bidirectionnel
# ================================
def bidirectional_astar(graph, pos, start, goal):

    g_fwd = {node: float('inf') for node in graph}
    g_bwd = {node: float('inf') for node in graph}

    g_fwd[start] = 0
    g_bwd[goal] = 0

    parent_fwd = {}
    parent_bwd = {}

    pq_fwd = [(heuristic(pos, start, goal), start)]
    pq_bwd = [(heuristic(pos, goal, start), goal)]

    visited_fwd = set()
    visited_bwd = set()

    meeting_node = None
    best = float('inf')

    while pq_fwd and pq_bwd:

        # Forward
        f, u = heapq.heappop(pq_fwd)
        if u not in visited_fwd:
            visited_fwd.add(u)

            if u in visited_bwd:
                total = g_fwd[u] + g_bwd[u]
                if total < best:
                    best = total
                    meeting_node = u

            for v, w in graph[u]:
                tentative = g_fwd[u] + w
                if tentative < g_fwd[v]:
                    g_fwd[v] = tentative
                    parent_fwd[v] = u
                    f_score = tentative + heuristic(pos, v, goal)
                    heapq.heappush(pq_fwd, (f_score, v))

        # Backward
        f, u = heapq.heappop(pq_bwd)
        if u not in visited_bwd:
            visited_bwd.add(u)

            if u in visited_fwd:
                total = g_fwd[u] + g_bwd[u]
                if total < best:
                    best = total
                    meeting_node = u

            for v, w in graph[u]:
                tentative = g_bwd[u] + w
                if tentative < g_bwd[v]:
                    g_bwd[v] = tentative
                    parent_bwd[v] = u
                    f_score = tentative + heuristic(pos, v, start)
                    heapq.heappush(pq_bwd, (f_score, v))

        if meeting_node is not None:
            break

    if meeting_node is None:
        return float('inf'), [], len(visited_fwd) + len(visited_bwd)

    # Reconstruction
    path = []

    node = meeting_node
    while node != start:
        path.append(node)
        node = parent_fwd[node]
    path.append(start)
    path.reverse()

    node = meeting_node
    while node != goal:
        node = parent_bwd[node]
        path.append(node)

    explored = len(visited_fwd) + len(visited_bwd)

    return best, path, explored


# ================================
# Génération graphe
# ================================
G = nx.random_geometric_graph(5000, 0.1)
pos = nx.get_node_attributes(G, 'pos')

graph = {}
for u, v in G.edges():
    w = math.dist(pos[u], pos[v])
    graph.setdefault(u, []).append((v, w))
    graph.setdefault(v, []).append((u, w))


# ================================
# Start / Goal
# ================================
nodes = list(G.nodes)
start = random.choice(nodes)
goal = random.choice(nodes)

print("Start:", start, "Goal:", goal)


# ================================
# Dijkstra bidirectionnel
# ================================
t0 = time.time()
dist_dij, path_dij, explored_dij = bidirectional_dijkstra(graph, start, goal)
t1 = time.time()

# ================================
# A* bidirectionnel
# ================================
t2 = time.time()
dist_astar, path_astar, explored_astar = bidirectional_astar(graph, pos, start, goal)
t3 = time.time()


# ================================
# Résultats
# ================================
print("\n--- Dijkstra bidirectionnel ---")
print("Distance :", dist_dij)
print("Noeuds chemin :", len(path_dij))
print("Sommets explorés :", explored_dij)
print("Temps :", t1 - t0)

print("\n--- A* bidirectionnel ---")
print("Distance :", dist_astar)
print("Noeuds chemin :", len(path_astar))
print("Sommets explorés :", explored_astar)
print("Temps :", t3 - t2)


# ================================
# Affichage
# ================================
fig, axes = plt.subplots(1, 2, figsize=(18, 9))

# Dijkstra
axes[0].set_title("Dijkstra bidirectionnel (rouge)")
nx.draw(G, pos, ax=axes[0], node_size=10, edge_color='gray', width=0.2)
if path_dij:
    edges = list(zip(path_dij, path_dij[1:]))
    nx.draw_networkx_edges(G, pos, edgelist=edges, edge_color='red', width=2, ax=axes[0])

# A*
axes[1].set_title("A* bidirectionnel (bleu)")
nx.draw(G, pos, ax=axes[1], node_size=10, edge_color='gray', width=0.2)
if path_astar:
    edges = list(zip(path_astar, path_astar[1:]))
    nx.draw_networkx_edges(G, pos, edgelist=edges, edge_color='blue', width=2, ax=axes[1])

plt.show()