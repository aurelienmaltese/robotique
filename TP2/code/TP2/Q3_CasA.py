import networkx as nx
import heapq
import random
import time
import matplotlib.pyplot as plt
import math

# ================================
# Dijkstra bidirectionnel perso
# ================================
def bidirectional_dijkstra_custom(graph, start, goal):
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
        # ----- Forward -----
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

        # ----- Backward -----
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
        return float('inf'), []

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
    return best, path


# ================================
# Graphe : Random Geometric
# ================================
G = nx.random_geometric_graph(500, 0.1)  # plus petit pour l'affichage
graph = {}
for u, v in G.edges():
    pos_u = G.nodes[u]['pos']
    pos_v = G.nodes[v]['pos']
    w = math.dist(pos_u, pos_v)
    graph.setdefault(u, []).append((v, w))
    graph.setdefault(v, []).append((u, w))

nodes = list(G.nodes)
start = random.choice(nodes)
goal = random.choice(nodes)

# ================================
# Chemin perso
# ================================
t0 = time.time()
distance_custom, path_custom = bidirectional_dijkstra_custom(graph, start, goal)
t1 = time.time()
time_custom = t1 - t0

# ================================
# Chemin NetworkX
# ================================
G_weighted = nx.Graph()
for u in graph:
    for v, w in graph[u]:
        G_weighted.add_edge(u, v, weight=w)

t0 = time.time()
distance_nx, path_nx = nx.bidirectional_dijkstra(G_weighted, start, goal, weight='weight')
t1 = time.time()
time_nx = t1 - t0

# ================================
# AFFICHAGE TERMINAL FORMATÉ
# ================================
print(f"Start: {start} Goal: {goal}\n")
print("--- Algorithme perso ---")
print(f"Distance : {distance_custom}")
print(f"Nombre de noeuds dans le chemin : {len(path_custom)}")
print(f"Temps d'exécution : {time_custom} secondes\n")

print("--- NetworkX bidirectional_dijkstra ---")
print(f"Distance : {distance_nx}")
print(f"Nombre de noeuds dans le chemin : {len(path_nx)}")
print(f"Temps d'exécution : {time_nx} secondes")

# ================================
# Affichage côte à côte
# ================================
fig, axes = plt.subplots(1, 2, figsize=(18, 9))
pos = nx.get_node_attributes(G, 'pos')

# -------- Chemin perso --------
axes[0].set_title("Chemin Algorithme Perso (rouge)")
nx.draw(G, pos, ax=axes[0], node_size=10, edge_color='gray', width=0.2)
if path_custom:
    edges_custom = list(zip(path_custom, path_custom[1:]))
    nx.draw_networkx_edges(G, pos, edgelist=edges_custom, edge_color='red', width=2, ax=axes[0])
nx.draw_networkx_nodes(G, pos, nodelist=[start], node_color='green', node_size=50, ax=axes[0])
nx.draw_networkx_nodes(G, pos, nodelist=[goal], node_color='yellow', node_size=50, ax=axes[0])

# -------- Chemin NetworkX --------
axes[1].set_title("Chemin NetworkX (bleu)")
nx.draw(G, pos, ax=axes[1], node_size=10, edge_color='gray', width=0.2)
if path_nx:
    edges_nx = list(zip(path_nx, path_nx[1:]))
    nx.draw_networkx_edges(G, pos, edgelist=edges_nx, edge_color='blue', width=2, ax=axes[1])
nx.draw_networkx_nodes(G, pos, nodelist=[start], node_color='green', node_size=50, ax=axes[1])
nx.draw_networkx_nodes(G, pos, nodelist=[goal], node_color='yellow', node_size=50, ax=axes[1])

plt.show()