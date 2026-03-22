import networkx as nx
import heapq
import math
import random
import time
import matplotlib.pyplot as plt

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
        # ----- Forward -----
        d, u = heapq.heappop(pq_fwd)
        if u not in visited_fwd:
            visited_fwd.add(u)

            if u in visited_bwd:
                if dist_fwd[u] + dist_bwd[u] < best:
                    best = dist_fwd[u] + dist_bwd[u]
                    meeting_node = u

            for v, w in graph[u]:
                if dist_fwd[v] > dist_fwd[u] + w:
                    dist_fwd[v] = dist_fwd[u] + w
                    parent_fwd[v] = u
                    heapq.heappush(pq_fwd, (dist_fwd[v], v))

        # ----- Backward -----
        d, u = heapq.heappop(pq_bwd)
        if u not in visited_bwd:
            visited_bwd.add(u)

            if u in visited_fwd:
                if dist_fwd[u] + dist_bwd[u] < best:
                    best = dist_fwd[u] + dist_bwd[u]
                    meeting_node = u

            for v, w in graph[u]:
                if dist_bwd[v] > dist_bwd[u] + w:
                    dist_bwd[v] = dist_bwd[u] + w
                    parent_bwd[v] = u
                    heapq.heappush(pq_bwd, (dist_bwd[v], v))

        if meeting_node is not None:
            break

    # Reconstruction du chemin
    if meeting_node is None:
        return float('inf'), []

    path = []

    # start → meeting_node
    node = meeting_node
    while node != start:
        path.append(node)
        node = parent_fwd[node]
    path.append(start)
    path.reverse()

    # meeting_node → goal
    node = meeting_node
    while node != goal:
        node = parent_bwd[node]
        path.append(node)

    return best, path


# ================================
# Génération du graphe
# ================================
G = nx.random_geometric_graph(2000, 0.05)

# Conversion en dictionnaire
graph = {}

for u, v in G.edges():
    pos_u = G.nodes[u]['pos']
    pos_v = G.nodes[v]['pos']
    
    weight = math.dist(pos_u, pos_v)

    graph.setdefault(u, []).append((v, weight))
    graph.setdefault(v, []).append((u, weight))


# ================================
# Choix start / goal
# ================================
nodes = list(G.nodes)
start = random.choice(nodes)
goal = random.choice(nodes)

print("Start:", start)
print("Goal:", goal)


# ================================
# Vérification + exécution
# ================================
if nx.has_path(G, start, goal):
    t0 = time.time()

    distance, path = bidirectional_dijkstra(graph, start, goal)

    t1 = time.time()

    print("Distance :", distance)
    print("Nombre de noeuds dans le chemin :", len(path))
    print("Temps d'exécution :", t1 - t0, "secondes")
else:
    print("Pas de chemin entre les deux noeuds")


# ================================
# AFFICHAGE DU GRAPHE + CHEMIN
# ================================
pos = nx.get_node_attributes(G, 'pos')

plt.figure(figsize=(10, 10))

# Dessiner le graphe (léger)
nx.draw(
    G, pos,
    node_size=5,
    node_color='blue',
    edge_color='gray',
    width=0.2
)

# Dessiner le chemin en rouge
if path:
    path_edges = list(zip(path, path[1:]))
    nx.draw_networkx_edges(
        G, pos,
        edgelist=path_edges,
        edge_color='red',
        width=2
    )

    # Dessiner start et goal en gros
    nx.draw_networkx_nodes(G, pos, nodelist=[start], node_color='green', node_size=50)
    nx.draw_networkx_nodes(G, pos, nodelist=[goal], node_color='red', node_size=50)

plt.title("Dijkstra bidirectionnel - chemin trouvé")
plt.show()