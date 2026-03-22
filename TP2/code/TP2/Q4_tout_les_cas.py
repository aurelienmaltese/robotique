import networkx as nx
import heapq
import random
import time
import matplotlib.pyplot as plt
import math

# ================================
# Dijkstra classique
# ================================
def dijkstra_classic(graph, start, goal):
    dist = {node: float('inf') for node in graph}
    dist[start] = 0
    parent = {}
    pq = [(0, start)]

    visited = set()

    while pq:
        d, u = heapq.heappop(pq)

        if u in visited:
            continue
        visited.add(u)

        if u == goal:
            break

        for v, w in graph[u]:
            if dist[v] > dist[u] + w:
                dist[v] = dist[u] + w
                parent[v] = u
                heapq.heappush(pq, (dist[v], v))

    # Reconstruction du chemin
    path = []
    node = goal

    if node not in parent and node != start:
        return float('inf'), [], len(visited)

    while node != start:
        path.append(node)
        node = parent[node]
    path.append(start)
    path.reverse()

    return dist[goal], path, len(visited)


# ================================
# Dijkstra bidirectionnel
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
        return float('inf'), [], len(visited_fwd) + len(visited_bwd)

    # Reconstruction du chemin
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

    explored_nodes = len(visited_fwd) + len(visited_bwd)

    return best, path, explored_nodes


# ================================
# Génération des graphes
# ================================
def prepare_graph(graph_type):
    if graph_type == 'geometric':
        G = nx.random_geometric_graph(500, 0.1)
        pos = nx.get_node_attributes(G, 'pos')
        graph = {}
        for u, v in G.edges():
            w = math.dist(pos[u], pos[v])
            graph.setdefault(u, []).append((v, w))
            graph.setdefault(v, []).append((u, w))

    elif graph_type == 'erdos_renyi':
        G = nx.erdos_renyi_graph(10000, 0.01)
        pos = nx.spring_layout(G, seed=42)
        graph = {}
        for u, v in G.edges():
            graph.setdefault(u, []).append((v, 1))
            graph.setdefault(v, []).append((u, 1))

    elif graph_type == 'barabasi_albert':
        G = nx.barabasi_albert_graph(500, 5)
        pos = nx.spring_layout(G, seed=42)
        graph = {}
        for u, v in G.edges():
            graph.setdefault(u, []).append((v, 1))
            graph.setdefault(v, []).append((u, 1))

    return G, graph, pos


# ================================
# Comparaison
# ================================
for g_type in ['geometric', 'erdos_renyi', 'barabasi_albert']:

    print(f"\n================ {g_type.upper()} GRAPH ================\n")

    G, graph, pos = prepare_graph(g_type)

    nodes = list(G.nodes)
    start = random.choice(nodes)
    goal = random.choice(nodes)

    print(f"Start: {start} Goal: {goal}\n")

    # ---- Dijkstra classique ----
    t0 = time.time()
    dist_classic, path_classic, visited_classic = dijkstra_classic(graph, start, goal)
    t1 = time.time()
    time_classic = t1 - t0

    # ---- Dijkstra bidirectionnel ----
    t0 = time.time()
    dist_bidir, path_bidir, visited_bidir = bidirectional_dijkstra_custom(graph, start, goal)
    t1 = time.time()
    time_bidir = t1 - t0

    # ---- Affichage terminal ----
    print("--- Dijkstra classique ---")
    print(f"Distance : {dist_classic}")
    print(f"Nombre de noeuds dans le chemin : {len(path_classic)}")
    print(f"Nombre de sommets explorés : {visited_classic}")
    print(f"Temps d'exécution : {time_classic} secondes\n")

    print("--- Dijkstra bidirectionnel ---")
    print(f"Distance : {dist_bidir}")
    print(f"Nombre de noeuds dans le chemin : {len(path_bidir)}")
    print(f"Nombre de sommets explorés : {visited_bidir}")
    print(f"Temps d'exécution : {time_bidir} secondes")

    # ================================
    # Affichage graphique
    # ================================
    fig, axes = plt.subplots(1, 2, figsize=(18, 9))

    # Classique
    axes[0].set_title("Dijkstra Classique (rouge)")
    nx.draw(G, pos, ax=axes[0], node_size=10, edge_color='gray', width=0.2)
    if path_classic:
        edges = list(zip(path_classic, path_classic[1:]))
        nx.draw_networkx_edges(G, pos, edgelist=edges, edge_color='red', width=2, ax=axes[0])

    # Bidirectionnel
    axes[1].set_title("Dijkstra Bidirectionnel (bleu)")
    nx.draw(G, pos, ax=axes[1], node_size=10, edge_color='gray', width=0.2)
    if path_bidir:
        edges = list(zip(path_bidir, path_bidir[1:]))
        nx.draw_networkx_edges(G, pos, edgelist=edges, edge_color='blue', width=2, ax=axes[1])

    plt.show()