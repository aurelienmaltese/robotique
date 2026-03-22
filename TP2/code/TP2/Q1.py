import heapq
from typing import List, Tuple, Dict, Optional
import matplotlib.pyplot as plt
import matplotlib.patches as patches

class Maze:
    """
    Classe représentant un labyrinthe 2D avec obstacles.
    """
    def __init__(self, grid: List[List[int]], start: Tuple[int, int], goal: Tuple[int, int]):
        self.grid = grid
        self.start = start
        self.goal = goal
        self.height = len(grid)
        self.width = len(grid[0]) if self.height > 0 else 0

    def is_valid(self, x: int, y: int) -> bool:
        """Vérifie si une cellule est dans la grille et n'est pas un obstacle."""
        return 0 <= x < self.height and 0 <= y < self.width and self.grid[x][y] == 0

    def get_neighbors(self, x: int, y: int) -> List[Tuple[int, int]]:
        """Retourne les voisins accessibles (4-connectivité)."""
        neighbors = []
        for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nx, ny = x + dx, y + dy
            if self.is_valid(nx, ny):
                neighbors.append((nx, ny))
        return neighbors

def dijkstra_bidirectionnel_maze(maze: Maze) -> Optional[List[Tuple[int, int]]]:
    """
    Implémente l'algorithme de Dijkstra bidirectionnel sur une grille 2D.
    Retourne le chemin optimal ou None si aucun chemin n'existe.
    """
    # Initialisation des distances et files de priorité
    distS = {(x, y): float('inf') for x in range(maze.height) for y in range(maze.width)}
    distG = {(x, y): float('inf') for x in range(maze.height) for y in range(maze.width)}
    distS[maze.start] = 0
    distG[maze.goal] = 0

    fileS = [(0, maze.start)]
    fileG = [(0, maze.goal)]

    visitesS = set()
    visitesG = set()

    u = None

    while (fileS or fileG) and (u is None):
        # Exploration depuis le start
        if fileS:
            dist_s, node_s = heapq.heappop(fileS)
            if node_s in visitesS:
                continue
            visitesS.add(node_s)

            for voisin in maze.get_neighbors(*node_s):
                nouvelle_dist = dist_s + 1  # Coût unitaire pour chaque déplacement
                if nouvelle_dist < distS[voisin]:
                    distS[voisin] = nouvelle_dist
                    heapq.heappush(fileS, (nouvelle_dist, voisin))

        # Exploration depuis le goal
        if fileG:
            dist_g, node_g = heapq.heappop(fileG)
            if node_g in visitesG:
                continue
            visitesG.add(node_g)

            for voisin in maze.get_neighbors(*node_g):
                nouvelle_dist = dist_g + 1  # Coût unitaire pour chaque déplacement
                if nouvelle_dist < distG[voisin]:
                    distG[voisin] = nouvelle_dist
                    heapq.heappush(fileG, (nouvelle_dist, voisin))

        # Critère d'arrêt : rencontre des deux explorations
        for node in distS:
            if node in distG and distS[node] != float('inf') and distG[node] != float('inf'):
                if u is None or (distS[node] + distG[node]) < (distS[u] + distG[u]):
                    u = node

    if u is not None:
        # Reconstruction du chemin
        path = []
        current = u
        # Chemin depuis start jusqu'à u
        while current != maze.start:
            path.append(current)
            for voisin in maze.get_neighbors(*current):
                if distS[voisin] + 1 == distS[current]:
                    current = voisin
                    break
        path.append(maze.start)
        path.reverse()

        # Chemin depuis u jusqu'à goal
        current = u
        while current != maze.goal:
            for voisin in maze.get_neighbors(*current):
                if distG[voisin] + 1 == distG[current]:
                    path.append(voisin)
                    current = voisin
                    break

        return path
    else:
        return None

def plot_maze(maze: Maze, path: Optional[List[Tuple[int, int]]] = None):
    """
    Affiche le labyrinthe, les obstacles, le chemin optimal et les points de départ/arrivée.
    """
    fig, ax = plt.subplots(figsize=(8, 8))

    # Affichage de la grille
    for x in range(maze.height):
        for y in range(maze.width):
            if maze.grid[x][y] == 1:
                ax.add_patch(patches.Rectangle((y, maze.height - 1 - x), 1, 1, facecolor='black'))
            else:
                ax.add_patch(patches.Rectangle((y, maze.height - 1 - x), 1, 1, facecolor='white', edgecolor='gray'))

    # Affichage du chemin
    if path:
        for i in range(len(path) - 1):
            x1, y1 = path[i]
            x2, y2 = path[i + 1]
            ax.plot([y1 + 0.5, y2 + 0.5], [maze.height - 1 - x1 + 0.5, maze.height - 1 - x2 + 0.5], 'g-', linewidth=3)

    # Affichage du point de départ et d'arrivée
    ax.add_patch(patches.Circle((maze.start[1] + 0.5, maze.height - 1 - maze.start[0] + 0.5), 0.3, facecolor='blue'))
    ax.add_patch(patches.Circle((maze.goal[1] + 0.5, maze.height - 1 - maze.goal[0] + 0.5), 0.3, facecolor='red'))

    ax.set_xlim(0, maze.width)
    ax.set_ylim(0, maze.height)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title("Labyrinthe avec chemin optimal (Dijkstra Bidirectionnel)")
    plt.show()

# === Exemple d'utilisation ===
if __name__ == "__main__":
    # Petit exemple de labyrinthe 2D (TP1)
    # 0 = libre, 1 = obstacle
    grid = [
        [0, 0, 1, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 0]
    ]
    start = (0, 0)
    goal = (3, 3)

    maze = Maze(grid, start, goal)
    path = dijkstra_bidirectionnel_maze(maze)

    if path:
        print("Chemin optimal trouvé :")
        for step in path:
            print(step)
        plot_maze(maze, path)
    else:
        print("Aucun chemin trouvé.")
        plot_maze(maze)