"""
Pathfinding algorithms for the autonomous delivery agent.
Implements BFS, Uniform Cost Search, A*, and local search methods.
"""

import heapq
import time
import random
import math
from typing import List, Tuple, Dict, Optional, Set
from dataclasses import dataclass
from copy import deepcopy
from .environment import GridEnvironment


@dataclass
class SearchResult:
    """Result of a pathfinding algorithm."""
    path: List[Tuple[int, int]]
    cost: float
    nodes_expanded: int
    computation_time: float
    algorithm_name: str
    success: bool = True


@dataclass
class Node:
    """Node for search algorithms."""
    position: Tuple[int, int]
    g_cost: float = 0  # Cost from start
    h_cost: float = 0  # Heuristic cost to goal
    f_cost: float = 0  # Total cost (g + h)
    parent: Optional['Node'] = None
    time_step: int = 0  # For temporal planning
    
    def __lt__(self, other):
        return self.f_cost < other.f_cost


class PathfindingAlgorithms:
    """Collection of pathfinding algorithms for the delivery agent."""
    
    def __init__(self, environment: GridEnvironment):
        self.environment = environment
        
    def manhattan_distance(self, pos1: Tuple[int, int], pos2: Tuple[int, int]) -> float:
        """Calculate Manhattan distance heuristic."""
        return abs(pos1[0] - pos2[0]) + abs(pos1[1] - pos2[1])
        
    def euclidean_distance(self, pos1: Tuple[int, int], pos2: Tuple[int, int]) -> float:
        """Calculate Euclidean distance heuristic."""
        return math.sqrt((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2)
        
    def reconstruct_path(self, node: Node) -> List[Tuple[int, int]]:
        """Reconstruct path from goal node to start."""
        path = []
        current = node
        while current:
            path.append(current.position)
            current = current.parent
        return path[::-1]
        
    def breadth_first_search(self) -> SearchResult:
        """
        Breadth-First Search implementation.
        Finds shortest path in terms of number of steps (unweighted).
        """
        start_time = time.time()
        
        if not self.environment.start_pos or not self.environment.goal_pos:
            return SearchResult([], 0, 0, 0, "BFS", False)
            
        start = self.environment.start_pos
        goal = self.environment.goal_pos
        
        queue = [Node(start)]
        visited = {start}
        nodes_expanded = 0
        
        while queue:
            current_node = queue.pop(0)
            nodes_expanded += 1
            
            if current_node.position == goal:
                computation_time = time.time() - start_time
                path = self.reconstruct_path(current_node)
                cost = len(path) - 1  # Number of steps
                return SearchResult(path, cost, nodes_expanded, computation_time, "BFS")
                
            for neighbor in self.environment.get_neighbors(*current_node.position):
                if neighbor not in visited:
                    visited.add(neighbor)
                    new_node = Node(neighbor, parent=current_node)
                    queue.append(new_node)
                    
        computation_time = time.time() - start_time
        return SearchResult([], 0, nodes_expanded, computation_time, "BFS", False)
        
    def uniform_cost_search(self) -> SearchResult:
        """
        Uniform Cost Search implementation.
        Finds optimal path considering terrain costs.
        """
        start_time = time.time()
        
        if not self.environment.start_pos or not self.environment.goal_pos:
            return SearchResult([], 0, 0, 0, "UCS", False)
            
        start = self.environment.start_pos
        goal = self.environment.goal_pos
        
        heap = [Node(start)]
        visited = set()
        nodes_expanded = 0
        
        while heap:
            current_node = heapq.heappop(heap)
            
            if current_node.position in visited:
                continue
                
            visited.add(current_node.position)
            nodes_expanded += 1
            
            if current_node.position == goal:
                computation_time = time.time() - start_time
                path = self.reconstruct_path(current_node)
                return SearchResult(path, current_node.g_cost, nodes_expanded, computation_time, "UCS")
                
            for neighbor in self.environment.get_neighbors(*current_node.position):
                if neighbor not in visited:
                    neighbor_cost = self.environment.get_cell_cost(*neighbor)
                    new_g_cost = current_node.g_cost + neighbor_cost
                    new_node = Node(neighbor, g_cost=new_g_cost, parent=current_node)
                    new_node.f_cost = new_g_cost
                    heapq.heappush(heap, new_node)
                    
        computation_time = time.time() - start_time
        return SearchResult([], 0, nodes_expanded, computation_time, "UCS", False)
        
    def a_star_search(self, heuristic_func=None) -> SearchResult:
        """
        A* Search implementation with admissible heuristic.
        Default uses Manhattan distance.
        """
        start_time = time.time()
        
        if not self.environment.start_pos or not self.environment.goal_pos:
            return SearchResult([], 0, 0, 0, "A*", False)
            
        if heuristic_func is None:
            heuristic_func = self.manhattan_distance
            
        start = self.environment.start_pos
        goal = self.environment.goal_pos
        
        open_set = [Node(start, h_cost=heuristic_func(start, goal))]
        open_set[0].f_cost = open_set[0].h_cost
        
        closed_set = set()
        nodes_expanded = 0
        
        while open_set:
            current_node = heapq.heappop(open_set)
            
            if current_node.position in closed_set:
                continue
                
            closed_set.add(current_node.position)
            nodes_expanded += 1
            
            if current_node.position == goal:
                computation_time = time.time() - start_time
                path = self.reconstruct_path(current_node)
                return SearchResult(path, current_node.g_cost, nodes_expanded, computation_time, "A*")
                
            for neighbor in self.environment.get_neighbors(*current_node.position):
                if neighbor not in closed_set:
                    neighbor_cost = self.environment.get_cell_cost(*neighbor)
                    new_g_cost = current_node.g_cost + neighbor_cost
                    new_h_cost = heuristic_func(neighbor, goal)
                    new_node = Node(
                        neighbor, 
                        g_cost=new_g_cost, 
                        h_cost=new_h_cost,
                        parent=current_node
                    )
                    new_node.f_cost = new_g_cost + new_h_cost
                    heapq.heappush(open_set, new_node)
                    
        computation_time = time.time() - start_time
        return SearchResult([], 0, nodes_expanded, computation_time, "A*", False)
        
    def temporal_a_star(self, time_horizon: int = 50) -> SearchResult:
        """
        A* Search with time dimension for dynamic obstacles.
        Each node includes a time step to handle moving obstacles.
        """
        start_time = time.time()
        
        if not self.environment.start_pos or not self.environment.goal_pos:
            return SearchResult([], 0, 0, 0, "Temporal A*", False)
            
        start = self.environment.start_pos
        goal = self.environment.goal_pos
        
        start_node = Node(start, time_step=0)
        start_node.h_cost = self.manhattan_distance(start, goal)
        start_node.f_cost = start_node.h_cost
        
        open_set = [start_node]
        closed_set = set()  # (position, time_step)
        nodes_expanded = 0
        
        while open_set:
            current_node = heapq.heappop(open_set)
            
            state = (current_node.position, current_node.time_step)
            if state in closed_set:
                continue
                
            closed_set.add(state)
            nodes_expanded += 1
            
            if current_node.position == goal:
                computation_time = time.time() - start_time
                path = self.reconstruct_path(current_node)
                return SearchResult(path, current_node.g_cost, nodes_expanded, computation_time, "Temporal A*")
                
            # Explore neighbors at next time step
            next_time = current_node.time_step + 1
            if next_time > time_horizon:  # Limit search horizon
                continue
                
            # Option 1: Move to a neighbor
            for neighbor in self.environment.get_neighbors(*current_node.position, next_time):
                state = (neighbor, next_time)
                if state not in closed_set:
                    neighbor_cost = self.environment.get_cell_cost(*neighbor)
                    new_g_cost = current_node.g_cost + neighbor_cost
                    new_h_cost = self.manhattan_distance(neighbor, goal)
                    new_node = Node(
                        neighbor, 
                        g_cost=new_g_cost, 
                        h_cost=new_h_cost,
                        time_step=next_time,
                        parent=current_node
                    )
                    new_node.f_cost = new_g_cost + new_h_cost
                    heapq.heappush(open_set, new_node)
                    
            # Option 2: Wait in current position (if not blocked)
            if not self.environment.is_blocked(*current_node.position, next_time):
                state = (current_node.position, next_time)
                if state not in closed_set:
                    wait_cost = self.environment.get_cell_cost(*current_node.position)
                    new_g_cost = current_node.g_cost + wait_cost
                    new_h_cost = self.manhattan_distance(current_node.position, goal)
                    wait_node = Node(
                        current_node.position,
                        g_cost=new_g_cost,
                        h_cost=new_h_cost,
                        time_step=next_time,
                        parent=current_node
                    )
                    wait_node.f_cost = new_g_cost + new_h_cost
                    heapq.heappush(open_set, wait_node)
                    
        computation_time = time.time() - start_time
        return SearchResult([], 0, nodes_expanded, computation_time, "Temporal A*", False)


class LocalSearchPlanner:
    """Local search methods for dynamic replanning."""
    
    def __init__(self, environment: GridEnvironment):
        self.environment = environment
        
    def hill_climbing_with_restarts(self, max_restarts: int = 10, max_iterations: int = 1000) -> SearchResult:
        """
        Hill climbing with random restarts for local search.
        """
        start_time = time.time()
        
        if not self.environment.start_pos or not self.environment.goal_pos:
            return SearchResult([], 0, 0, 0, "Hill Climbing", False)
            
        best_path = []
        best_cost = float('inf')
        total_iterations = 0
        
        for restart in range(max_restarts):
            current_path = self._generate_random_path()
            current_cost = self._evaluate_path(current_path)
            
            for iteration in range(max_iterations):
                total_iterations += 1
                neighbors = self._get_path_neighbors(current_path)
                
                if not neighbors:
                    break
                    
                # Find best neighbor
                best_neighbor = None
                best_neighbor_cost = current_cost
                
                for neighbor_path in neighbors:
                    neighbor_cost = self._evaluate_path(neighbor_path)
                    if neighbor_cost < best_neighbor_cost:
                        best_neighbor = neighbor_path
                        best_neighbor_cost = neighbor_cost
                        
                if best_neighbor is None:  # No improvement found
                    break
                    
                current_path = best_neighbor
                current_cost = best_neighbor_cost
                
            if current_cost < best_cost:
                best_cost = current_cost
                best_path = current_path
                
        computation_time = time.time() - start_time
        
        if best_path and self._is_valid_path(best_path):
            return SearchResult(best_path, best_cost, total_iterations, computation_time, "Hill Climbing")
        else:
            return SearchResult([], 0, total_iterations, computation_time, "Hill Climbing", False)
            
    def simulated_annealing(self, initial_temp: float = 100.0, cooling_rate: float = 0.95, 
                           max_iterations: int = 1000) -> SearchResult:
        """
        Simulated annealing for global optimization.
        """
        start_time = time.time()
        
        if not self.environment.start_pos or not self.environment.goal_pos:
            return SearchResult([], 0, 0, 0, "Simulated Annealing", False)
            
        current_path = self._generate_random_path()
        current_cost = self._evaluate_path(current_path)
        
        best_path = current_path[:]
        best_cost = current_cost
        
        temperature = initial_temp
        
        for iteration in range(max_iterations):
            # Generate random neighbor
            neighbor_path = self._get_random_neighbor(current_path)
            if not neighbor_path:
                continue
                
            neighbor_cost = self._evaluate_path(neighbor_path)
            
            # Accept or reject the neighbor
            if neighbor_cost < current_cost:
                # Accept better solution
                current_path = neighbor_path
                current_cost = neighbor_cost
                
                if current_cost < best_cost:
                    best_path = current_path[:]
                    best_cost = current_cost
            else:
                # Accept worse solution with probability
                delta = neighbor_cost - current_cost
                probability = math.exp(-delta / temperature) if temperature > 0 else 0
                
                if random.random() < probability:
                    current_path = neighbor_path
                    current_cost = neighbor_cost
                    
            # Cool down
            temperature *= cooling_rate
            
        computation_time = time.time() - start_time
        
        if best_path and self._is_valid_path(best_path):
            return SearchResult(best_path, best_cost, max_iterations, computation_time, "Simulated Annealing")
        else:
            return SearchResult([], 0, max_iterations, computation_time, "Simulated Annealing", False)
            
    def _generate_random_path(self) -> List[Tuple[int, int]]:
        """Generate a random valid path from start to goal."""
        if not self.environment.start_pos or not self.environment.goal_pos:
            return []
            
        path = [self.environment.start_pos]
        current = self.environment.start_pos
        goal = self.environment.goal_pos
        
        max_steps = self.environment.width + self.environment.height
        
        for _ in range(max_steps):
            if current == goal:
                break
                
            neighbors = self.environment.get_neighbors(*current)
            if not neighbors:
                break
                
            # Bias towards goal
            if random.random() < 0.7:  # 70% chance to move towards goal
                # Choose neighbor closest to goal
                best_neighbor = min(neighbors, 
                                  key=lambda n: abs(n[0] - goal[0]) + abs(n[1] - goal[1]))
                current = best_neighbor
            else:
                # Random move
                current = random.choice(neighbors)
                
            path.append(current)
            
        return path
        
    def _evaluate_path(self, path: List[Tuple[int, int]]) -> float:
        """Evaluate the cost of a path."""
        if not path or not self._is_valid_path(path):
            return float('inf')
            
        total_cost = 0
        for i in range(1, len(path)):
            total_cost += self.environment.get_cell_cost(*path[i])
            
        return total_cost
        
    def _is_valid_path(self, path: List[Tuple[int, int]]) -> bool:
        """Check if a path is valid."""
        if not path:
            return False
            
        # Check start and end positions
        if (path[0] != self.environment.start_pos or 
            path[-1] != self.environment.goal_pos):
            return False
            
        # Check each step is valid
        for i in range(len(path) - 1):
            current = path[i]
            next_pos = path[i + 1]
            
            # Check if positions are adjacent
            if abs(current[0] - next_pos[0]) + abs(current[1] - next_pos[1]) != 1:
                return False
                
            # Check if next position is valid
            if self.environment.is_blocked(*next_pos):
                return False
                
        return True
        
    def _get_path_neighbors(self, path: List[Tuple[int, int]]) -> List[List[Tuple[int, int]]]:
        """Generate neighboring paths by modifying the current path."""
        neighbors = []
        
        if len(path) < 3:  # Need at least start, middle, end
            return neighbors
            
        # Try modifying each intermediate position
        for i in range(1, len(path) - 1):
            current_neighbors = self.environment.get_neighbors(*path[i])
            
            for new_pos in current_neighbors:
                if new_pos not in path:  # Avoid cycles
                    new_path = path.copy()
                    new_path[i] = new_pos
                    
                    if self._is_valid_path(new_path):
                        neighbors.append(new_path)
                        
        return neighbors
        
    def _get_random_neighbor(self, path: List[Tuple[int, int]]) -> Optional[List[Tuple[int, int]]]:
        """Get a random neighbor of the current path."""
        neighbors = self._get_path_neighbors(path)
        return random.choice(neighbors) if neighbors else None