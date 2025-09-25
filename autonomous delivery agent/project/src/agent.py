"""
Autonomous delivery agent with rational decision making capabilities.
Integrates multiple pathfinding algorithms and handles dynamic replanning.
"""

import time
import random
from typing import List, Tuple, Dict, Optional
from dataclasses import dataclass
from .environment import GridEnvironment, MovingObstacle
from .algorithms import PathfindingAlgorithms, LocalSearchPlanner, SearchResult


@dataclass
class AgentState:
    """Current state of the delivery agent."""
    position: Tuple[int, int]
    fuel: float
    packages_delivered: int = 0
    current_path: List[Tuple[int, int]] = None
    path_index: int = 0
    time_step: int = 0


class DeliveryAgent:
    """
    Autonomous delivery agent that navigates a 2D grid city.
    Implements rational decision making to maximize delivery efficiency.
    """
    
    def __init__(self, environment: GridEnvironment, max_fuel: float = 1000.0):
        self.environment = environment
        self.max_fuel = max_fuel
        self.state = AgentState(position=environment.start_pos or (0, 0), fuel=max_fuel)
        self.algorithms = PathfindingAlgorithms(environment)
        self.local_search = LocalSearchPlanner(environment)
        
        # Performance tracking
        self.performance_log = []
        self.replanning_events = []
        
    def select_algorithm(self, algorithm_name: str) -> SearchResult:
        """
        Select and execute a pathfinding algorithm.
        Implements rational choice based on environment characteristics.
        """
        algorithm_name = algorithm_name.lower().replace(' ', '_')
        
        if algorithm_name == "bfs":
            return self.algorithms.breadth_first_search()
        elif algorithm_name == "ucs" or algorithm_name == "uniform_cost":
            return self.algorithms.uniform_cost_search()
        elif algorithm_name == "a_star" or algorithm_name == "astar":
            return self.algorithms.a_star_search()
        elif algorithm_name == "temporal_a_star" or algorithm_name == "temporal_astar":
            return self.algorithms.temporal_a_star()
        elif algorithm_name == "hill_climbing":
            return self.local_search.hill_climbing_with_restarts()
        elif algorithm_name == "simulated_annealing":
            return self.local_search.simulated_annealing()
        else:
            raise ValueError(f"Unknown algorithm: {algorithm_name}")
            
    def plan_path(self, algorithm: str = "a_star") -> SearchResult:
        """Plan a path using the specified algorithm."""
        return self.select_algorithm(algorithm)
        
    def execute_plan(self, path: List[Tuple[int, int]], check_dynamic: bool = True) -> bool:
        """
        Execute a planned path with dynamic obstacle checking.
        Returns True if successfully reached goal, False otherwise.
        """
        if not path:
            return False
            
        self.state.current_path = path
        self.state.path_index = 0
        
        fuel_consumed = 0
        
        for i, position in enumerate(path):
            self.state.path_index = i
            
            # Check if position is blocked by dynamic obstacles
            if check_dynamic and self.environment.is_blocked(*position, self.state.time_step):
                print(f"Dynamic obstacle detected at {position} at time {self.state.time_step}")
                self.replanning_events.append({
                    'time': self.state.time_step,
                    'position': position,
                    'reason': 'Dynamic obstacle'
                })
                return False
                
            # Move to position
            if i > 0:  # Don't consume fuel for starting position
                move_cost = self.environment.get_cell_cost(*position)
                fuel_consumed += move_cost
                
                if fuel_consumed > self.state.fuel:
                    print(f"Insufficient fuel at {position}")
                    return False
                    
            self.state.position = position
            self.state.time_step += 1
            self.environment.update_time(self.state.time_step)
            
            # Add small delay for visualization
            time.sleep(0.1)
            
        # Update agent state
        self.state.fuel -= fuel_consumed
        if self.state.position == self.environment.goal_pos:
            self.state.packages_delivered += 1
            return True
            
        return False
        
    def dynamic_replanning(self, primary_algorithm: str = "a_star", 
                          fallback_algorithm: str = "hill_climbing") -> SearchResult:
        """
        Handle dynamic replanning when obstacles appear or paths become invalid.
        Uses a primary algorithm first, then falls back to local search if needed.
        """
        print(f"\n--- Dynamic Replanning at time {self.state.time_step} ---")
        
        # Update environment state
        original_start = self.environment.start_pos
        self.environment.set_start(*self.state.position)
        
        # Try primary algorithm first
        print(f"Attempting replanning with {primary_algorithm}...")
        result = self.select_algorithm(primary_algorithm)
        
        if result.success and result.path:
            print(f"Primary algorithm succeeded: {len(result.path)} steps, cost {result.cost}")
        else:
            print(f"Primary algorithm failed, trying {fallback_algorithm}...")
            result = self.select_algorithm(fallback_algorithm)
            
            if result.success and result.path:
                print(f"Fallback algorithm succeeded: {len(result.path)} steps, cost {result.cost}")
            else:
                print("All replanning attempts failed!")
                
        # Restore original start position
        if original_start:
            self.environment.set_start(*original_start)
            
        # Log replanning event
        self.replanning_events.append({
            'time': self.state.time_step,
            'position': self.state.position,
            'algorithm_used': result.algorithm_name,
            'success': result.success,
            'cost': result.cost,
            'nodes_expanded': result.nodes_expanded,
            'computation_time': result.computation_time
        })
        
        return result
        
    def adaptive_planning(self) -> SearchResult:
        """
        Implement adaptive planning that chooses the best algorithm based on 
        environment characteristics and current constraints.
        """
        # Analyze environment characteristics
        grid_size = self.environment.width * self.environment.height
        has_moving_obstacles = len(self.environment.moving_obstacles) > 0
        
        # Count static obstacles and varying terrain
        static_obstacles = 0
        varying_terrain = 0
        
        for x in range(self.environment.width):
            for y in range(self.environment.height):
                if self.environment.grid[x][y].is_obstacle:
                    static_obstacles += 1
                if self.environment.grid[x][y].cost > 1:
                    varying_terrain += 1
                    
        obstacle_density = static_obstacles / grid_size
        terrain_complexity = varying_terrain / grid_size
        
        print(f"\nEnvironment Analysis:")
        print(f"Grid size: {grid_size} cells")
        print(f"Obstacle density: {obstacle_density:.2%}")
        print(f"Terrain complexity: {terrain_complexity:.2%}")
        print(f"Moving obstacles: {len(self.environment.moving_obstacles)}")
        print(f"Current fuel: {self.state.fuel:.1f}")
        
        # Decision logic for algorithm selection
        if has_moving_obstacles:
            algorithm = "temporal_a_star"
            reason = "Moving obstacles present"
        elif terrain_complexity > 0.3:  # High terrain variation
            algorithm = "a_star"
            reason = "High terrain complexity favors A*"
        elif obstacle_density > 0.3:  # Dense obstacles
            algorithm = "a_star"
            reason = "Dense obstacles favor A*"
        elif grid_size < 100:  # Small grid
            algorithm = "bfs"
            reason = "Small grid suitable for BFS"
        elif self.state.fuel < 100:  # Low fuel
            algorithm = "ucs"
            reason = "Low fuel requires cost-optimal path"
        else:
            algorithm = "a_star"
            reason = "Default choice for balanced performance"
            
        print(f"Selected algorithm: {algorithm} ({reason})")
        
        return self.plan_path(algorithm)
        
    def simulate_mission(self, algorithm: str = "adaptive", enable_dynamic: bool = True) -> Dict:
        """
        Simulate a complete delivery mission with optional dynamic replanning.
        Returns comprehensive mission statistics.
        """
        print(f"\n{'='*60}")
        print(f"MISSION START - Algorithm: {algorithm}")
        print(f"Start: {self.state.position}, Goal: {self.environment.goal_pos}")
        print(f"Initial Fuel: {self.state.fuel}")
        print(f"{'='*60}")
        
        mission_start_time = time.time()
        total_replanning_events = 0
        
        # Initial planning
        if algorithm == "adaptive":
            result = self.adaptive_planning()
        else:
            result = self.plan_path(algorithm)
            
        if not result.success:
            print("Initial planning failed!")
            return self._generate_mission_report(mission_start_time, False)
            
        print(f"\nInitial plan: {len(result.path)} steps, cost {result.cost}")
        print(f"Planning time: {result.computation_time:.4f}s")
        print(f"Nodes expanded: {result.nodes_expanded}")
        
        # Execute plan with potential replanning
        current_path = result.path
        execution_successful = False
        
        while not execution_successful and current_path:
            # Add dynamic obstacles for testing (if enabled)
            if enable_dynamic and random.random() < 0.3:  # 30% chance
                self._add_random_dynamic_obstacle()
                
            execution_successful = self.execute_plan(current_path, enable_dynamic)
            
            if not execution_successful and enable_dynamic:
                total_replanning_events += 1
                replan_result = self.dynamic_replanning()
                
                if replan_result.success:
                    current_path = replan_result.path
                else:
                    print("Mission failed - unable to replan!")
                    break
                    
        mission_time = time.time() - mission_start_time
        
        print(f"\n{'='*60}")
        if execution_successful:
            print("MISSION COMPLETED SUCCESSFULLY!")
        else:
            print("MISSION FAILED!")
        print(f"Total time: {mission_time:.2f}s")
        print(f"Replanning events: {total_replanning_events}")
        print(f"{'='*60}")
        
        return self._generate_mission_report(mission_time, execution_successful, result)
        
    def _add_random_dynamic_obstacle(self):
        """Add a random moving obstacle for testing dynamic replanning."""
        # Find a random empty position
        attempts = 0
        while attempts < 10:
            x = random.randint(0, self.environment.width - 1)
            y = random.randint(0, self.environment.height - 1)
            
            if not self.environment.is_blocked(x, y):
                # Create a simple moving pattern
                positions = [(x, y), (x+1, y) if x+1 < self.environment.width else (x-1, y)]
                schedule = [self.state.time_step + 1, self.state.time_step + 5]
                
                obstacle = MovingObstacle(
                    obstacle_id=f"dynamic_{len(self.environment.moving_obstacles)}",
                    positions=positions,
                    schedule=schedule
                )
                
                self.environment.add_moving_obstacle(obstacle)
                print(f"Added dynamic obstacle at {x}, {y}")
                break
                
            attempts += 1
            
    def _generate_mission_report(self, mission_time: float, success: bool, 
                               primary_result: SearchResult = None) -> Dict:
        """Generate comprehensive mission statistics."""
        report = {
            'success': success,
            'mission_time': mission_time,
            'fuel_consumed': self.max_fuel - self.state.fuel,
            'packages_delivered': self.state.packages_delivered,
            'final_position': self.state.position,
            'replanning_events': len(self.replanning_events),
            'replanning_details': self.replanning_events.copy()
        }
        
        if primary_result:
            report.update({
                'initial_algorithm': primary_result.algorithm_name,
                'initial_path_cost': primary_result.cost,
                'initial_nodes_expanded': primary_result.nodes_expanded,
                'initial_computation_time': primary_result.computation_time
            })
            
        return report
        
    def reset(self):
        """Reset agent to initial state."""
        self.state = AgentState(
            position=self.environment.start_pos or (0, 0), 
            fuel=self.max_fuel
        )
        self.performance_log.clear()
        self.replanning_events.clear()
        self.environment.current_time = 0