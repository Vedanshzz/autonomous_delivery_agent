"""
Environment module for the autonomous delivery agent.
Handles grid representation, obstacles, and terrain costs.
"""

import json
import numpy as np
from typing import List, Tuple, Dict, Optional, Set
from dataclasses import dataclass
from copy import deepcopy


@dataclass
class GridCell:
    """Represents a single cell in the grid."""
    x: int
    y: int
    cost: int = 1
    is_obstacle: bool = False
    is_start: bool = False
    is_goal: bool = False


@dataclass
class MovingObstacle:
    """Represents a moving obstacle with a schedule."""
    obstacle_id: str
    positions: List[Tuple[int, int]]  # List of (x, y) positions over time
    schedule: List[int]  # Time steps for each position


class GridEnvironment:
    """
    2D Grid environment for the delivery agent.
    Supports static obstacles, varying terrain costs, and dynamic obstacles.
    """
    
    def __init__(self, width: int, height: int):
        self.width = width
        self.height = height
        self.grid = [[GridCell(x, y) for y in range(height)] for x in range(width)]
        self.start_pos: Optional[Tuple[int, int]] = None
        self.goal_pos: Optional[Tuple[int, int]] = None
        self.moving_obstacles: List[MovingObstacle] = []
        self.current_time = 0
        
    def set_cell_cost(self, x: int, y: int, cost: int):
        """Set the movement cost for a specific cell."""
        if self.is_valid_position(x, y):
            self.grid[x][y].cost = max(1, cost)  # Ensure cost >= 1
            
    def set_obstacle(self, x: int, y: int, is_obstacle: bool = True):
        """Set a cell as static obstacle."""
        if self.is_valid_position(x, y):
            self.grid[x][y].is_obstacle = is_obstacle
            
    def set_start(self, x: int, y: int):
        """Set the start position."""
        if self.is_valid_position(x, y):
            if self.start_pos:
                old_x, old_y = self.start_pos
                self.grid[old_x][old_y].is_start = False
            self.start_pos = (x, y)
            self.grid[x][y].is_start = True
            
    def set_goal(self, x: int, y: int):
        """Set the goal position."""
        if self.is_valid_position(x, y):
            if self.goal_pos:
                old_x, old_y = self.goal_pos
                self.grid[old_x][old_y].is_goal = False
            self.goal_pos = (x, y)
            self.grid[x][y].is_goal = True
            
    def add_moving_obstacle(self, obstacle: MovingObstacle):
        """Add a moving obstacle to the environment."""
        self.moving_obstacles.append(obstacle)
        
    def is_valid_position(self, x: int, y: int) -> bool:
        """Check if position is within grid bounds."""
        return 0 <= x < self.width and 0 <= y < self.height
        
    def is_blocked(self, x: int, y: int, time_step: int = None) -> bool:
        """Check if a position is blocked by static or dynamic obstacles."""
        if not self.is_valid_position(x, y):
            return True
            
        # Check static obstacles
        if self.grid[x][y].is_obstacle:
            return True
            
        # Check moving obstacles at the given time
        if time_step is not None:
            for obstacle in self.moving_obstacles:
                obstacle_pos = self.get_obstacle_position(obstacle, time_step)
                if obstacle_pos == (x, y):
                    return True
                    
        return False
        
    def get_obstacle_position(self, obstacle: MovingObstacle, time_step: int) -> Tuple[int, int]:
        """Get the position of a moving obstacle at a specific time step."""
        if not obstacle.schedule or not obstacle.positions:
            return (-1, -1)  # Invalid position if no schedule
            
        # Find the appropriate position based on time step
        for i, scheduled_time in enumerate(obstacle.schedule):
            if time_step <= scheduled_time:
                return obstacle.positions[i]
                
        # If past all scheduled times, return last position
        return obstacle.positions[-1]
        
    def get_cell_cost(self, x: int, y: int) -> int:
        """Get the movement cost for a cell."""
        if not self.is_valid_position(x, y):
            return float('inf')
        return self.grid[x][y].cost
        
    def get_neighbors(self, x: int, y: int, time_step: int = None) -> List[Tuple[int, int]]:
        """Get valid neighboring positions (4-connected)."""
        neighbors = []
        directions = [(0, 1), (0, -1), (1, 0), (-1, 0)]  # Up, Down, Right, Left
        
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if self.is_valid_position(nx, ny) and not self.is_blocked(nx, ny, time_step):
                neighbors.append((nx, ny))
                
        return neighbors
        
    def update_time(self, new_time: int):
        """Update the current time step for dynamic obstacle tracking."""
        self.current_time = new_time
        
    def save_to_file(self, filename: str):
        """Save environment to JSON file."""
        data = {
            'width': self.width,
            'height': self.height,
            'start': self.start_pos,
            'goal': self.goal_pos,
            'grid': [],
            'moving_obstacles': []
        }
        
        # Save grid data
        for x in range(self.width):
            for y in range(self.height):
                cell = self.grid[x][y]
                if cell.cost != 1 or cell.is_obstacle:
                    data['grid'].append({
                        'x': x, 'y': y, 
                        'cost': cell.cost, 
                        'obstacle': cell.is_obstacle
                    })
                    
        # Save moving obstacles
        for obstacle in self.moving_obstacles:
            data['moving_obstacles'].append({
                'id': obstacle.obstacle_id,
                'positions': obstacle.positions,
                'schedule': obstacle.schedule
            })
            
        with open(filename, 'w') as f:
            json.dump(data, f, indent=2)
            
    @classmethod
    def load_from_file(cls, filename: str) -> 'GridEnvironment':
        """Load environment from JSON file."""
        with open(filename, 'r') as f:
            data = json.load(f)
            
        env = cls(data['width'], data['height'])
        
        # Set start and goal
        if data['start']:
            env.set_start(*data['start'])
        if data['goal']:
            env.set_goal(*data['goal'])
            
        # Load grid data
        for cell_data in data.get('grid', []):
            x, y = cell_data['x'], cell_data['y']
            if cell_data.get('obstacle', False):
                env.set_obstacle(x, y, True)
            if cell_data.get('cost', 1) != 1:
                env.set_cell_cost(x, y, cell_data['cost'])
                
        # Load moving obstacles
        for obs_data in data.get('moving_obstacles', []):
            obstacle = MovingObstacle(
                obstacle_id=obs_data['id'],
                positions=obs_data['positions'],
                schedule=obs_data['schedule']
            )
            env.add_moving_obstacle(obstacle)
            
        return env
        
    def get_state_representation(self, time_step: int = None) -> np.ndarray:
        """Get a numpy array representation of the current environment state."""
        if time_step is None:
            time_step = self.current_time
            
        state = np.zeros((self.width, self.height), dtype=int)
        
        for x in range(self.width):
            for y in range(self.height):
                if self.is_blocked(x, y, time_step):
                    state[x, y] = -1  # Obstacle
                else:
                    state[x, y] = self.get_cell_cost(x, y)
                    
        return state
        
    def print_environment(self, path: List[Tuple[int, int]] = None, time_step: int = None):
        """Print a text representation of the environment."""
        if time_step is None:
            time_step = self.current_time
            
        print(f"\nEnvironment at time step {time_step}:")
        print("Legend: S=Start, G=Goal, #=Obstacle, *=Path, numbers=terrain cost")
        print("-" * (self.width * 2 + 1))
        
        for y in range(self.height - 1, -1, -1):  # Print from top to bottom
            line = "|"
            for x in range(self.width):
                if (x, y) == self.start_pos:
                    line += "S"
                elif (x, y) == self.goal_pos:
                    line += "G"
                elif self.is_blocked(x, y, time_step):
                    line += "#"
                elif path and (x, y) in path:
                    line += "*"
                else:
                    cost = self.get_cell_cost(x, y)
                    line += str(cost) if cost < 10 else "+"
                line += " "
            line += "|"
            print(line)
            
        print("-" * (self.width * 2 + 1))