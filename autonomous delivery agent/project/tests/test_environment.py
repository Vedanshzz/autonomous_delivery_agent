"""
Unit tests for the GridEnvironment class.
"""

import unittest
import tempfile
import os
from src.environment import GridEnvironment, MovingObstacle


class TestGridEnvironment(unittest.TestCase):
    """Test cases for GridEnvironment functionality."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.env = GridEnvironment(10, 10)
        
    def test_environment_creation(self):
        """Test basic environment creation."""
        self.assertEqual(self.env.width, 10)
        self.assertEqual(self.env.height, 10)
        self.assertIsNone(self.env.start_pos)
        self.assertIsNone(self.env.goal_pos)
        
    def test_set_positions(self):
        """Test setting start and goal positions."""
        self.env.set_start(1, 2)
        self.env.set_goal(8, 9)
        
        self.assertEqual(self.env.start_pos, (1, 2))
        self.assertEqual(self.env.goal_pos, (8, 9))
        self.assertTrue(self.env.grid[1][2].is_start)
        self.assertTrue(self.env.grid[8][9].is_goal)
        
    def test_obstacles(self):
        """Test static obstacle functionality."""
        self.env.set_obstacle(3, 4, True)
        
        self.assertTrue(self.env.grid[3][4].is_obstacle)
        self.assertTrue(self.env.is_blocked(3, 4))
        self.assertFalse(self.env.is_blocked(3, 5))
        
    def test_terrain_costs(self):
        """Test terrain cost functionality."""
        self.env.set_cell_cost(2, 3, 5)
        
        self.assertEqual(self.env.get_cell_cost(2, 3), 5)
        self.assertEqual(self.env.get_cell_cost(2, 4), 1)  # Default cost
        
    def test_valid_positions(self):
        """Test position validation."""
        self.assertTrue(self.env.is_valid_position(0, 0))
        self.assertTrue(self.env.is_valid_position(9, 9))
        self.assertFalse(self.env.is_valid_position(-1, 0))
        self.assertFalse(self.env.is_valid_position(10, 0))
        self.assertFalse(self.env.is_valid_position(0, 10))
        
    def test_neighbors(self):
        """Test neighbor generation."""
        neighbors = self.env.get_neighbors(5, 5)
        expected = [(5, 6), (5, 4), (6, 5), (4, 5)]
        
        self.assertEqual(set(neighbors), set(expected))
        
        # Test with obstacle
        self.env.set_obstacle(5, 6, True)
        neighbors = self.env.get_neighbors(5, 5)
        self.assertNotIn((5, 6), neighbors)
        
    def test_moving_obstacles(self):
        """Test moving obstacle functionality."""
        obstacle = MovingObstacle(
            obstacle_id="test",
            positions=[(3, 3), (4, 3), (5, 3)],
            schedule=[1, 3, 5]
        )
        
        self.env.add_moving_obstacle(obstacle)
        
        # Test positions at different times
        pos1 = self.env.get_obstacle_position(obstacle, 1)
        pos2 = self.env.get_obstacle_position(obstacle, 3)
        pos3 = self.env.get_obstacle_position(obstacle, 5)
        
        self.assertEqual(pos1, (3, 3))
        self.assertEqual(pos2, (4, 3))
        self.assertEqual(pos3, (5, 3))
        
        # Test blocking
        self.assertTrue(self.env.is_blocked(3, 3, 1))
        self.assertFalse(self.env.is_blocked(3, 3, 0))
        
    def test_save_load(self):
        """Test save and load functionality."""
        # Set up environment
        self.env.set_start(0, 0)
        self.env.set_goal(9, 9)
        self.env.set_obstacle(3, 4, True)
        self.env.set_cell_cost(5, 6, 3)
        
        obstacle = MovingObstacle(
            obstacle_id="test",
            positions=[(2, 2), (3, 2)],
            schedule=[1, 2]
        )
        self.env.add_moving_obstacle(obstacle)
        
        # Save to temporary file
        with tempfile.NamedTemporaryFile(mode='w', suffix='.json', delete=False) as f:
            temp_file = f.name
            
        try:
            self.env.save_to_file(temp_file)
            
            # Load and compare
            loaded_env = GridEnvironment.load_from_file(temp_file)
            
            self.assertEqual(loaded_env.width, self.env.width)
            self.assertEqual(loaded_env.height, self.env.height)
            self.assertEqual(loaded_env.start_pos, self.env.start_pos)
            self.assertEqual(loaded_env.goal_pos, self.env.goal_pos)
            
            # Check obstacle
            self.assertTrue(loaded_env.is_blocked(3, 4))
            
            # Check terrain cost
            self.assertEqual(loaded_env.get_cell_cost(5, 6), 3)
            
            # Check moving obstacles
            self.assertEqual(len(loaded_env.moving_obstacles), 1)
            
        finally:
            os.unlink(temp_file)


if __name__ == '__main__':
    unittest.main()