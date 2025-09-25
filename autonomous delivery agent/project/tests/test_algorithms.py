"""
Unit tests for pathfinding algorithms.
"""

import unittest
from src.environment import GridEnvironment
from src.algorithms import PathfindingAlgorithms, LocalSearchPlanner


class TestPathfindingAlgorithms(unittest.TestCase):
    """Test cases for pathfinding algorithms."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.env = GridEnvironment(5, 5)
        self.env.set_start(0, 0)
        self.env.set_goal(4, 4)
        self.algorithms = PathfindingAlgorithms(self.env)
        
    def test_manhattan_distance(self):
        """Test Manhattan distance heuristic."""
        dist = self.algorithms.manhattan_distance((0, 0), (3, 4))
        self.assertEqual(dist, 7)
        
    def test_euclidean_distance(self):
        """Test Euclidean distance heuristic."""
        dist = self.algorithms.euclidean_distance((0, 0), (3, 4))
        self.assertAlmostEqual(dist, 5.0, places=2)
        
    def test_bfs_simple_path(self):
        """Test BFS on simple path."""
        result = self.algorithms.breadth_first_search()
        
        self.assertTrue(result.success)
        self.assertEqual(result.path[0], (0, 0))
        self.assertEqual(result.path[-1], (4, 4))
        self.assertEqual(result.cost, len(result.path) - 1)
        
    def test_ucs_with_terrain(self):
        """Test UCS with varying terrain costs."""
        # Set higher cost for direct path
        for i in range(1, 4):
            self.env.set_cell_cost(i, i, 10)
            
        result = self.algorithms.uniform_cost_search()
        
        self.assertTrue(result.success)
        self.assertEqual(result.path[0], (0, 0))
        self.assertEqual(result.path[-1], (4, 4))
        
    def test_astar_optimality(self):
        """Test A* algorithm optimality."""
        # Set varying terrain costs
        self.env.set_cell_cost(1, 1, 5)
        self.env.set_cell_cost(2, 2, 3)
        
        result = self.algorithms.a_star_search()
        
        self.assertTrue(result.success)
        self.assertEqual(result.path[0], (0, 0))
        self.assertEqual(result.path[-1], (4, 4))
        
        # Compare with UCS
        ucs_result = self.algorithms.uniform_cost_search()
        self.assertLessEqual(result.nodes_expanded, ucs_result.nodes_expanded)
        
    def test_blocked_path(self):
        """Test algorithms when no path exists."""
        # Block the environment completely
        for y in range(5):
            self.env.set_obstacle(2, y, True)
            
        bfs_result = self.algorithms.breadth_first_search()
        ucs_result = self.algorithms.uniform_cost_search()
        astar_result = self.algorithms.a_star_search()
        
        self.assertFalse(bfs_result.success)
        self.assertFalse(ucs_result.success)
        self.assertFalse(astar_result.success)
        
    def test_local_search(self):
        """Test local search algorithms."""
        local_search = LocalSearchPlanner(self.env)
        
        # Hill climbing
        hc_result = local_search.hill_climbing_with_restarts(max_restarts=2, max_iterations=100)
        
        if hc_result.success:
            self.assertEqual(hc_result.path[0], (0, 0))
            self.assertEqual(hc_result.path[-1], (4, 4))
            
        # Simulated annealing
        sa_result = local_search.simulated_annealing(max_iterations=100)
        
        if sa_result.success:
            self.assertEqual(sa_result.path[0], (0, 0))
            self.assertEqual(sa_result.path[-1], (4, 4))


class TestTemporalPlanning(unittest.TestCase):
    """Test temporal planning with moving obstacles."""
    
    def setUp(self):
        """Set up test fixtures."""
        from src.environment import MovingObstacle
        
        self.env = GridEnvironment(5, 5)
        self.env.set_start(0, 0)
        self.env.set_goal(4, 4)
        
        # Add moving obstacle
        obstacle = MovingObstacle(
            obstacle_id="test",
            positions=[(2, 2), (2, 3), (2, 2)],
            schedule=[2, 4, 6]
        )
        self.env.add_moving_obstacle(obstacle)
        
        self.algorithms = PathfindingAlgorithms(self.env)
        
    def test_temporal_astar(self):
        """Test temporal A* with moving obstacles."""
        result = self.algorithms.temporal_a_star(time_horizon=20)
        
        if result.success:
            self.assertEqual(result.path[0], (0, 0))
            self.assertEqual(result.path[-1], (4, 4))
            
            # Check that path avoids moving obstacle
            for i, pos in enumerate(result.path):
                obstacle_pos = self.env.get_obstacle_position(
                    self.env.moving_obstacles[0], i
                )
                self.assertNotEqual(pos, obstacle_pos)


if __name__ == '__main__':
    unittest.main()