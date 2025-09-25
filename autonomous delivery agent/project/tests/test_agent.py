"""
Unit tests for the DeliveryAgent class.
"""

import unittest
from src.environment import GridEnvironment
from src.agent import DeliveryAgent


class TestDeliveryAgent(unittest.TestCase):
    """Test cases for DeliveryAgent functionality."""
    
    def setUp(self):
        """Set up test fixtures."""
        self.env = GridEnvironment(8, 8)
        self.env.set_start(0, 0)
        self.env.set_goal(7, 7)
        self.agent = DeliveryAgent(self.env, max_fuel=100.0)
        
    def test_agent_initialization(self):
        """Test agent initialization."""
        self.assertEqual(self.agent.state.position, (0, 0))
        self.assertEqual(self.agent.state.fuel, 100.0)
        self.assertEqual(self.agent.state.packages_delivered, 0)
        
    def test_algorithm_selection(self):
        """Test algorithm selection and execution."""
        algorithms = ['bfs', 'ucs', 'a_star']
        
        for alg in algorithms:
            result = self.agent.select_algorithm(alg)
            
            self.assertIsNotNone(result)
            self.assertEqual(result.algorithm_name.lower().replace(' ', '_'), alg)
            
    def test_path_execution(self):
        """Test path execution."""
        # Plan a path
        result = self.agent.plan_path('a_star')
        
        if result.success:
            # Execute the path
            success = self.agent.execute_plan(result.path, check_dynamic=False)
            
            if success:
                self.assertEqual(self.agent.state.position, (7, 7))
                self.assertEqual(self.agent.state.packages_delivered, 1)
                self.assertLess(self.agent.state.fuel, 100.0)
                
    def test_adaptive_planning(self):
        """Test adaptive planning algorithm selection."""
        result = self.agent.adaptive_planning()
        
        self.assertIsNotNone(result)
        self.assertIn(result.algorithm_name.lower(), 
                     ['bfs', 'ucs', 'a*', 'temporal a*'])
        
    def test_agent_reset(self):
        """Test agent state reset."""
        # Modify agent state
        self.agent.state.fuel = 50.0
        self.agent.state.packages_delivered = 2
        self.agent.state.position = (5, 5)
        
        # Reset
        self.agent.reset()
        
        self.assertEqual(self.agent.state.position, (0, 0))
        self.assertEqual(self.agent.state.fuel, 100.0)
        self.assertEqual(self.agent.state.packages_delivered, 0)
        
    def test_fuel_consumption(self):
        """Test fuel consumption during path execution."""
        # Set higher terrain costs
        for i in range(1, 8):
            for j in range(1, 8):
                self.env.set_cell_cost(i, j, 3)
                
        result = self.agent.plan_path('ucs')
        
        if result.success:
            initial_fuel = self.agent.state.fuel
            success = self.agent.execute_plan(result.path, check_dynamic=False)
            
            if success:
                fuel_consumed = initial_fuel - self.agent.state.fuel
                self.assertGreater(fuel_consumed, len(result.path) - 1)  # More than minimum cost


if __name__ == '__main__':
    unittest.main()