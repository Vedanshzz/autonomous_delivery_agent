#!/usr/bin/env python3
"""
Test runner for the Autonomous Delivery Agent project.
"""

import unittest
import sys
import os

# Add src directory to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src'))

# Import test modules
from tests.test_environment import TestGridEnvironment
from tests.test_algorithms import TestPathfindingAlgorithms, TestTemporalPlanning
from tests.test_agent import TestDeliveryAgent


def run_all_tests():
    """Run all unit tests."""
    # Create test suite
    loader = unittest.TestLoader()
    suite = unittest.TestSuite()
    
    # Add test cases
    suite.addTests(loader.loadTestsFromTestCase(TestGridEnvironment))
    suite.addTests(loader.loadTestsFromTestCase(TestPathfindingAlgorithms))
    suite.addTests(loader.loadTestsFromTestCase(TestTemporalPlanning))
    suite.addTests(loader.loadTestsFromTestCase(TestDeliveryAgent))
    
    # Run tests
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    
    # Return success status
    return result.wasSuccessful()


if __name__ == '__main__':
    print("Running Autonomous Delivery Agent Tests...")
    print("=" * 60)
    
    success = run_all_tests()
    
    print("=" * 60)
    if success:
        print("All tests passed!")
        sys.exit(0)
    else:
        print("Some tests failed!")
        sys.exit(1)