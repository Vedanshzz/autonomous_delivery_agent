#!/usr/bin/env python3
"""
Interactive demo for the Autonomous Delivery Agent.
Demonstrates key features and capabilities.
"""

import time
import sys
import os

# Add src directory to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src'))

from src.environment import GridEnvironment, MovingObstacle
from src.agent import DeliveryAgent
from src.visualization import EnvironmentVisualizer, PerformanceAnalyzer


def demo_basic_pathfinding():
    """Demonstrate basic pathfinding algorithms."""
    print("=" * 60)
    print("DEMO 1: Basic Pathfinding Algorithms Comparison")
    print("=" * 60)
    
    # Load test environment
    env = GridEnvironment.load_from_file("test_maps/medium_map.json")
    agent = DeliveryAgent(env)
    
    print(f"Environment: {env.width}x{env.height}")
    print(f"Start: {env.start_pos}, Goal: {env.goal_pos}")
    print()
    
    # Test different algorithms
    algorithms = ['bfs', 'ucs', 'a_star']
    results = {}
    
    for alg in algorithms:
        print(f"Running {alg.upper()}...")
        agent.reset()
        
        start_time = time.time()
        result = agent.select_algorithm(alg)
        end_time = time.time()
        
        results[alg] = result
        
        if result.success:
            print(f"  ✓ Success! Path length: {len(result.path)}, Cost: {result.cost}")
        else:
            print(f"  ✗ Failed to find path")
            
        print(f"  Nodes expanded: {result.nodes_expanded}")
        print(f"  Time: {result.computation_time:.4f}s")
        print()
        
    # Show best result
    successful_results = {k: v for k, v in results.items() if v.success}
    if successful_results:
        best_alg = min(successful_results.keys(), key=lambda x: results[x].cost)
        print(f"Best algorithm: {best_alg.upper()} (cost: {results[best_alg].cost})")
        
        # Visualize best path
        visualizer = EnvironmentVisualizer(env)
        print("Generating visualization...")
        visualizer.plot_environment(results[best_alg].path)
    
    return results


def demo_dynamic_replanning():
    """Demonstrate dynamic replanning with moving obstacles."""
    print("=" * 60)
    print("DEMO 2: Dynamic Replanning with Moving Obstacles")
    print("=" * 60)
    
    # Load dynamic environment
    env = GridEnvironment.load_from_file("test_maps/dynamic_map.json")
    agent = DeliveryAgent(env)
    
    print(f"Environment: {env.width}x{env.height}")
    print(f"Moving obstacles: {len(env.moving_obstacles)}")
    print()
    
    # Show initial environment
    print("Initial environment state:")
    env.print_environment(time_step=0)
    
    # Plan initial path
    print("\nPlanning initial path with A*...")
    initial_result = agent.plan_path('temporal_a_star')
    
    if initial_result.success:
        print(f"Initial plan: {len(initial_result.path)} steps, cost {initial_result.cost}")
        print("Path:", " -> ".join(map(str, initial_result.path[:5])), "... (truncated)")
        
        # Show environment at different time steps
        for t in [0, 3, 6]:
            print(f"\nEnvironment at time {t}:")
            env.print_environment(time_step=t)
            
        # Simulate mission
        print("\nSimulating mission with dynamic replanning...")
        mission_report = agent.simulate_mission('adaptive', enable_dynamic=True)
        
        print(f"\nMission Results:")
        print(f"Success: {'Yes' if mission_report['success'] else 'No'}")
        print(f"Replanning events: {mission_report['replanning_events']}")
        print(f"Fuel consumed: {mission_report['fuel_consumed']:.1f}")
        
    else:
        print("Failed to find initial path!")


def demo_local_search():
    """Demonstrate local search algorithms."""
    print("=" * 60)
    print("DEMO 3: Local Search Algorithms")
    print("=" * 60)
    
    # Create a challenging environment for local search
    env = GridEnvironment(15, 15)
    env.set_start(0, 0)
    env.set_goal(14, 14)
    
    # Add obstacles to create a maze-like structure
    obstacles = [
        (3, 3), (3, 4), (3, 5), (3, 6), (3, 7),
        (7, 2), (7, 3), (7, 4), (7, 5),
        (11, 8), (11, 9), (11, 10), (11, 11),
        (5, 12), (6, 12), (7, 12), (8, 12)
    ]
    
    for x, y in obstacles:
        env.set_obstacle(x, y, True)
        
    # Add varying terrain costs
    for x in range(8, 12):
        for y in range(5, 9):
            env.set_cell_cost(x, y, 3)
            
    agent = DeliveryAgent(env)
    
    print(f"Environment: {env.width}x{env.height}")
    print(f"Obstacles: {len(obstacles)}")
    print()
    
    # Compare systematic vs local search
    algorithms = ['a_star', 'hill_climbing', 'simulated_annealing']
    results = {}
    
    for alg in algorithms:
        print(f"Running {alg.replace('_', ' ').title()}...")
        agent.reset()
        
        result = agent.select_algorithm(alg)
        results[alg] = result
        
        if result.success:
            print(f"  ✓ Success! Cost: {result.cost}")
        else:
            print(f"  ✗ No solution found")
            
        print(f"  Computation time: {result.computation_time:.4f}s")
        print(f"  Iterations/Nodes: {result.nodes_expanded}")
        print()
        
    # Show comparison
    successful = {k: v for k, v in results.items() if v.success}
    if successful:
        print("Algorithm Performance Comparison:")
        for alg, result in successful.items():
            print(f"  {alg.replace('_', ' ').title():<20} Cost: {result.cost:.2f}, Time: {result.computation_time:.4f}s")


def demo_adaptive_agent():
    """Demonstrate adaptive agent behavior."""
    print("=" * 60)
    print("DEMO 4: Adaptive Agent Intelligence")
    print("=" * 60)
    
    # Test on different map types
    maps = [
        ('small_map', 'Small environment'),
        ('medium_map', 'Medium with obstacles'),
        ('large_map', 'Large complex environment'),
        ('dynamic_map', 'Dynamic obstacles')
    ]
    
    for map_name, description in maps:
        print(f"\nTesting on {description}...")
        env = GridEnvironment.load_from_file(f"test_maps/{map_name}.json")
        agent = DeliveryAgent(env)
        
        # Let agent choose algorithm adaptively
        result = agent.adaptive_planning()
        
        print(f"  Selected algorithm: {result.algorithm_name}")
        print(f"  Success: {'Yes' if result.success else 'No'}")
        if result.success:
            print(f"  Cost: {result.cost}, Time: {result.computation_time:.4f}s")
            
    print("\nAdaptive agent successfully analyzed different environments")
    print("and selected appropriate algorithms based on characteristics!")


def main():
    """Run interactive demo."""
    print("Autonomous Delivery Agent - Interactive Demo")
    print("This demo showcases the key features and capabilities")
    print("of the pathfinding algorithms and intelligent agent.")
    print()
    
    demos = [
        ("1", "Basic Pathfinding Comparison", demo_basic_pathfinding),
        ("2", "Dynamic Replanning", demo_dynamic_replanning),
        ("3", "Local Search Methods", demo_local_search),
        ("4", "Adaptive Agent Intelligence", demo_adaptive_agent),
        ("A", "Run All Demos", None)
    ]
    
    # Show menu
    print("Available demos:")
    for code, title, _ in demos:
        print(f"  {code}: {title}")
    print("  Q: Quit")
    print()
    
    while True:
        choice = input("Select demo (1-4, A, or Q): ").strip().upper()
        
        if choice == 'Q':
            print("Thanks for trying the demo!")
            break
        elif choice == 'A':
            # Run all demos
            for code, title, func in demos[:-1]:  # Exclude "All" option
                if func:
                    print(f"\n\nRunning Demo {code}: {title}")
                    time.sleep(1)
                    func()
                    input("\nPress Enter to continue to next demo...")
        else:
            # Run specific demo
            demo_func = next((func for code, title, func in demos if code == choice), None)
            if demo_func:
                demo_func()
                input("\nPress Enter to return to menu...")
            else:
                print("Invalid choice. Please select 1-4, A, or Q.")
        
        print()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nDemo interrupted by user. Goodbye!")
    except Exception as e:
        print(f"Error during demo: {str(e)}")