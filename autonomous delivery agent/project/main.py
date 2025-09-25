#!/usr/bin/env python3
"""
Main CLI interface for the Autonomous Delivery Agent.
Provides comprehensive testing and comparison of pathfinding algorithms.
"""

import argparse
import json
import time
import sys
import os
from pathlib import Path

# Add src directory to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src'))

from src.environment import GridEnvironment
from src.agent import DeliveryAgent
from src.algorithms import SearchResult
from src.visualization import EnvironmentVisualizer, PerformanceAnalyzer


def load_test_map(map_name: str) -> GridEnvironment:
    """Load a test map by name."""
    map_path = Path(f"test_maps/{map_name}.json")
    if not map_path.exists():
        raise FileNotFoundError(f"Map file not found: {map_path}")
    
    return GridEnvironment.load_from_file(str(map_path))


def run_single_algorithm(args):
    """Run a single algorithm on a specified map."""
    print(f"Loading map: {args.map}")
    environment = load_test_map(args.map)
    
    print(f"Map loaded: {environment.width}x{environment.height}")
    print(f"Start: {environment.start_pos}, Goal: {environment.goal_pos}")
    
    # Create and run agent
    agent = DeliveryAgent(environment)
    
    print(f"\nRunning algorithm: {args.algorithm}")
    result = agent.select_algorithm(args.algorithm)
    
    # Print results
    print(f"\n{'='*50}")
    print(f"RESULTS - {result.algorithm_name}")
    print(f"{'='*50}")
    print(f"Success: {'Yes' if result.success else 'No'}")
    if result.success:
        print(f"Path length: {len(result.path)} steps")
        print(f"Total cost: {result.cost}")
        print(f"Path: {' -> '.join(map(str, result.path))}")
    print(f"Nodes expanded: {result.nodes_expanded}")
    print(f"Computation time: {result.computation_time:.6f} seconds")
    
    # Visualize if requested
    if args.visualize:
        print("\nGenerating visualization...")
        visualizer = EnvironmentVisualizer(environment)
        path = result.path if result.success else None
        visualizer.plot_environment(path, save_path=args.save_path)
        
    return result


def run_algorithm_comparison(args):
    """Compare multiple algorithms on a specified map."""
    print(f"Loading map: {args.map}")
    environment = load_test_map(args.map)
    
    algorithms = args.algorithms if args.algorithms else [
        'bfs', 'ucs', 'a_star', 'hill_climbing', 'simulated_annealing'
    ]
    
    print(f"Comparing algorithms: {', '.join(algorithms)}")
    
    agent = DeliveryAgent(environment)
    results = {}
    
    for algorithm in algorithms:
        print(f"\nRunning {algorithm}...")
        
        # Reset agent for each algorithm
        agent.reset()
        
        try:
            result = agent.select_algorithm(algorithm)
            results[algorithm] = result
            
            status = "SUCCESS" if result.success else "FAILED"
            print(f"{algorithm}: {status} - Cost: {result.cost}, "
                  f"Nodes: {result.nodes_expanded}, Time: {result.computation_time:.4f}s")
                  
        except Exception as e:
            print(f"{algorithm}: ERROR - {str(e)}")
            
    # Display comparison table
    print(f"\n{'='*80}")
    print("ALGORITHM COMPARISON RESULTS")
    print(f"{'='*80}")
    print(f"{'Algorithm':<20} {'Success':<10} {'Cost':<10} {'Nodes':<12} {'Time (s)':<12} {'Path Length':<12}")
    print("-" * 80)
    
    for alg, result in results.items():
        success = "Yes" if result.success else "No"
        cost = f"{result.cost:.2f}" if result.success else "N/A"
        path_len = len(result.path) if result.success else "N/A"
        
        print(f"{alg:<20} {success:<10} {cost:<10} {result.nodes_expanded:<12} "
              f"{result.computation_time:.6f:<12} {path_len:<12}")
    
    # Generate visualizations if requested
    if args.visualize:
        print("\nGenerating comparison visualizations...")
        PerformanceAnalyzer.compare_algorithms(results, args.save_path)
        
        # Also show best path
        best_result = min((r for r in results.values() if r.success), 
                         key=lambda x: x.cost, default=None)
        if best_result:
            visualizer = EnvironmentVisualizer(environment)
            save_path = args.save_path.replace('.png', '_best_path.png') if args.save_path else None
            visualizer.plot_environment(best_result.path, save_path=save_path)
    
    return results


def run_dynamic_simulation(args):
    """Run a dynamic simulation with replanning."""
    print(f"Loading map: {args.map}")
    environment = load_test_map(args.map)
    
    print("Starting dynamic simulation with replanning...")
    agent = DeliveryAgent(environment)
    
    # Run mission with dynamic replanning
    mission_report = agent.simulate_mission(
        algorithm=args.algorithm, 
        enable_dynamic=True
    )
    
    # Display results
    print(f"\n{'='*60}")
    print("DYNAMIC SIMULATION RESULTS")
    print(f"{'='*60}")
    print(f"Mission Success: {'Yes' if mission_report['success'] else 'No'}")
    print(f"Total Mission Time: {mission_report['mission_time']:.2f} seconds")
    print(f"Fuel Consumed: {mission_report['fuel_consumed']:.1f}")
    print(f"Packages Delivered: {mission_report['packages_delivered']}")
    print(f"Final Position: {mission_report['final_position']}")
    print(f"Replanning Events: {mission_report['replanning_events']}")
    
    if mission_report['replanning_events'] > 0:
        print("\nReplanning Event Details:")
        for i, event in enumerate(mission_report['replanning_details']):
            print(f"  Event {i+1}: Time {event['time']}, "
                  f"Algorithm: {event.get('algorithm_used', 'N/A')}, "
                  f"Success: {'Yes' if event.get('success', False) else 'No'}")
    
    # Generate replanning analysis if requested
    if args.visualize and mission_report['replanning_events'] > 0:
        print("\nGenerating replanning analysis...")
        PerformanceAnalyzer.plot_replanning_analysis(
            mission_report['replanning_details'], 
            args.save_path
        )
        
    return mission_report


def run_comprehensive_benchmark(args):
    """Run comprehensive benchmarks across all maps and algorithms."""
    maps = ['small_map', 'medium_map', 'large_map', 'dynamic_map']
    algorithms = ['bfs', 'ucs', 'a_star', 'hill_climbing', 'simulated_annealing']
    
    print("Starting comprehensive benchmark...")
    print(f"Maps: {', '.join(maps)}")
    print(f"Algorithms: {', '.join(algorithms)}")
    
    all_results = []
    map_results = {}
    
    for map_name in maps:
        print(f"\n{'='*60}")
        print(f"TESTING MAP: {map_name}")
        print(f"{'='*60}")
        
        try:
            environment = load_test_map(map_name)
            agent = DeliveryAgent(environment)
            map_results[map_name] = {}
            
            for algorithm in algorithms:
                print(f"Running {algorithm} on {map_name}...")
                
                # Run multiple trials for statistical significance
                trials = 3 if algorithm in ['hill_climbing', 'simulated_annealing'] else 1
                trial_results = []
                
                for trial in range(trials):
                    agent.reset()
                    
                    try:
                        result = agent.select_algorithm(algorithm)
                        result.map_name = map_name
                        trial_results.append(result)
                        all_results.append(result)
                        
                    except Exception as e:
                        print(f"  Trial {trial+1}: ERROR - {str(e)}")
                
                # Store best result for this algorithm on this map
                if trial_results:
                    best_result = min((r for r in trial_results if r.success), 
                                    key=lambda x: x.cost, default=trial_results[0])
                    map_results[map_name][algorithm] = best_result
                    
                    status = "SUCCESS" if best_result.success else "FAILED"
                    print(f"  Best result: {status} - Cost: {best_result.cost}, "
                          f"Time: {best_result.computation_time:.4f}s")
                          
        except Exception as e:
            print(f"Error loading map {map_name}: {str(e)}")
            continue
    
    # Generate comprehensive analysis
    print(f"\n{'='*80}")
    print("COMPREHENSIVE BENCHMARK RESULTS")
    print(f"{'='*80}")
    
    # Success rate by algorithm
    algorithm_stats = {}
    for algorithm in algorithms:
        alg_results = [r for r in all_results if r.algorithm_name.lower().replace(' ', '_') == algorithm]
        successful = [r for r in alg_results if r.success]
        
        if alg_results:
            algorithm_stats[algorithm] = {
                'success_rate': len(successful) / len(alg_results) * 100,
                'avg_cost': sum(r.cost for r in successful) / len(successful) if successful else 0,
                'avg_nodes': sum(r.nodes_expanded for r in successful) / len(successful) if successful else 0,
                'avg_time': sum(r.computation_time for r in successful) / len(successful) if successful else 0
            }
    
    print(f"\n{'Algorithm':<20} {'Success Rate':<12} {'Avg Cost':<10} {'Avg Nodes':<12} {'Avg Time (s)':<12}")
    print("-" * 70)
    
    for alg, stats in algorithm_stats.items():
        print(f"{alg:<20} {stats['success_rate']:.1f}%{'':<7} {stats['avg_cost']:.2f}{'':<4} "
              f"{stats['avg_nodes']:.0f}{'':<6} {stats['avg_time']:.6f}")
    
    # Map-specific analysis
    print(f"\nMap-specific Performance Analysis:")
    print(f"{'Map':<15} {'Best Algorithm':<20} {'Cost':<10} {'Nodes':<12} {'Time (s)':<12}")
    print("-" * 70)
    
    for map_name, alg_results in map_results.items():
        if alg_results:
            best_alg = min(alg_results.items(), 
                          key=lambda x: x[1].cost if x[1].success else float('inf'))
            
            if best_alg[1].success:
                print(f"{map_name:<15} {best_alg[0]:<20} {best_alg[1].cost:.2f}{'':<4} "
                      f"{best_alg[1].nodes_expanded:<12} {best_alg[1].computation_time:.6f}")
            else:
                print(f"{map_name:<15} {'No solution found':<20} {'N/A':<10} {'N/A':<12} {'N/A':<12}")
    
    # Generate comprehensive visualizations
    if args.visualize:
        print("\nGenerating comprehensive analysis plots...")
        PerformanceAnalyzer.plot_performance_metrics(all_results, args.save_path)
    
    return all_results, map_results


def main():
    """Main CLI interface."""
    parser = argparse.ArgumentParser(
        description="Autonomous Delivery Agent - Pathfinding Algorithm Comparison",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python main.py single -m small_map -a a_star -v
  python main.py compare -m medium_map -v  
  python main.py dynamic -m dynamic_map -a adaptive -v
  python main.py benchmark -v --save-path results.png
        """
    )
    
    subparsers = parser.add_subparsers(dest='command', help='Available commands')
    
    # Single algorithm command
    single_parser = subparsers.add_parser('single', help='Run a single algorithm')
    single_parser.add_argument('-m', '--map', required=True, 
                              choices=['small_map', 'medium_map', 'large_map', 'dynamic_map'],
                              help='Map to use for testing')
    single_parser.add_argument('-a', '--algorithm', required=True,
                              choices=['bfs', 'ucs', 'a_star', 'temporal_a_star', 
                                      'hill_climbing', 'simulated_annealing'],
                              help='Algorithm to run')
    single_parser.add_argument('-v', '--visualize', action='store_true',
                              help='Generate visualization plots')
    single_parser.add_argument('--save-path', default=None,
                              help='Path to save visualization plots')
    
    # Algorithm comparison command
    compare_parser = subparsers.add_parser('compare', help='Compare multiple algorithms')
    compare_parser.add_argument('-m', '--map', required=True,
                               choices=['small_map', 'medium_map', 'large_map', 'dynamic_map'],
                               help='Map to use for comparison')
    compare_parser.add_argument('-a', '--algorithms', nargs='+', 
                               choices=['bfs', 'ucs', 'a_star', 'hill_climbing', 'simulated_annealing'],
                               help='Algorithms to compare (default: all)')
    compare_parser.add_argument('-v', '--visualize', action='store_true',
                               help='Generate comparison plots')
    compare_parser.add_argument('--save-path', default=None,
                               help='Path to save comparison plots')
    
    # Dynamic simulation command
    dynamic_parser = subparsers.add_parser('dynamic', help='Run dynamic simulation with replanning')
    dynamic_parser.add_argument('-m', '--map', required=True,
                               choices=['small_map', 'medium_map', 'large_map', 'dynamic_map'],
                               help='Map to use for simulation')
    dynamic_parser.add_argument('-a', '--algorithm', default='adaptive',
                               choices=['bfs', 'ucs', 'a_star', 'adaptive'],
                               help='Primary algorithm for planning')
    dynamic_parser.add_argument('-v', '--visualize', action='store_true',
                               help='Generate replanning analysis plots')
    dynamic_parser.add_argument('--save-path', default=None,
                               help='Path to save analysis plots')
    
    # Comprehensive benchmark command
    benchmark_parser = subparsers.add_parser('benchmark', help='Run comprehensive benchmarks')
    benchmark_parser.add_argument('-v', '--visualize', action='store_true',
                                 help='Generate comprehensive analysis plots')
    benchmark_parser.add_argument('--save-path', default=None,
                                 help='Path to save analysis plots')
    
    args = parser.parse_args()
    
    if not args.command:
        parser.print_help()
        return
    
    try:
        if args.command == 'single':
            run_single_algorithm(args)
        elif args.command == 'compare':
            run_algorithm_comparison(args)
        elif args.command == 'dynamic':
            run_dynamic_simulation(args)
        elif args.command == 'benchmark':
            run_comprehensive_benchmark(args)
            
    except KeyboardInterrupt:
        print("\nOperation cancelled by user.")
    except Exception as e:
        print(f"Error: {str(e)}")
        return 1
    
    return 0


if __name__ == "__main__":
    exit(main())