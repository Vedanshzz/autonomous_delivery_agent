"""
Visualization module for the autonomous delivery agent.
Provides plotting capabilities for paths, environments, and performance analysis.
"""

import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation
import numpy as np
from typing import List, Tuple, Dict, Optional
from .environment import GridEnvironment
from .algorithms import SearchResult


class EnvironmentVisualizer:
    """Visualizes the grid environment and agent paths."""
    
    def __init__(self, environment: GridEnvironment):
        self.environment = environment
        
    def plot_environment(self, path: List[Tuple[int, int]] = None, 
                        time_step: int = 0, save_path: str = None):
        """Plot the grid environment with optional path overlay."""
        fig, ax = plt.subplots(1, 1, figsize=(10, 10))
        
        # Create color map for different elements
        grid = np.zeros((self.environment.width, self.environment.height))
        
        # Set terrain costs
        for x in range(self.environment.width):
            for y in range(self.environment.height):
                if self.environment.is_blocked(x, y, time_step):
                    grid[x, y] = -1  # Obstacles
                else:
                    grid[x, y] = self.environment.get_cell_cost(x, y)
                    
        # Plot the grid
        im = ax.imshow(grid.T, cmap='terrain', origin='lower', alpha=0.7)
        
        # Add colorbar
        cbar = plt.colorbar(im, ax=ax)
        cbar.set_label('Terrain Cost (-1 = Obstacle)', rotation=270, labelpad=15)
        
        # Mark start and goal
        if self.environment.start_pos:
            ax.plot(self.environment.start_pos[0], self.environment.start_pos[1], 
                   'go', markersize=15, label='Start')
                   
        if self.environment.goal_pos:
            ax.plot(self.environment.goal_pos[0], self.environment.goal_pos[1], 
                   'r*', markersize=20, label='Goal')
                   
        # Plot moving obstacles
        for obstacle in self.environment.moving_obstacles:
            pos = self.environment.get_obstacle_position(obstacle, time_step)
            if pos != (-1, -1):
                ax.plot(pos[0], pos[1], 'mo', markersize=12, label='Moving Obstacle')
                
        # Plot path if provided
        if path:
            path_x, path_y = zip(*path)
            ax.plot(path_x, path_y, 'b-', linewidth=3, alpha=0.8, label='Path')
            
            # Add arrows to show direction
            for i in range(len(path) - 1):
                dx = path[i+1][0] - path[i][0]
                dy = path[i+1][1] - path[i][1]
                ax.arrow(path[i][0], path[i][1], dx*0.3, dy*0.3, 
                        head_width=0.1, head_length=0.1, fc='blue', ec='blue')
                        
        # Set labels and title
        ax.set_xlabel('X Coordinate')
        ax.set_ylabel('Y Coordinate')
        ax.set_title(f'Grid Environment at Time Step {time_step}')
        ax.legend()
        ax.grid(True, alpha=0.3)
        
        # Set equal aspect ratio
        ax.set_aspect('equal')
        
        plt.tight_layout()
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            
        plt.show()
        
    def animate_path_execution(self, path: List[Tuple[int, int]], 
                             save_path: str = None):
        """Create an animation of the agent following a path."""
        fig, ax = plt.subplots(1, 1, figsize=(10, 10))
        
        # Plot static environment
        grid = np.zeros((self.environment.width, self.environment.height))
        
        for x in range(self.environment.width):
            for y in range(self.environment.height):
                if self.environment.grid[x][y].is_obstacle:
                    grid[x, y] = -1
                else:
                    grid[x, y] = self.environment.grid[x][y].cost
                    
        ax.imshow(grid.T, cmap='terrain', origin='lower', alpha=0.7)
        
        # Mark start and goal
        if self.environment.start_pos:
            ax.plot(self.environment.start_pos[0], self.environment.start_pos[1], 
                   'go', markersize=15, label='Start')
                   
        if self.environment.goal_pos:
            ax.plot(self.environment.goal_pos[0], self.environment.goal_pos[1], 
                   'r*', markersize=20, label='Goal')
                   
        # Agent marker
        agent_marker, = ax.plot([], [], 'bo', markersize=12, label='Agent')
        trail_line, = ax.plot([], [], 'b--', alpha=0.5, label='Trail')
        
        ax.set_xlim(-0.5, self.environment.width - 0.5)
        ax.set_ylim(-0.5, self.environment.height - 0.5)
        ax.set_xlabel('X Coordinate')
        ax.set_ylabel('Y Coordinate')
        ax.set_title('Agent Path Execution')
        ax.legend()
        ax.grid(True, alpha=0.3)
        ax.set_aspect('equal')
        
        def animate(frame):
            if frame < len(path):
                # Update agent position
                x, y = path[frame]
                agent_marker.set_data([x], [y])
                
                # Update trail
                if frame > 0:
                    trail_x, trail_y = zip(*path[:frame+1])
                    trail_line.set_data(trail_x, trail_y)
                    
            return agent_marker, trail_line
            
        anim = FuncAnimation(fig, animate, frames=len(path), 
                           interval=500, blit=True, repeat=True)
                           
        if save_path:
            anim.save(save_path, writer='pillow', fps=2)
            
        plt.show()
        return anim


class PerformanceAnalyzer:
    """Analyzes and visualizes algorithm performance."""
    
    @staticmethod
    def compare_algorithms(results: Dict[str, SearchResult], save_path: str = None):
        """Compare multiple algorithm results in a comprehensive plot."""
        if not results:
            return
            
        # Prepare data
        algorithms = list(results.keys())
        costs = [results[alg].cost for alg in algorithms]
        nodes_expanded = [results[alg].nodes_expanded for alg in algorithms]
        computation_times = [results[alg].computation_time for alg in algorithms]
        
        # Create subplots
        fig, axes = plt.subplots(2, 2, figsize=(15, 12))
        
        # Path Cost Comparison
        axes[0, 0].bar(algorithms, costs, color='skyblue', alpha=0.7)
        axes[0, 0].set_title('Path Cost Comparison')
        axes[0, 0].set_ylabel('Total Cost')
        axes[0, 0].tick_params(axis='x', rotation=45)
        
        # Nodes Expanded Comparison
        axes[0, 1].bar(algorithms, nodes_expanded, color='lightcoral', alpha=0.7)
        axes[0, 1].set_title('Computational Efficiency')
        axes[0, 1].set_ylabel('Nodes Expanded')
        axes[0, 1].tick_params(axis='x', rotation=45)
        
        # Computation Time Comparison
        axes[1, 0].bar(algorithms, computation_times, color='lightgreen', alpha=0.7)
        axes[1, 0].set_title('Computation Time')
        axes[1, 0].set_ylabel('Time (seconds)')
        axes[1, 0].tick_params(axis='x', rotation=45)
        
        # Combined Efficiency Plot (Cost vs Time)
        axes[1, 1].scatter(computation_times, costs, c=nodes_expanded, 
                          s=100, alpha=0.7, cmap='viridis')
        axes[1, 1].set_xlabel('Computation Time (s)')
        axes[1, 1].set_ylabel('Path Cost')
        axes[1, 1].set_title('Cost vs Time (Size = Nodes Expanded)')
        
        # Add algorithm labels
        for i, alg in enumerate(algorithms):
            axes[1, 1].annotate(alg, (computation_times[i], costs[i]), 
                              xytext=(5, 5), textcoords='offset points')
                              
        plt.tight_layout()
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            
        plt.show()
        
    @staticmethod
    def plot_performance_metrics(results: List[SearchResult], save_path: str = None):
        """Plot detailed performance metrics over multiple runs."""
        if not results:
            return
            
        # Group results by algorithm
        algorithm_groups = {}
        for result in results:
            if result.algorithm_name not in algorithm_groups:
                algorithm_groups[result.algorithm_name] = []
            algorithm_groups[result.algorithm_name].append(result)
            
        # Create performance comparison
        fig, axes = plt.subplots(2, 2, figsize=(15, 12))
        
        metrics = ['cost', 'nodes_expanded', 'computation_time']
        colors = ['blue', 'red', 'green', 'orange', 'purple', 'brown']
        
        for i, (alg_name, alg_results) in enumerate(algorithm_groups.items()):
            color = colors[i % len(colors)]
            
            # Extract metrics
            costs = [r.cost for r in alg_results]
            nodes = [r.nodes_expanded for r in alg_results]
            times = [r.computation_time for r in alg_results]
            
            # Box plots for each metric
            axes[0, 0].boxplot([costs], positions=[i], widths=0.6, 
                              patch_artist=True, 
                              boxprops=dict(facecolor=color, alpha=0.7))
            axes[0, 1].boxplot([nodes], positions=[i], widths=0.6, 
                              patch_artist=True, 
                              boxprops=dict(facecolor=color, alpha=0.7))
            axes[1, 0].boxplot([times], positions=[i], widths=0.6, 
                              patch_artist=True, 
                              boxprops=dict(facecolor=color, alpha=0.7))
                              
        # Set labels and titles
        axes[0, 0].set_title('Path Cost Distribution')
        axes[0, 0].set_ylabel('Cost')
        axes[0, 0].set_xticks(range(len(algorithm_groups)))
        axes[0, 0].set_xticklabels(algorithm_groups.keys(), rotation=45)
        
        axes[0, 1].set_title('Nodes Expanded Distribution')
        axes[0, 1].set_ylabel('Nodes Expanded')
        axes[0, 1].set_xticks(range(len(algorithm_groups)))
        axes[0, 1].set_xticklabels(algorithm_groups.keys(), rotation=45)
        
        axes[1, 0].set_title('Computation Time Distribution')
        axes[1, 0].set_ylabel('Time (seconds)')
        axes[1, 0].set_xticks(range(len(algorithm_groups)))
        axes[1, 0].set_xticklabels(algorithm_groups.keys(), rotation=45)
        
        # Performance summary table
        axes[1, 1].axis('off')
        summary_data = []
        headers = ['Algorithm', 'Avg Cost', 'Avg Nodes', 'Avg Time (s)', 'Success Rate']
        
        for alg_name, alg_results in algorithm_groups.items():
            successful_results = [r for r in alg_results if r.success]
            if successful_results:
                avg_cost = np.mean([r.cost for r in successful_results])
                avg_nodes = np.mean([r.nodes_expanded for r in successful_results])
                avg_time = np.mean([r.computation_time for r in successful_results])
                success_rate = len(successful_results) / len(alg_results) * 100
                
                summary_data.append([
                    alg_name, f'{avg_cost:.2f}', f'{avg_nodes:.0f}', 
                    f'{avg_time:.4f}', f'{success_rate:.1f}%'
                ])
                
        table = axes[1, 1].table(cellText=summary_data, colLabels=headers,
                               cellLoc='center', loc='center')
        table.auto_set_font_size(False)
        table.set_fontsize(9)
        table.scale(1.2, 1.5)
        axes[1, 1].set_title('Performance Summary')
        
        plt.tight_layout()
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            
        plt.show()
        
    @staticmethod
    def plot_replanning_analysis(replanning_events: List[Dict], save_path: str = None):
        """Analyze and visualize replanning events."""
        if not replanning_events:
            print("No replanning events to analyze.")
            return
            
        fig, axes = plt.subplots(2, 2, figsize=(15, 10))
        
        # Extract data
        times = [event['time'] for event in replanning_events]
        algorithms_used = [event.get('algorithm_used', 'Unknown') for event in replanning_events]
        success_rates = [event.get('success', False) for event in replanning_events]
        computation_times = [event.get('computation_time', 0) for event in replanning_events]
        
        # Timeline of replanning events
        axes[0, 0].scatter(times, [1] * len(times), 
                          c=['green' if s else 'red' for s in success_rates],
                          s=100, alpha=0.7)
        axes[0, 0].set_xlabel('Time Step')
        axes[0, 0].set_ylabel('Replanning Events')
        axes[0, 0].set_title('Replanning Timeline')
        axes[0, 0].legend(['Success', 'Failure'])
        
        # Algorithm usage in replanning
        from collections import Counter
        alg_counts = Counter(algorithms_used)
        axes[0, 1].pie(alg_counts.values(), labels=alg_counts.keys(), autopct='%1.1f%%')
        axes[0, 1].set_title('Algorithm Usage in Replanning')
        
        # Success rate over time
        window_size = max(1, len(replanning_events) // 5)
        success_windows = []
        time_windows = []
        
        for i in range(0, len(replanning_events), window_size):
            window_events = replanning_events[i:i+window_size]
            success_rate = sum(event.get('success', False) for event in window_events) / len(window_events)
            avg_time = sum(event['time'] for event in window_events) / len(window_events)
            
            success_windows.append(success_rate * 100)
            time_windows.append(avg_time)
            
        axes[1, 0].plot(time_windows, success_windows, 'o-', linewidth=2, markersize=8)
        axes[1, 0].set_xlabel('Average Time Step')
        axes[1, 0].set_ylabel('Success Rate (%)')
        axes[1, 0].set_title('Replanning Success Rate Over Time')
        axes[1, 0].grid(True, alpha=0.3)
        
        # Computation time distribution
        axes[1, 1].hist(computation_times, bins=10, alpha=0.7, color='skyblue', edgecolor='black')
        axes[1, 1].set_xlabel('Computation Time (s)')
        axes[1, 1].set_ylabel('Frequency')
        axes[1, 1].set_title('Replanning Computation Time Distribution')
        axes[1, 1].grid(True, alpha=0.3)
        
        plt.tight_layout()
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            
        plt.show()