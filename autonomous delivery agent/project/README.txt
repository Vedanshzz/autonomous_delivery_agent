# Autonomous Delivery Agent

A comprehensive implementation of an autonomous delivery agent that navigates a 2D grid city using multiple pathfinding algorithms. The system demonstrates rational decision-making, handles dynamic obstacles, and provides detailed performance analysis.

## Features

- **Multiple Pathfinding Algorithms:**
  - Breadth-First Search (BFS)
  - Uniform Cost Search (UCS)
  - A* with admissible heuristics
  - Temporal A* for dynamic obstacles
  - Hill Climbing with random restarts
  - Simulated Annealing

- **Intelligent Environment Modeling:**
  - Static obstacles and varying terrain costs
  - Dynamic moving obstacles with schedules
  - 4-connected movement (up/down/left/right)
  - Comprehensive grid representation

- **Rational Agent Design:**
  - Adaptive algorithm selection based on environment
  - Dynamic replanning when obstacles appear
  - Fuel and time constraint optimization
  - Performance tracking and analysis

- **Comprehensive Testing:**
  - 4+ test maps (small, medium, large, dynamic)
  - Extensive unit test coverage
  - Performance benchmarking tools
  - Visualization capabilities

## Installation

### Prerequisites

- Python 3.8 or higher
- pip package manager

### Setup

1. Clone or download the project files

2. Install dependencies:
```bash
pip install -r requirements.txt
```

3. Run tests to verify installation:
```bash
python run_tests.py
```

## Usage

### Command Line Interface

The main CLI provides several commands for testing and analysis:

#### Run Single Algorithm
```bash
# Test A* on medium map with visualization
python main.py single -m medium_map -a a_star -v

# Test BFS on small map
python main.py single -m small_map -a bfs
```

#### Compare Multiple Algorithms
```bash
# Compare all algorithms on large map
python main.py compare -m large_map -v

# Compare specific algorithms
python main.py compare -m medium_map -a bfs ucs a_star -v
```

#### Dynamic Simulation with Replanning
```bash
# Run adaptive agent with dynamic replanning
python main.py dynamic -m dynamic_map -a adaptive -v

# Test specific algorithm with dynamic obstacles
python main.py dynamic -m dynamic_map -a a_star -v
```

#### Comprehensive Benchmark
```bash
# Run full benchmark across all maps and algorithms
python main.py benchmark -v --save-path results.png
```

### Interactive Demo

Run the interactive demonstration:
```bash
python demo.py
```

The demo showcases:
1. Basic pathfinding algorithm comparison
2. Dynamic replanning with moving obstacles
3. Local search optimization methods  
4. Adaptive agent intelligence

### Python API

```python
from src.environment import GridEnvironment
from src.agent import DeliveryAgent

# Load environment
env = GridEnvironment.load_from_file("test_maps/medium_map.json")

# Create agent
agent = DeliveryAgent(env, max_fuel=1000.0)

# Plan path using A*
result = agent.plan_path("a_star")

# Execute mission with adaptive planning
mission_report = agent.simulate_mission("adaptive", enable_dynamic=True)
```

## Test Maps

### Small Map (8x8)
- Basic obstacles and terrain variation
- Ideal for algorithm verification
- Fast execution for testing

### Medium Map (15x15) 
- Moderate complexity with obstacle clusters
- Varied terrain costs
- Good for performance comparison

### Large Map (25x25)
- Complex obstacle patterns
- Multiple terrain types
- Stress testing for algorithms

### Dynamic Map (12x12)
- Moving obstacles with schedules
- Tests dynamic replanning capabilities
- Demonstrates temporal planning

## Algorithm Analysis

### When Each Algorithm Performs Best

**Breadth-First Search (BFS):**
- Small, uniform-cost environments
- When path length matters more than cost
- Simple obstacle patterns

**Uniform Cost Search (UCS):**
- High terrain cost variation
- When optimal cost is critical
- Fuel-constrained scenarios

**A* Search:**
- Medium to large environments
- Balanced performance needs
- Most general-purpose algorithm

**Temporal A*:**
- Dynamic obstacles present
- Time-critical planning
- Moving obstacle avoidance

**Hill Climbing:**
- Quick approximate solutions needed
- Local optimization sufficient
- Real-time replanning scenarios

**Simulated Annealing:**
- Escaping local optima important
- Complex terrain landscapes
- When computation time available

## Architecture

```
src/
├── __init__.py          # Package initialization
├── environment.py       # Grid environment and obstacles
├── algorithms.py        # Pathfinding algorithms
├── agent.py            # Intelligent delivery agent
└── visualization.py     # Plotting and analysis tools

test_maps/              # Test environment definitions
├── small_map.json
├── medium_map.json
├── large_map.json
└── dynamic_map.json

tests/                  # Unit test suite
├── __init__.py
├── test_environment.py
├── test_algorithms.py
└── test_agent.py
```

## Performance Metrics

The system tracks comprehensive performance metrics:

- **Path Cost:** Total movement cost considering terrain
- **Nodes Expanded:** Computational efficiency measure
- **Computation Time:** Algorithm execution time
- **Success Rate:** Reliability across different scenarios
- **Replanning Events:** Dynamic adaptation frequency

## Dynamic Replanning

The system demonstrates dynamic replanning capabilities:

1. **Obstacle Detection:** Monitors for new obstacles during execution
2. **Replanning Trigger:** Initiates replanning when path becomes invalid
3. **Algorithm Selection:** Chooses appropriate algorithm for replanning
4. **Fallback Strategies:** Uses local search if systematic methods fail
5. **Performance Logging:** Tracks all replanning events for analysis

## Example Results

```
ALGORITHM COMPARISON RESULTS
================================================================================
Algorithm            Success    Cost       Nodes        Time (s)     Path Length
--------------------------------------------------------------------------------
bfs                  Yes        14.00      45           0.002547     15
ucs                  Yes        12.00      38           0.003012     13  
a_star               Yes        12.00      22           0.001834     13
hill_climbing        Yes        15.00      150          0.045231     16
simulated_annealing  Yes        13.00      200          0.067845     14
```

## Contributing

1. Follow PEP 8 style guidelines
2. Add unit tests for new features
3. Update documentation as needed
4. Test on all provided maps


License
This project is provided for educational and research purposes.

Authors
Vedansh Gupta (24BCE10776)

Autonomous Delivery Agent Development Team