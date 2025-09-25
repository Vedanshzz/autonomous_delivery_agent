import React, { useState, useEffect, useCallback } from 'react';
import { Play, Pause, RotateCcw, Settings, MapPin, Target, Zap, Clock, TrendingUp, Activity } from 'lucide-react';

// Types
interface GridCell {
  x: number;
  y: number;
  cost: number;
  isObstacle: boolean;
  isStart: boolean;
  isGoal: boolean;
  isPath: boolean;
  isAgent: boolean;
}

interface AlgorithmResult {
  name: string;
  path: [number, number][];
  cost: number;
  nodesExpanded: number;
  computationTime: number;
  success: boolean;
}

interface GridEnvironment {
  width: number;
  height: number;
  grid: GridCell[][];
  start: [number, number];
  goal: [number, number];
}

// Algorithm implementations
class PathfindingAlgorithms {
  private environment: GridEnvironment;

  constructor(environment: GridEnvironment) {
    this.environment = environment;
  }

  manhattanDistance(pos1: [number, number], pos2: [number, number]): number {
    return Math.abs(pos1[0] - pos2[0]) + Math.abs(pos1[1] - pos2[1]);
  }

  getNeighbors(x: number, y: number): [number, number][] {
    const neighbors: [number, number][] = [];
    const directions = [[0, 1], [0, -1], [1, 0], [-1, 0]];
    
    for (const [dx, dy] of directions) {
      const nx = x + dx;
      const ny = y + dy;
      
      if (nx >= 0 && nx < this.environment.width && 
          ny >= 0 && ny < this.environment.height && 
          !this.environment.grid[nx][ny].isObstacle) {
        neighbors.push([nx, ny]);
      }
    }
    
    return neighbors;
  }

  reconstructPath(cameFrom: Map<string, [number, number]>, current: [number, number]): [number, number][] {
    const path: [number, number][] = [current];
    let currentKey = `${current[0]},${current[1]}`;
    
    while (cameFrom.has(currentKey)) {
      current = cameFrom.get(currentKey)!;
      path.unshift(current);
      currentKey = `${current[0]},${current[1]}`;
    }
    
    return path;
  }

  breadthFirstSearch(): AlgorithmResult {
    const startTime = performance.now();
    const start = this.environment.start;
    const goal = this.environment.goal;
    
    const queue: [number, number][] = [start];
    const visited = new Set<string>();
    const cameFrom = new Map<string, [number, number]>();
    let nodesExpanded = 0;
    
    visited.add(`${start[0]},${start[1]}`);
    
    while (queue.length > 0) {
      const current = queue.shift()!;
      nodesExpanded++;
      
      if (current[0] === goal[0] && current[1] === goal[1]) {
        const path = this.reconstructPath(cameFrom, current);
        return {
          name: 'BFS',
          path,
          cost: path.length - 1,
          nodesExpanded,
          computationTime: performance.now() - startTime,
          success: true
        };
      }
      
      for (const neighbor of this.getNeighbors(current[0], current[1])) {
        const neighborKey = `${neighbor[0]},${neighbor[1]}`;
        if (!visited.has(neighborKey)) {
          visited.add(neighborKey);
          cameFrom.set(neighborKey, current);
          queue.push(neighbor);
        }
      }
    }
    
    return {
      name: 'BFS',
      path: [],
      cost: 0,
      nodesExpanded,
      computationTime: performance.now() - startTime,
      success: false
    };
  }

  aStarSearch(): AlgorithmResult {
    const startTime = performance.now();
    const start = this.environment.start;
    const goal = this.environment.goal;
    
    const openSet: [number, number][] = [start];
    const cameFrom = new Map<string, [number, number]>();
    const gScore = new Map<string, number>();
    const fScore = new Map<string, number>();
    let nodesExpanded = 0;
    
    gScore.set(`${start[0]},${start[1]}`, 0);
    fScore.set(`${start[0]},${start[1]}`, this.manhattanDistance(start, goal));
    
    while (openSet.length > 0) {
      // Find node with lowest fScore
      let current = openSet[0];
      let currentIndex = 0;
      
      for (let i = 1; i < openSet.length; i++) {
        const currentKey = `${openSet[i][0]},${openSet[i][1]}`;
        const bestKey = `${current[0]},${current[1]}`;
        if ((fScore.get(currentKey) || Infinity) < (fScore.get(bestKey) || Infinity)) {
          current = openSet[i];
          currentIndex = i;
        }
      }
      
      openSet.splice(currentIndex, 1);
      nodesExpanded++;
      
      if (current[0] === goal[0] && current[1] === goal[1]) {
        const path = this.reconstructPath(cameFrom, current);
        const totalCost = path.reduce((sum, pos, i) => {
          if (i === 0) return 0;
          return sum + this.environment.grid[pos[0]][pos[1]].cost;
        }, 0);
        
        return {
          name: 'A*',
          path,
          cost: totalCost,
          nodesExpanded,
          computationTime: performance.now() - startTime,
          success: true
        };
      }
      
      for (const neighbor of this.getNeighbors(current[0], current[1])) {
        const neighborKey = `${neighbor[0]},${neighbor[1]}`;
        const currentKey = `${current[0]},${current[1]}`;
        const tentativeGScore = (gScore.get(currentKey) || 0) + this.environment.grid[neighbor[0]][neighbor[1]].cost;
        
        if (tentativeGScore < (gScore.get(neighborKey) || Infinity)) {
          cameFrom.set(neighborKey, current);
          gScore.set(neighborKey, tentativeGScore);
          fScore.set(neighborKey, tentativeGScore + this.manhattanDistance(neighbor, goal));
          
          if (!openSet.some(pos => pos[0] === neighbor[0] && pos[1] === neighbor[1])) {
            openSet.push(neighbor);
          }
        }
      }
    }
    
    return {
      name: 'A*',
      path: [],
      cost: 0,
      nodesExpanded,
      computationTime: performance.now() - startTime,
      success: false
    };
  }

  uniformCostSearch(): AlgorithmResult {
    const startTime = performance.now();
    const start = this.environment.start;
    const goal = this.environment.goal;
    
    const openSet: Array<{pos: [number, number], cost: number}> = [{pos: start, cost: 0}];
    const visited = new Set<string>();
    const cameFrom = new Map<string, [number, number]>();
    let nodesExpanded = 0;
    
    while (openSet.length > 0) {
      // Sort by cost and get lowest
      openSet.sort((a, b) => a.cost - b.cost);
      const current = openSet.shift()!;
      const currentKey = `${current.pos[0]},${current.pos[1]}`;
      
      if (visited.has(currentKey)) continue;
      visited.add(currentKey);
      nodesExpanded++;
      
      if (current.pos[0] === goal[0] && current.pos[1] === goal[1]) {
        const path = this.reconstructPath(cameFrom, current.pos);
        return {
          name: 'UCS',
          path,
          cost: current.cost,
          nodesExpanded,
          computationTime: performance.now() - startTime,
          success: true
        };
      }
      
      for (const neighbor of this.getNeighbors(current.pos[0], current.pos[1])) {
        const neighborKey = `${neighbor[0]},${neighbor[1]}`;
        if (!visited.has(neighborKey)) {
          const newCost = current.cost + this.environment.grid[neighbor[0]][neighbor[1]].cost;
          cameFrom.set(neighborKey, current.pos);
          openSet.push({pos: neighbor, cost: newCost});
        }
      }
    }
    
    return {
      name: 'UCS',
      path: [],
      cost: 0,
      nodesExpanded,
      computationTime: performance.now() - startTime,
      success: false
    };
  }
}

// Grid component
const GridVisualization: React.FC<{
  environment: GridEnvironment;
  agentPosition?: [number, number];
  onCellClick?: (x: number, y: number) => void;
}> = ({ environment, agentPosition, onCellClick }) => {
  const cellSize = 30;
  
  const getCellColor = (cell: GridCell, x: number, y: number) => {
    if (agentPosition && agentPosition[0] === x && agentPosition[1] === y) {
      return 'bg-blue-500 border-blue-600';
    }
    if (cell.isStart) return 'bg-green-500 border-green-600';
    if (cell.isGoal) return 'bg-red-500 border-red-600';
    if (cell.isObstacle) return 'bg-gray-800 border-gray-900';
    if (cell.isPath) return 'bg-blue-200 border-blue-300';
    
    // Terrain cost coloring
    if (cell.cost > 1) {
      const intensity = Math.min(cell.cost / 5, 1);
      return `bg-yellow-${Math.round(intensity * 400) + 100} border-yellow-${Math.round(intensity * 400) + 200}`;
    }
    
    return 'bg-white border-gray-300 hover:bg-gray-50';
  };
  
  return (
    <div className="inline-block p-4 bg-gray-100 rounded-lg shadow-inner">
      <div 
        className="grid gap-0.5"
        style={{
          gridTemplateColumns: `repeat(${environment.width}, ${cellSize}px)`,
          gridTemplateRows: `repeat(${environment.height}, ${cellSize}px)`
        }}
      >
        {environment.grid.map((row, x) =>
          row.map((cell, y) => (
            <div
              key={`${x}-${y}`}
              className={`
                border cursor-pointer transition-all duration-200 flex items-center justify-center text-xs font-bold
                ${getCellColor(cell, x, y)}
              `}
              style={{ width: cellSize, height: cellSize }}
              onClick={() => onCellClick?.(x, y)}
              title={`(${x}, ${y}) - Cost: ${cell.cost}`}
            >
              {agentPosition && agentPosition[0] === x && agentPosition[1] === y && (
                <div className="w-4 h-4 bg-white rounded-full border-2 border-blue-700"></div>
              )}
              {cell.isStart && <MapPin className="w-4 h-4 text-white" />}
              {cell.isGoal && <Target className="w-4 h-4 text-white" />}
              {cell.cost > 1 && !cell.isStart && !cell.isGoal && !cell.isObstacle && (
                <span className="text-gray-700">{cell.cost}</span>
              )}
            </div>
          ))
        )}
      </div>
    </div>
  );
};

// Algorithm comparison component
const AlgorithmComparison: React.FC<{ results: AlgorithmResult[] }> = ({ results }) => {
  if (results.length === 0) return null;
  
  return (
    <div className="bg-white rounded-lg shadow-lg p-6">
      <h3 className="text-xl font-bold mb-4 flex items-center">
        <TrendingUp className="w-5 h-5 mr-2 text-blue-600" />
        Algorithm Performance Comparison
      </h3>
      
      <div className="overflow-x-auto">
        <table className="w-full text-sm">
          <thead>
            <tr className="border-b">
              <th className="text-left py-2 px-3">Algorithm</th>
              <th className="text-left py-2 px-3">Success</th>
              <th className="text-left py-2 px-3">Path Cost</th>
              <th className="text-left py-2 px-3">Path Length</th>
              <th className="text-left py-2 px-3">Nodes Expanded</th>
              <th className="text-left py-2 px-3">Time (ms)</th>
            </tr>
          </thead>
          <tbody>
            {results.map((result, index) => (
              <tr key={index} className="border-b hover:bg-gray-50">
                <td className="py-2 px-3 font-medium">{result.name}</td>
                <td className="py-2 px-3">
                  <span className={`px-2 py-1 rounded text-xs ${
                    result.success ? 'bg-green-100 text-green-800' : 'bg-red-100 text-red-800'
                  }`}>
                    {result.success ? 'Success' : 'Failed'}
                  </span>
                </td>
                <td className="py-2 px-3">{result.success ? result.cost.toFixed(1) : 'N/A'}</td>
                <td className="py-2 px-3">{result.success ? result.path.length : 'N/A'}</td>
                <td className="py-2 px-3">{result.nodesExpanded}</td>
                <td className="py-2 px-3">{result.computationTime.toFixed(2)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
};

// Main App component
function App() {
  const [environment, setEnvironment] = useState<GridEnvironment>(() => {
    const width = 12;
    const height = 12;
    const grid: GridCell[][] = [];
    
    for (let x = 0; x < width; x++) {
      grid[x] = [];
      for (let y = 0; y < height; y++) {
        grid[x][y] = {
          x, y,
          cost: 1,
          isObstacle: false,
          isStart: x === 1 && y === 1,
          isGoal: x === width - 2 && y === height - 2,
          isPath: false,
          isAgent: false
        };
      }
    }
    
    // Add some obstacles
    const obstacles = [
      [3, 3], [3, 4], [3, 5], [4, 3], [5, 3],
      [7, 7], [7, 8], [8, 7], [8, 8],
      [2, 8], [3, 8], [4, 8]
    ];
    
    obstacles.forEach(([x, y]) => {
      if (grid[x] && grid[x][y]) {
        grid[x][y].isObstacle = true;
      }
    });
    
    // Add terrain with different costs
    const terrainCosts = [
      [6, 2, 3], [7, 2, 3], [8, 2, 3],
      [2, 6, 2], [3, 6, 2], [4, 6, 2],
      [9, 9, 4], [9, 10, 4], [10, 9, 4]
    ];
    
    terrainCosts.forEach(([x, y, cost]) => {
      if (grid[x] && grid[x][y] && !grid[x][y].isObstacle) {
        grid[x][y].cost = cost;
      }
    });
    
    return {
      width,
      height,
      grid,
      start: [1, 1],
      goal: [width - 2, height - 2]
    };
  });
  
  const [results, setResults] = useState<AlgorithmResult[]>([]);
  const [isRunning, setIsRunning] = useState(false);
  const [selectedAlgorithm, setSelectedAlgorithm] = useState<string>('all');
  const [agentPosition, setAgentPosition] = useState<[number, number] | undefined>();
  const [isAnimating, setIsAnimating] = useState(false);
  const [editMode, setEditMode] = useState<'obstacle' | 'terrain' | 'start' | 'goal'>('obstacle');
  
  const algorithms = new PathfindingAlgorithms(environment);
  
  const runAlgorithm = useCallback(async (algorithmName: string) => {
    setIsRunning(true);
    
    // Clear previous paths
    const newGrid = environment.grid.map(row => 
      row.map(cell => ({ ...cell, isPath: false }))
    );
    setEnvironment(prev => ({ ...prev, grid: newGrid }));
    
    let result: AlgorithmResult;
    
    switch (algorithmName) {
      case 'bfs':
        result = algorithms.breadthFirstSearch();
        break;
      case 'astar':
        result = algorithms.aStarSearch();
        break;
      case 'ucs':
        result = algorithms.uniformCostSearch();
        break;
      default:
        return;
    }
    
    // Highlight path
    if (result.success) {
      const updatedGrid = [...newGrid];
      result.path.forEach(([x, y]) => {
        if (!updatedGrid[x][y].isStart && !updatedGrid[x][y].isGoal) {
          updatedGrid[x][y].isPath = true;
        }
      });
      setEnvironment(prev => ({ ...prev, grid: updatedGrid }));
    }
    
    setResults(prev => {
      const filtered = prev.filter(r => r.name !== result.name);
      return [...filtered, result];
    });
    
    setIsRunning(false);
  }, [environment, algorithms]);
  
  const runAllAlgorithms = useCallback(async () => {
    setResults([]);
    const algorithmNames = ['bfs', 'astar', 'ucs'];
    
    for (const alg of algorithmNames) {
      await runAlgorithm(alg);
      await new Promise(resolve => setTimeout(resolve, 500)); // Small delay between algorithms
    }
  }, [runAlgorithm]);
  
  const animatePath = useCallback(async (path: [number, number][]) => {
    if (path.length === 0) return;
    
    setIsAnimating(true);
    
    for (let i = 0; i < path.length; i++) {
      setAgentPosition(path[i]);
      await new Promise(resolve => setTimeout(resolve, 300));
    }
    
    setIsAnimating(false);
  }, []);
  
  const handleCellClick = useCallback((x: number, y: number) => {
    if (isRunning || isAnimating) return;
    
    const newGrid = [...environment.grid];
    
    switch (editMode) {
      case 'obstacle':
        if (!newGrid[x][y].isStart && !newGrid[x][y].isGoal) {
          newGrid[x][y].isObstacle = !newGrid[x][y].isObstacle;
          if (newGrid[x][y].isObstacle) {
            newGrid[x][y].cost = 1;
          }
        }
        break;
      case 'terrain':
        if (!newGrid[x][y].isObstacle && !newGrid[x][y].isStart && !newGrid[x][y].isGoal) {
          newGrid[x][y].cost = newGrid[x][y].cost === 1 ? 3 : newGrid[x][y].cost === 3 ? 5 : 1;
        }
        break;
      case 'start':
        // Clear old start
        newGrid.forEach(row => row.forEach(cell => cell.isStart = false));
        newGrid[x][y].isStart = true;
        newGrid[x][y].isObstacle = false;
        setEnvironment(prev => ({ ...prev, start: [x, y] }));
        break;
      case 'goal':
        // Clear old goal
        newGrid.forEach(row => row.forEach(cell => cell.isGoal = false));
        newGrid[x][y].isGoal = true;
        newGrid[x][y].isObstacle = false;
        setEnvironment(prev => ({ ...prev, goal: [x, y] }));
        break;
    }
    
    setEnvironment(prev => ({ ...prev, grid: newGrid }));
    setResults([]); // Clear results when environment changes
  }, [editMode, isRunning, isAnimating, environment.grid]);
  
  const resetEnvironment = useCallback(() => {
    setResults([]);
    setAgentPosition(undefined);
    const newGrid = environment.grid.map(row => 
      row.map(cell => ({ ...cell, isPath: false }))
    );
    setEnvironment(prev => ({ ...prev, grid: newGrid }));
  }, [environment.grid]);
  
  const bestResult = results.filter(r => r.success).sort((a, b) => a.cost - b.cost)[0];
  
  return (
    <div className="min-h-screen bg-gradient-to-br from-blue-50 to-indigo-100">
      <div className="container mx-auto px-4 py-8">
        {/* Header */}
        <div className="text-center mb-8">
          <h1 className="text-4xl font-bold text-gray-800 mb-2">
            Autonomous Delivery Agent
          </h1>
          <p className="text-lg text-gray-600">
            Interactive Pathfinding Algorithm Comparison
          </p>
        </div>
        
        {/* Controls */}
        <div className="bg-white rounded-lg shadow-lg p-6 mb-8">
          <div className="flex flex-wrap items-center justify-between gap-4">
            <div className="flex items-center space-x-4">
              <button
                onClick={() => selectedAlgorithm === 'all' ? runAllAlgorithms() : runAlgorithm(selectedAlgorithm)}
                disabled={isRunning || isAnimating}
                className="flex items-center px-6 py-2 bg-blue-600 text-white rounded-lg hover:bg-blue-700 disabled:opacity-50 disabled:cursor-not-allowed transition-colors"
              >
                {isRunning ? (
                  <>
                    <Activity className="w-4 h-4 mr-2 animate-spin" />
                    Running...
                  </>
                ) : (
                  <>
                    <Play className="w-4 h-4 mr-2" />
                    Run {selectedAlgorithm === 'all' ? 'All Algorithms' : selectedAlgorithm.toUpperCase()}
                  </>
                )}
              </button>
              
              <select
                value={selectedAlgorithm}
                onChange={(e) => setSelectedAlgorithm(e.target.value)}
                disabled={isRunning || isAnimating}
                className="px-4 py-2 border border-gray-300 rounded-lg focus:ring-2 focus:ring-blue-500 focus:border-transparent"
              >
                <option value="all">All Algorithms</option>
                <option value="bfs">Breadth-First Search</option>
                <option value="astar">A* Search</option>
                <option value="ucs">Uniform Cost Search</option>
              </select>
              
              {bestResult && (
                <button
                  onClick={() => animatePath(bestResult.path)}
                  disabled={isRunning || isAnimating}
                  className="flex items-center px-4 py-2 bg-green-600 text-white rounded-lg hover:bg-green-700 disabled:opacity-50 disabled:cursor-not-allowed transition-colors"
                >
                  <Zap className="w-4 h-4 mr-2" />
                  Animate Best Path
                </button>
              )}
            </div>
            
            <div className="flex items-center space-x-4">
              <div className="flex items-center space-x-2">
                <Settings className="w-4 h-4 text-gray-600" />
                <span className="text-sm text-gray-600">Edit Mode:</span>
                <select
                  value={editMode}
                  onChange={(e) => setEditMode(e.target.value as any)}
                  disabled={isRunning || isAnimating}
                  className="px-3 py-1 text-sm border border-gray-300 rounded focus:ring-2 focus:ring-blue-500 focus:border-transparent"
                >
                  <option value="obstacle">Obstacles</option>
                  <option value="terrain">Terrain Cost</option>
                  <option value="start">Start Position</option>
                  <option value="goal">Goal Position</option>
                </select>
              </div>
              
              <button
                onClick={resetEnvironment}
                disabled={isRunning || isAnimating}
                className="flex items-center px-4 py-2 bg-gray-600 text-white rounded-lg hover:bg-gray-700 disabled:opacity-50 disabled:cursor-not-allowed transition-colors"
              >
                <RotateCcw className="w-4 h-4 mr-2" />
                Reset
              </button>
            </div>
          </div>
        </div>
        
        {/* Main Content */}
        <div className="grid grid-cols-1 xl:grid-cols-2 gap-8">
          {/* Grid Visualization */}
          <div className="bg-white rounded-lg shadow-lg p-6">
            <h2 className="text-2xl font-bold mb-4 flex items-center">
              <MapPin className="w-6 h-6 mr-2 text-blue-600" />
              Environment Grid
            </h2>
            
            <div className="flex justify-center mb-4">
              <GridVisualization
                environment={environment}
                agentPosition={agentPosition}
                onCellClick={handleCellClick}
              />
            </div>
            
            {/* Legend */}
            <div className="grid grid-cols-2 md:grid-cols-4 gap-4 text-sm">
              <div className="flex items-center">
                <div className="w-4 h-4 bg-green-500 border border-green-600 rounded mr-2"></div>
                <span>Start</span>
              </div>
              <div className="flex items-center">
                <div className="w-4 h-4 bg-red-500 border border-red-600 rounded mr-2"></div>
                <span>Goal</span>
              </div>
              <div className="flex items-center">
                <div className="w-4 h-4 bg-gray-800 border border-gray-900 rounded mr-2"></div>
                <span>Obstacle</span>
              </div>
              <div className="flex items-center">
                <div className="w-4 h-4 bg-blue-200 border border-blue-300 rounded mr-2"></div>
                <span>Path</span>
              </div>
              <div className="flex items-center">
                <div className="w-4 h-4 bg-yellow-300 border border-yellow-400 rounded mr-2"></div>
                <span>High Cost</span>
              </div>
              <div className="flex items-center">
                <div className="w-4 h-4 bg-blue-500 border border-blue-600 rounded mr-2"></div>
                <span>Agent</span>
              </div>
            </div>
          </div>
          
          {/* Algorithm Results */}
          <div className="space-y-6">
            <AlgorithmComparison results={results} />
            
            {/* Statistics */}
            {results.length > 0 && (
              <div className="bg-white rounded-lg shadow-lg p-6">
                <h3 className="text-xl font-bold mb-4 flex items-center">
                  <Clock className="w-5 h-5 mr-2 text-blue-600" />
                  Performance Insights
                </h3>
                
                <div className="grid grid-cols-1 md:grid-cols-2 gap-4">
                  {bestResult && (
                    <div className="bg-green-50 border border-green-200 rounded-lg p-4">
                      <h4 className="font-semibold text-green-800 mb-2">Best Algorithm</h4>
                      <p className="text-green-700">
                        <strong>{bestResult.name}</strong> found the optimal path with cost {bestResult.cost.toFixed(1)}
                      </p>
                    </div>
                  )}
                  
                  {results.length > 1 && (
                    <div className="bg-blue-50 border border-blue-200 rounded-lg p-4">
                      <h4 className="font-semibold text-blue-800 mb-2">Efficiency</h4>
                      <p className="text-blue-700">
                        A* typically expands fewer nodes than BFS while maintaining optimality
                      </p>
                    </div>
                  )}
                </div>
              </div>
            )}
            
            {/* Instructions */}
            <div className="bg-white rounded-lg shadow-lg p-6">
              <h3 className="text-xl font-bold mb-4">How to Use</h3>
              <ul className="space-y-2 text-gray-700">
                <li>• Click on grid cells to modify the environment</li>
                <li>• Use the edit mode selector to change what you're editing</li>
                <li>• Run individual algorithms or compare all at once</li>
                <li>• Animate the best path to see the agent in action</li>
                <li>• Different terrain costs affect pathfinding decisions</li>
              </ul>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}

export default App;