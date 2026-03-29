#!/usr/bin/env python3
"""A* pathfinding on a 2D grid with obstacles."""
import sys, heapq

def astar(grid, start, end):
    h, w = len(grid), len(grid[0])
    def heuristic(a, b): return abs(a[0]-b[0])+abs(a[1]-b[1])
    open_set = [(0, start)]; came_from = {}
    g_score = {start: 0}; f_score = {start: heuristic(start, end)}
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == end:
            path = [current]
            while current in came_from: current = came_from[current]; path.append(current)
            return path[::-1]
        for dx, dy in [(0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)]:
            nx, ny = current[0]+dx, current[1]+dy
            if 0 <= nx < h and 0 <= ny < w and grid[nx][ny] == 0:
                cost = 1.414 if dx and dy else 1
                new_g = g_score[current] + cost
                if new_g < g_score.get((nx,ny), float('inf')):
                    came_from[(nx,ny)] = current
                    g_score[(nx,ny)] = new_g
                    f_score[(nx,ny)] = new_g + heuristic((nx,ny), end)
                    heapq.heappush(open_set, (f_score[(nx,ny)], (nx,ny)))
    return None

def main():
    grid = [[0]*15 for _ in range(15)]
    for i in range(3,12): grid[i][7] = 1  # wall
    for i in range(5,10): grid[5][i] = 1
    path = astar(grid, (0,0), (14,14))
    if path:
        path_set = set(path)
        for i in range(15):
            row = ""
            for j in range(15):
                if (i,j) in path_set: row += "●"
                elif grid[i][j]: row += "█"
                else: row += "·"
            print(f"  {row}")
        print(f"Path length: {len(path)}")

if __name__ == "__main__": main()
