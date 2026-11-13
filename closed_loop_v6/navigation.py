import heapq
import math


def blocked(x,y,obstacles,margin=7):
    return any(o["x1"]-margin <= x <= o["x2"]+margin and o["y1"]-margin <= y <= o["y2"]+margin
               for o in obstacles)


def local_path(agent,target,obstacles,area):
    if agent["kind"] == "aerial":
        return [target]
    grid = 25
    nx,ny = max(1,int(area[0]/grid)-1),max(1,int(area[1]/grid)-1)
    start = (max(1,min(nx,round(agent["x"]/grid))),max(1,min(ny,round(agent["y"]/grid))))
    goal = (max(1,min(nx,round(target[0]/grid))),max(1,min(ny,round(target[1]/grid))))
    heap,previous,costs = [(0,start)],{start:None},{start:0}
    directions = [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]
    while heap:
        _,node = heapq.heappop(heap)
        if node == goal:
            break
        for dx,dy in directions:
            nxt = node[0]+dx,node[1]+dy
            if not (1 <= nxt[0] <= nx and 1 <= nxt[1] <= ny):
                continue
            if nxt != goal and blocked(nxt[0]*grid,nxt[1]*grid,obstacles):
                continue
            cost = costs[node]+math.hypot(dx,dy)
            if cost < costs.get(nxt,float("inf")):
                costs[nxt] = cost
                heapq.heappush(heap,(cost+math.hypot(goal[0]-nxt[0],goal[1]-nxt[1]),nxt))
                previous[nxt] = node
    if goal not in previous:
        return [target]
    path,node = [],goal
    while node is not None:
        path.append([node[0]*grid,node[1]*grid])
        node = previous[node]
    path.reverse()
    return path[1:]+[list(target)]
