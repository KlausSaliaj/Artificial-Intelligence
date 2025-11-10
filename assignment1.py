from queue import PriorityQueue
import heapq
from math import inf
import math

#The first normal graph
graph_normal = {
    "Base": [("Crossroad1", 4), ("Crossroad2", 6)],
    "Crossroad1": [("Valley", 5), ("Bridge", 3)],
    "Crossroad2": [("Bridge", 2), ("Hillside", 5)],
    "Valley": [("EvacPointSouth", 4)],
    "Bridge": [("EvacPointNorth", 4), ("EvacPointSouth", 6)],
    "Hillside": [("EvacPointNorth", 3)],
    "EvacPointNorth": [],
    "EvacPointSouth": [],
}

#The second graph representing the high risk of crossing the bridge, increasing the difficulty.
graph_bridge_highrisk = {
    "Base": [("Crossroad1", 4), ("Crossroad2", 6)],
    "Crossroad1": [("Valley", 5), ("Bridge", 999)],
    "Crossroad2": [("Bridge", 999), ("Hillside", 5)],
    "Valley": [("EvacPointSouth", 4)],
    "Bridge": [("EvacPointNorth", 4), ("EvacPointSouth", 6)],
    "Hillside": [("EvacPointNorth", 3)],
    "EvacPointNorth": [],
    "EvacPointSouth": [],
}

#Heuristic which is going to be used in the A* algorithm
heuristic = {
    "Base": 6,
    "Crossroad1": 5,
    "Crossroad2": 4,
    "Valley": 4,
    "Bridge": 2,
    "Hillside": 2,
    "EvacPointNorth": 0,
    "EvacPointSouth": 0,
}

start = "Base"
goal = "EvacPointNorth"  


def UCS(graph, start, goal):
    #Define a priority queue which is used by UCS algorithm, putting there the first element the starting point
    #defining a set which is going to hold the visited nodes
    pq = PriorityQueue()
    pq.put((0, [start]))  
    visited = set()

    while not pq.empty():
        #Exctrating the node from the queue while getting the cost and the path.
        cost, path = pq.get()
        node = path[-1]

        #If we reach the goal we return the path and the cost
        if node == goal:
            return path, cost
        #If node is not yet visited we added to the set and then get calculate the cost that got us here + the edge_cost that we got from the neighbour
        #that let us to this node. Then we put it in the priority queue back.
        if node not in visited:
            visited.add(node)
            for (neighbour, edge_cost) in graph.get(node, []):
                new_cost = cost + edge_cost
                new_path = list(path)
                new_path.append(neighbour)
                pq.put((new_cost, new_path))  

    return None, float("inf")

#We create a function that is used to construct the path that we just found, by reversing it because we are at the goal node momentally.
def reconstruct_path(previous_node, goal_node):
    path = []
    current = goal_node
    while current is not None:
        path.append(current)
        current = previous_node.get(current)
    return list(reversed(path))

def a_star_search(graph, start_node, goal_node, heuristic):
    #We define the two dictionaryies one per g function and the other per previous_node while simmontansly adding the starting node cost and parent
    g_score = {start_node: 0}
    previous_node = {start_node: None}
    #We create the open list which will hold the nodes, counter which will be used when comparing , calculate the heuristic and pushing the first node
    #in the heap
    open_list = []
    counter = 0
    start_f_score = heuristic[start_node]  
    heapq.heappush(open_list, (start_f_score, 0, counter, start_node))
    #As in the Ucs this set is used for visited nodes
    closed_set = set()

    while open_list:
        #We exctract the first node
        f_score, current_g_score, _, current_node = heapq.heappop(open_list)
        
        #If the we arrive at the goal node then we return the path
        if current_node == goal_node:
            return reconstruct_path(previous_node, goal_node), current_g_score
        #If current node is visited already and there is not found any better path then we move on
        if current_node in closed_set:
            continue
        closed_set.add(current_node)
        #We calculate a new g_score to see if it better then the current that we have for arriving at this code
        for neighbour, edge_cost in graph.get(current_node, []):
            tentative_g = current_g_score + edge_cost
            #If the new g_score is not better than we move on to the next one
            if neighbour in closed_set and tentative_g >= g_score.get(neighbour, inf):
                continue
            #If the new g_score is indeed better than we register this new g_score how to arrive to this node and then move on
            if tentative_g < g_score.get(neighbour, inf):
                g_score[neighbour] = tentative_g
                previous_node[neighbour] = current_node
                counter += 1
                new_f_score = tentative_g + heuristic[neighbour]
                heapq.heappush(open_list, (new_f_score, tentative_g, counter, neighbour))


    return None, inf

def run(graph, title):
    print(f"\n=== {title} ===")
    for goal in ["EvacPointNorth", "EvacPointSouth"]:
        ucs_path, ucs_cost = UCS(graph, start, goal)
        a_path, a_cost = a_star_search(graph, start, goal, heuristic)
        print(f"\nGoal: {goal}")
        print(f"UCS Path: {ucs_path}  |  Cost: {ucs_cost}")
        print(f"A*  Path: {a_path}  |  Cost: {a_cost}")

run(graph_normal, "Scenario A: Normal Map")
run(graph_bridge_highrisk, "Scenario B: Bridge High Risk (cost = 999)")

