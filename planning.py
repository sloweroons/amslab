#!/usr/bin/python3
# -*- coding: utf-8 -*-
from amsagv.graph_gen import tag_map

class Planning(object):
    def __init__(self):
        pass

    def find_path(self, start_id, goal_id):
        '''Find the shortest path
    
        Inputs:
          start_id - Id of the start tag.
          goal_id  - Id of the goal tag.
            
        Outputs:
          path - An ordered list of tag IDs from start to goal, or an empty list
                 if no path is found.
        '''


        if start_id not in tag_map or goal_id not in tag_map:
            return []

        open_list = [[start_id, None, 0.0]]
        closed_list = []

        while open_list:
            active_node = min(open_list, key=lambda node: node[2])
            open_list.remove(active_node)
            closed_list.append(active_node)

            if active_node[0] == goal_id:
                break

            neighbors = tag_map[active_node[0]]
            for index in range(0, len(neighbors), 2):
                neighbor = neighbors[index]
                weight = neighbors[index + 1]

                if neighbor == 0 or any(node[0] == neighbor for node in closed_list):
                    continue

                new_distance = active_node[2] + weight
                open_node = next(
                    (node for node in open_list if node[0] == neighbor),
                    None
                )
                if open_node is None:
                    open_list.append([neighbor, active_node[0], new_distance])
                elif new_distance < open_node[2]:
                    open_node[1] = active_node[0]
                    open_node[2] = new_distance

        if not any(node[0] == goal_id for node in closed_list):
            return []

        path_nodes = []
        current_node = next(node for node in closed_list if node[0] == goal_id)
        while True:
            path_nodes.append(current_node)
            if current_node[0] == start_id:
                break
            current_node = next(
                (node for node in closed_list if node[0] == current_node[1]),
                None
            )
            if current_node is None:
                return []

        path_nodes.reverse()
        return [node[0] for node in path_nodes]

    def generate_actions(self, path):
        '''Generate a list of actions for given path
    
        Inputs:
          path - An ordered list of tag IDs returned by find_path.

        Outputs:
          actions - A list of (side, next_tag_id, distance) tuples. Side is +1
                    for left, -1 for right, and 0 for crossing.
        '''
        actions = []

        for start_id, goal_id in zip(path, path[1:]):
            neighbors = tag_map[start_id]
            for index in range(0, len(neighbors), 2):
                if neighbors[index] != goal_id:
                    continue

                if index == 0:
                    side = "left"
                elif index == 2:
                    side = "right"
                else:
                    side = "center"

                actions.append((side, goal_id, neighbors[index + 1]))
                break
            else:
                raise ValueError(
                    'Tags {} and {} are not adjacent'.format(start_id, goal_id)
                )

        return actions



if __name__ == '__main__':
    planning = Planning()
    path = planning.find_path(2, 12)
    print(path)
    actions = planning.generate_actions(path)
    print(actions)
