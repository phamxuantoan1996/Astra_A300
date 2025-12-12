# Copyright 2025 PQM.
#!/usr/bin/env python
# -*- coding: utf-8 -*-

from collections import deque
import os
import yaml
import json
import math


class AlgorithmPathCurve:
    # BFS (Breadth-First Search)

    def __init__(self):

        _path_build = "./astra-factory-test.smap"
        # print("minh dep trai")
        self.list_operable_point = []
        self.distance_path = []
        _map_parse = self.parse_smap_json(_path_build)
        # _map_parse = "Asdasd"

        # print("self.graph_curve ", _map_parse)

        if _map_parse is None:
            return False
        _curve_list_mappings = _map_parse.get("advancedCurveList", {})
        _point_list_mappings = _map_parse.get("advancedPointList", [])
        _build_graph_undirected, self.distance_path = self.parse_curve(
            _curve_list_mappings
        )

        self.list_operable_point = self.parse_point(_point_list_mappings)
        self.graph_curve = _build_graph_undirected
        # print("graph_curve", self.graph_curve)

    def parse_smap_json(self, path_filename):
        if not os.path.isfile(path_filename):
            return None
        try:
            with open(path_filename, "r") as config_file:
                # print("asdasd")
                building_json = json.load(config_file)
                return building_json
        except FileNotFoundError:
            return None

    def bfs_with_trace(self, start, goal):
        queue = deque([start])
        visited = {start}
        predecessor = {start: None}
        trace = []

        while queue:
            current = queue.popleft()
            trace.append(current)

            if current == goal:
                break

            for neighbor in self.graph_curve.get(current, []):
                if neighbor not in visited:
                    visited.add(neighbor)
                    predecessor[neighbor] = current
                    queue.append(neighbor)

        path = []
        if goal in predecessor:
            node = goal
            while node is not None:
                path.append(node)
                node = predecessor[node]
            path.reverse()

        return path, trace

    def parse_point(self, list_points):
        # self.get_logger().info('point_list_mappings : "%s"' % len(list_points))
        # print("list_points", (list_points))
        list_points_name = [item["instanceName"] for item in list_points]
        # print("list_points_name", (list_points_name))

        return list_points_name

    def parse_curve(self, curve_list_mappings):
        build_graph_undirected = {}
        distance_paths = {}
        # TODO

        # for
        # graph = {}
        # for u, v in edges:
        #     graph.setdefault(u, []).append(v)
        #     graph.setdefault(v, []).append(u)
        for i in range(len(curve_list_mappings)):

            _distance = {
                curve_list_mappings[i]["instanceName"]: float(
                    math.sqrt(
                        (
                            curve_list_mappings[i]["endPos"]["pos"]["x"]
                            - curve_list_mappings[i]["startPos"]["pos"]["x"]
                        )
                        ** 2
                        + (
                            curve_list_mappings[i]["endPos"]["pos"]["y"]
                            - curve_list_mappings[i]["startPos"]["pos"]["y"]
                        )
                        ** 2
                    )
                )
            }
            distance_paths.update(_distance)
            start_instance = curve_list_mappings[i]["startPos"]["instanceName"]
            end_instance = curve_list_mappings[i]["endPos"]["instanceName"]

            if end_instance not in build_graph_undirected.setdefault(
                start_instance, []
            ):
                build_graph_undirected[start_instance].append(end_instance)

        return build_graph_undirected, distance_paths

    def find_path_and_distance_robot(self, current_point, destination_point):

        if (
            current_point not in self.list_operable_point
            or destination_point not in self.list_operable_point
        ):
            return [], [], 0

        response_unfinish_path, visited_order = self.bfs_with_trace(
            current_point, destination_point
        )

        # all_paths = self.unfinish_path_robot.bfs_all_paths_limited(
        #     "LM1012", "LM1006", max_depth=5
        # )
        # for path in all_paths:
        #     self.get_logger().info('path dmmm : "%s"' % path)

        pairs_path = [
            f"{response_unfinish_path[i]}-{response_unfinish_path[i+1]}"
            for i in range(len(response_unfinish_path) - 1)
        ]

        total_distance = 0
        for i in pairs_path:
            total_distance = self.distance_path[i] + total_distance

        return response_unfinish_path, pairs_path, total_distance


# find_path = AlgorithmPathCurve()
# response_unfinish_path, pairs_path, total_distance = (
#     find_path.find_path_and_distance_robot("LM35", "LM45")
# )
# print("response_unfinish_path", response_unfinish_path)
