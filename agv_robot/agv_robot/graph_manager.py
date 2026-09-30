"""Graph Manager — Dijkstra pathfinding for AGV Robot.

Models the physical track layout as a weighted directed graph:
  - Nodes = RFID tags at intersections
  - Edges = line segments between intersections (with direction + weight)

Provides Dijkstra shortest-path and automatic route-table generation.
"""

import json
import heapq
import os


class GraphManager:
    """Manages the AGV navigation graph and runs Dijkstra pathfinding."""

    def __init__(self, filepath='/home/nckh/agv_graph.json'):
        self._filepath = filepath
        self._nodes = {}
        # Node format: {
        #   "name": "Ngã tư 1",
        #   "x": 200, "y": 150,          # position on web canvas
        #   "neighbors": {
        #     "straight": {"node": "TAG_B", "weight": 1},
        #     "left":     {"node": "TAG_C", "weight": 2},
        #     ...
        #   }
        # }
        self.load()

    # ── Persistence ───────────────────────────────────────────

    def load(self):
        """Load graph from JSON file."""
        try:
            if os.path.exists(self._filepath):
                with open(self._filepath, 'r') as f:
                    data = json.load(f)
                self._nodes = data.get('nodes', {})
        except (json.JSONDecodeError, OSError):
            self._nodes = {}

    def save(self):
        """Save graph to JSON file."""
        try:
            os.makedirs(os.path.dirname(self._filepath) or '.', exist_ok=True)
            with open(self._filepath, 'w') as f:
                json.dump({'nodes': self._nodes}, f, indent=2, ensure_ascii=False)
        except OSError:
            pass

    # ── Graph Query ───────────────────────────────────────────

    def get_graph(self):
        """Return full graph data for API/web."""
        return {'nodes': self._nodes}

    def get_node(self, tag_id):
        """Return a single node or None."""
        return self._nodes.get(tag_id)

    # ── Node CRUD ─────────────────────────────────────────────

    def add_node(self, tag_id, name='', x=0, y=0):
        """Add or update a node."""
        if tag_id in self._nodes:
            if name:
                self._nodes[tag_id]['name'] = name
            self._nodes[tag_id]['x'] = x
            self._nodes[tag_id]['y'] = y
        else:
            self._nodes[tag_id] = {
                'name': name or tag_id[:8],
                'x': x,
                'y': y,
                'neighbors': {},
            }
        self.save()

    def remove_node(self, tag_id):
        """Remove a node and all edges pointing to it."""
        if tag_id not in self._nodes:
            return False
        del self._nodes[tag_id]
        # Clean up edges from other nodes pointing here
        for node in self._nodes.values():
            to_remove = [d for d, e in node['neighbors'].items()
                         if e['node'] == tag_id]
            for d in to_remove:
                del node['neighbors'][d]
        self.save()
        return True

    def update_position(self, tag_id, x, y):
        """Update node canvas position."""
        if tag_id in self._nodes:
            self._nodes[tag_id]['x'] = x
            self._nodes[tag_id]['y'] = y
            self.save()
            return True
        return False

    # ── Edge CRUD ─────────────────────────────────────────────

    def add_edge(self, from_tag, direction, to_tag, weight=1):
        """Add directed edge: from_tag --[direction, weight]--> to_tag."""
        if from_tag not in self._nodes or to_tag not in self._nodes:
            return False
        if from_tag == to_tag:
            return False
        self._nodes[from_tag]['neighbors'][direction] = {
            'node': to_tag,
            'weight': max(1, int(weight)),
        }
        self.save()
        return True

    def remove_edge(self, from_tag, direction):
        """Remove an edge by source node and direction."""
        if from_tag in self._nodes and direction in self._nodes[from_tag].get('neighbors', {}):
            del self._nodes[from_tag]['neighbors'][direction]
            self.save()
            return True
        return False

    def add_edge_bidirectional(self, from_tag, dir_forward, to_tag, dir_reverse, weight=1):
        """Add bidirectional edges: A→B and B→A.

        Args:
            from_tag: Source node
            dir_forward: Direction at source to reach dest (e.g. 'straight')
            to_tag: Destination node
            dir_reverse: Direction at dest to return to source (e.g. 'uturn')
            weight: Edge weight (same for both directions)
        """
        if from_tag not in self._nodes or to_tag not in self._nodes:
            return False
        if from_tag == to_tag:
            return False
        w = max(1, int(weight))
        self._nodes[from_tag]['neighbors'][dir_forward] = {
            'node': to_tag, 'weight': w,
        }
        self._nodes[to_tag]['neighbors'][dir_reverse] = {
            'node': from_tag, 'weight': w,
        }
        self.save()
        return True

    # ── Dijkstra Pathfinding ──────────────────────────────────

    def dijkstra(self, start, end):
        """Find shortest path from start to end using Dijkstra's algorithm.

        Returns:
            (path, total_weight): path is list of tag IDs, weight is total cost.
            (None, None): if no path exists or invalid nodes.
        """
        if start not in self._nodes or end not in self._nodes:
            return None, None
        if start == end:
            return [start], 0

        # Priority queue: (cumulative_weight, node_id)
        pq = [(0, start)]
        distances = {start: 0}
        previous = {start: None}
        visited = set()

        while pq:
            dist, current = heapq.heappop(pq)

            if current in visited:
                continue
            visited.add(current)

            if current == end:
                # Reconstruct path
                path = []
                node = end
                while node is not None:
                    path.append(node)
                    node = previous[node]
                path.reverse()
                return path, dist

            # Explore neighbors
            for direction, edge in self._nodes[current].get('neighbors', {}).items():
                neighbor = edge['node']
                if neighbor not in self._nodes:
                    continue  # skip broken edges
                weight = edge.get('weight', 1)
                new_dist = dist + weight

                if neighbor not in visited and \
                   (neighbor not in distances or new_dist < distances[neighbor]):
                    distances[neighbor] = new_dist
                    previous[neighbor] = current
                    heapq.heappush(pq, (new_dist, neighbor))

        return None, None  # No path found

    # ── Route Table Generation ────────────────────────────────

    def generate_route_table(self, path):
        """Generate route table from a Dijkstra path.

        For each node in the path, determines which direction (action)
        leads to the next node. The final node gets 'stop'.

        Returns:
            dict: {tag_id: action} ready to be used as route table.
        """
        if not path or len(path) < 2:
            return {}

        route = {}
        for i in range(len(path) - 1):
            current = path[i]
            next_node = path[i + 1]

            # Find which direction at 'current' leads to 'next_node'
            for direction, edge in self._nodes[current].get('neighbors', {}).items():
                if edge['node'] == next_node:
                    route[current] = direction
                    break

        # Destination = stop
        route[path[-1]] = 'stop'
        return route

    def find_path_and_route(self, start, end):
        """Convenience: run Dijkstra + generate route table in one call.

        Returns:
            dict with keys: path, weight, route, edges, error
        """
        path, weight = self.dijkstra(start, end)

        if path is None:
            return {
                'error': 'Không tìm thấy đường đi',
                'path': None,
                'weight': None,
                'route': {},
                'edges': [],
            }

        route = self.generate_route_table(path)

        # Build edge list for path visualization
        edges = []
        for i in range(len(path) - 1):
            edges.append({'from': path[i], 'to': path[i + 1]})

        return {
            'error': None,
            'path': path,
            'weight': weight,
            'route': route,
            'edges': edges,
        }
