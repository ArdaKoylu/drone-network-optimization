import collections
import math


# ==========================================
# EDMONDS-KARP ENGINE (used by F10)
# ==========================================

def _run_edmonds_karp_core(network, source, sink):
    """
    Manually calculates maximum flow from source to sink using BFS
    to find augmenting paths in the residual graph (Edmonds-Karp).
    """
    all_nodes = set(network.graph.nodes()) | {sink}
    residual = {node: {} for node in all_nodes}

    for u in network.graph.nodes():
        for v in network.graph.neighbors(u):
            capacity = network.graph[u][v].get('capacity', 0)
            if network.graph[u][v].get('restricted', False):
                capacity = 0
            residual[u][v] = capacity
            if u not in residual[v]:
                residual[v][u] = 0

    max_flow = 0

    while True:
        parent = {node: None for node in all_nodes}
        queue = collections.deque([source])
        path_found = False

        while queue:
            current = queue.popleft()
            if current == sink:
                path_found = True
                break
            for neighbor, cap in residual.get(current, {}).items():
                if parent.get(neighbor) is None and cap > 0 and neighbor != source:
                    parent[neighbor] = current
                    queue.append(neighbor)

        if not path_found:
            break

        path_flow = float('inf')
        current = sink
        while current != source:
            prev = parent[current]
            path_flow = min(path_flow, residual[prev][current])
            current = prev

        max_flow += path_flow
        current = sink
        while current != source:
            prev = parent[current]
            residual[prev][current] -= path_flow
            residual[current][prev] = residual[current].get(prev, 0) + path_flow
            current = prev

    return max_flow, residual


# ==========================================
# DIJKSTRA ENGINE (Manual Implementation)
# ==========================================

def _run_dijkstra(graph, source, nodes_data, weight='energy'):
    """
    Manual implementation of Dijkstra's shortest path algorithm.
    Computes minimum cost from source to ALL nodes. No library functions used.
    Uses a simple list with linear search instead of a heap for clarity.
    """
    dist = {node: float('inf') for node in graph.nodes()}
    prev = {node: None for node in graph.nodes()}
    dist[source] = 0
    unvisited = list(graph.nodes())

    while unvisited:
        # Pick unvisited node with smallest known distance
        current = None
        current_dist = float('inf')
        for node in unvisited:
            if dist[node] < current_dist:
                current_dist = dist[node]
                current = node

        if current is None or dist[current] == float('inf'):
            break

        unvisited.remove(current)

        # Relax neighbours
        for neighbor in graph.neighbors(current):
            if neighbor not in unvisited:
                continue
            edge_cost = graph[current][neighbor].get(weight, 1)
            new_cost = dist[current] + edge_cost
            if new_cost < dist[neighbor]:
                dist[neighbor] = new_cost
                prev[neighbor] = current

    return dist, prev


def _reconstruct_path(prev, source, target):
    """
    Walks backwards through prev dict to reconstruct path from source to target.
    Returns ordered list of node IDs, or None if no path exists.
    """
    path = []
    current = target
    while current is not None:
        path.append(current)
        current = prev[current]
    path.reverse()
    if not path or path[0] != source:
        return None
    return path


# ==========================================
# TASK F7: EMERGENCY DELIVERY ROUTE
# ==========================================

def find_emergency_route(network, start=None, end=None):
    """
    Finds the minimum energy route from a hub to a delivery point (Task F7).
    Auto-detects the hub if start is not provided.
    Respects all active no-fly zones and blocked corridors.

    Args:
        network (DroneNetwork):  The drone network object.
        start   (str, optional): Source node ID. Defaults to hub.
        end     (str):           Target delivery node ID.

    Returns:
        tuple: (path as list of node IDs, total energy cost)
    """
    print(f"\n{'='*50}")
    print(f"🚁 TASK F7: Emergency Delivery Route")
    print(f"{'='*50}")

    if start is None:
        start = next(
            (node for node, data in network.nodes_data.items() if data['type'] == 'hub'),
            None
        )
        if start is None:
            print("❌ Error: No hub found in the network.")
            return None, float('inf')

    if end is None:
        print("❌ Error: No destination provided.")
        return None, float('inf')

    if start not in network.graph:
        print(f"❌ Error: Start node '{start}' not found in network.")
        return None, float('inf')

    if end not in network.graph:
        print(f"❌ Error: Destination node '{end}' not found in network.")
        return None, float('inf')

    dist, prev = _run_dijkstra(network.graph, start, network.nodes_data, weight='energy')

    if dist[end] == float('inf'):
        print(f"❌ No route found: '{end}' is unreachable from '{start}'.")
        print(f"   (Check for no-fly zones or disconnected corridors.)")
        return None, float('inf')

    path = _reconstruct_path(prev, start, end)
    print(f"✅ Route found!")
    print(f"   🗺️  Route            : {' → '.join(path)}")
    print(f"   ⚡ Total Energy Cost : {dist[end]}")

    return path, dist[end]


# ==========================================
# TASK F8: NEAREST CHARGING STATION
# ==========================================

def find_nearest_charger(network, current_node):
    """
    Finds the shortest route from a drone's current position to the nearest
    charging station (Task F8). Runs Dijkstra once and filters for charging nodes.
    Respects all active no-fly zones and blocked corridors.

    Args:
        network      (DroneNetwork): The drone network object.
        current_node (str):          Node ID where the drone currently is.

    Returns:
        tuple: (path as list, nearest charger node ID, total energy cost)
    """
    print(f"\n{'='*50}")
    print(f"🔋 TASK F8: Nearest Charging Station")
    print(f"{'='*50}")

    if current_node not in network.graph:
        print(f"❌ Error: Node '{current_node}' not found in network.")
        return None, None, float('inf')

    charging_nodes = [
        node for node, data in network.nodes_data.items()
        if data['type'] == 'charging'
    ]

    if not charging_nodes:
        print("❌ Error: No charging stations exist in the network.")
        return None, None, float('inf')

    print(f"   📍 Drone location        : {current_node}")
    print(f"   🔌 Charging stations found: {charging_nodes}")

    dist, prev = _run_dijkstra(network.graph, current_node, network.nodes_data, weight='energy')

    best_charger = None
    best_cost = float('inf')
    for charger in charging_nodes:
        if dist[charger] < best_cost:
            best_cost = dist[charger]
            best_charger = charger

    if best_charger is None or best_cost == float('inf'):
        print(f"❌ No charging station is reachable from '{current_node}'.")
        print(f"   (Check for no-fly zones or disconnected corridors.)")
        return None, None, float('inf')

    path = _reconstruct_path(prev, current_node, best_charger)

    print(f"\n   📊 All charging station costs from '{current_node}':")
    for charger in charging_nodes:
        cost = dist[charger]
        marker = " ← NEAREST" if charger == best_charger else ""
        cost_str = str(cost) if cost != float('inf') else "unreachable"
        print(f"      {charger}: {cost_str}{marker}")

    print(f"\n✅ Nearest charger found!")
    print(f"   🔌 Charging Station  : {best_charger}")
    print(f"   🗺️  Route            : {' → '.join(path)}")
    print(f"   ⚡ Total Energy Cost : {best_cost}")

    return path, best_charger, best_cost


# ==========================================
# TASK F9: MINIMAL COST COMMUNICATION BACKBONE (Prim's MST)
# ==========================================

def build_communication_backbone(network):
    """
    Builds a minimum-cost communication backbone connecting all hubs and
    charging stations using Prim's MST algorithm (Task F9).
    Edge weights are Euclidean distances between node coordinates.
    Flight corridors are ignored — radio links are independent of flight paths.

    Args:
        network (DroneNetwork): The drone network object.

    Returns:
        tuple: (list of (u, v, cost) tuples, total cost as float)
    """
    print(f"\n{'='*50}")
    print(f"📡 TASK F9: Minimal Cost Communication Backbone")
    print(f"{'='*50}")

    infra_nodes = [
        node for node, data in network.nodes_data.items()
        if data['type'] in ('hub', 'charging')
    ]

    print(f"   🏗️  Infrastructure nodes: {infra_nodes}")

    if len(infra_nodes) < 2:
        print("❌ Error: Need at least 2 infrastructure nodes.")
        return [], 0.0

    def euclidean(u, v):
        ux, uy = network.nodes_data[u]['x'], network.nodes_data[u]['y']
        vx, vy = network.nodes_data[v]['x'], network.nodes_data[v]['y']
        return math.sqrt((ux - vx) ** 2 + (uy - vy) ** 2)

    visited = {infra_nodes[0]}
    backbone = []
    total_cost = 0.0

    print(f"   🚀 Starting from: {infra_nodes[0]}")

    while len(visited) < len(infra_nodes):
        best_edge = None
        best_cost = float('inf')
        for u in visited:
            for v in infra_nodes:
                if v not in visited:
                    cost = euclidean(u, v)
                    if cost < best_cost:
                        best_cost = cost
                        best_edge = (u, v)
        if best_edge is None:
            break
        u, v = best_edge
        visited.add(v)
        backbone.append((u, v, best_cost))
        total_cost += best_cost
        print(f"   📡 Link: {u} ↔ {v}  (distance: {best_cost:.2f})")

    print(f"\n✅ Communication backbone complete!")
    print(f"   🔗 Radio links   : {len(backbone)}")
    print(f"   📍 Nodes covered : {len(visited)}")
    print(f"   📊 Total cost    : {total_cost:.2f} units")

    return backbone, total_cost


# ==========================================
# TASK F10: MAXIMUM DELIVERY THROUGHPUT
# ==========================================

def calculate_max_throughput(network, delivery_nodes):
    """
    Calculates the maximum number of drones that can simultaneously be routed
    from the HUB to a target urban area (Task F10).

    Uses Edmonds-Karp max-flow. A virtual super-sink is temporarily added
    connecting all target delivery nodes with infinite capacity, reducing
    the multi-sink problem to a single-sink problem. Removed after computation.

    Args:
        network        (DroneNetwork):      The drone network object.
        delivery_nodes (str or list of str): Target delivery node IDs.

    Returns:
        int: Maximum number of simultaneous drone deliveries.
    """
    print(f"\n{'='*50}")
    print(f"🚚 TASK F10: Maximum Delivery Throughput")
    print(f"{'='*50}")

    if isinstance(delivery_nodes, str):
        delivery_nodes = [delivery_nodes]

    hub = next(
        (node for node, data in network.nodes_data.items() if data['type'] == 'hub'),
        None
    )
    if hub is None:
        print("❌ Error: No hub found in the network.")
        return 0

    valid_targets = [d for d in delivery_nodes if d in network.graph]
    invalid_targets = [d for d in delivery_nodes if d not in network.graph]

    if invalid_targets:
        print(f"⚠️  Warning: Skipping unknown nodes: {invalid_targets}")
    if not valid_targets:
        print("❌ Error: No valid delivery nodes provided.")
        return 0

    print(f"   🏠 Source (HUB)  : {hub}")
    print(f"   📦 Target nodes  : {valid_targets}")

    # Add virtual super-sink with infinite capacity edges from all targets
    super_sink = "__SUPER_SINK__"
    network.graph.add_node(super_sink)
    for d in valid_targets:
        network.graph.add_edge(d, super_sink, capacity=float('inf'))

    max_flow, _ = _run_edmonds_karp_core(network, hub, super_sink)

    # Clean up — remove super-sink so network stays intact
    network.graph.remove_node(super_sink)

    print(f"\n✅ Max throughput calculated!")
    print(f"   📊 Maximum simultaneous drones : {max_flow}")
    if max_flow == 0:
        print(f"   ⚠️  No drones can reach the target area.")
        print(f"      (Check for no-fly zones or capacity bottlenecks.)")

    return max_flow


# ==========================================
# TASK F11: ASSIGN DRONES TO DELIVERY REQUESTS
# ==========================================

def assign_drones_to_requests(network, drone_locations, delivery_requests, battery_limit):
    """
    Assigns available drones to pending delivery requests to maximize the
    number of simultaneously served deliveries (Task F11).

    A drone can only be assigned to a request if its destination is reachable
    within the drone's battery limit (energy budget). Uses a smart greedy
    approach: drones with fewer reachable options are assigned first to avoid
    blocking other drones from their only reachable destinations.

    Args:
        network           (DroneNetwork): The drone network object.
        drone_locations   (list of str):  Node IDs where drones are currently located.
        delivery_requests (list of str):  Node IDs of pending delivery destinations.
        battery_limit     (int):          Maximum energy a drone can spend.

    Returns:
        tuple:
            - dict:  Assignments mapping drone_id -> delivery node.
            - list:  Unserved delivery requests.
    """
    print(f"\n{'='*50}")
    print(f"🤖 TASK F11: Drone Assignment")
    print(f"{'='*50}")
    print(f"   🔋 Battery limit   : {battery_limit}")
    print(f"   🚁 Drones available: {len(drone_locations)}")
    print(f"   📦 Requests pending: {len(delivery_requests)}")

    # --- Step 1: Validate all nodes exist in the network ---
    valid_drones = [d for d in drone_locations if d in network.graph]
    valid_requests = [r for r in delivery_requests if r in network.graph]

    skipped_drones = [d for d in drone_locations if d not in network.graph]
    skipped_requests = [r for r in delivery_requests if r not in network.graph]

    if skipped_drones:
        print(f"   ⚠️  Skipping unknown drone locations: {skipped_drones}")
    if skipped_requests:
        print(f"   ⚠️  Skipping unknown delivery nodes : {skipped_requests}")

    # --- Step 2: Run Dijkstra from each drone's location ---
    # Build a map: drone_id -> list of reachable delivery nodes within battery
    reachable = {}  # drone_id -> [(cost, delivery_node), ...]

    for i, drone_loc in enumerate(valid_drones):
        drone_id = f"Drone_{i+1}@{drone_loc}"
        dist, _ = _run_dijkstra(network.graph, drone_loc, network.nodes_data, weight='energy')

        options = []
        for req in valid_requests:
            if dist[req] <= battery_limit:
                options.append((dist[req], req))

        # Sort options by cost so cheapest delivery is tried first
        options.sort()
        reachable[drone_id] = options

    # --- Step 3: Smart greedy matching ---
    # Sort drones by number of options (ascending) — most constrained first.
    # This prevents a drone with many options from blocking the only option
    # of a more restricted drone.
    sorted_drones = sorted(reachable.keys(), key=lambda d: len(reachable[d]))

    assignments = {}       # drone_id -> delivery node
    served = set()         # delivery nodes already assigned

    for drone_id in sorted_drones:
        options = reachable[drone_id]
        if not options:
            continue  # This drone can't reach any request within battery
        # Assign to the cheapest reachable unserved request
        for cost, req in options:
            if req not in served:
                assignments[drone_id] = (req, cost)
                served.add(req)
                break

    # --- Step 4: Find unserved requests ---
    unserved = [r for r in valid_requests if r not in served]

    # --- Step 5: Display results ---
    print(f"\n   📊 Reachable options per drone (within battery {battery_limit}):")
    for drone_id in sorted(reachable.keys()):
        options = reachable[drone_id]
        if options:
            options_str = ", ".join([f"{r}(cost:{c})" for c, r in options])
            print(f"      {drone_id}: [{options_str}]")
        else:
            print(f"      {drone_id}: no reachable requests")

    print(f"\n✅ Assignments ({len(assignments)}/{len(valid_requests)} requests served):")
    for drone_id, (req, cost) in assignments.items():
        print(f"   🚁 {drone_id} → {req}  (energy: {cost})")

    if unserved:
        print(f"\n❌ Unserved requests ({len(unserved)}):")
        for req in unserved:
            print(f"   📦 {req} — no available drone could reach it")
    else:
        print(f"\n🎉 All requests served!")

    return assignments, unserved
