import json
import networkx as nx

class DroneNetwork:
    """
    A class to represent the autonomous drone delivery network of Nova Schilda.

    Attributes:
        graph (nx.DiGraph): A directed graph where nodes represent locations (Hubs, Delivery Points)
                            and edges represent flight corridors. We use a DiGraph because flight
                            paths may have different costs or restrictions in different directions.
        nodes_data (dict): A dictionary mapping node IDs to their raw attribute data (type, coordinates, etc.).
    """

    def __init__(self):
        """
        Initializes an empty drone network.
        
        Creates a NetworkX Directed Graph (DiGraph) to store the network topology.
        """
        self.graph = nx.DiGraph() 
        self.nodes_data = {}      
        
    def load_from_json(self, filename):
        """
        Parses a JSON file to build the drone network graph.

        This method reads nodes and edges from the provided file. It handles:
        - Node creation with attributes (x, y coordinates, type).
        - Edge creation with weights (energy cost, capacity).
        - Logic for 'restricted' edges (Task B2: No-Fly Zones are skipped).
        - Bidirectional edge handling (creating return trips if specified).

        Args:
            filename (str): The path to the JSON file containing network data.
                            Must contain 'nodes' and 'edges' lists.

        Raises:
            FileNotFoundError: If the specified file does not exist.
            json.JSONDecodeError: If the file is not valid JSON.
        """
        try:
            with open(filename, 'r') as f:
                data = json.load(f)
        except FileNotFoundError:
            print(f"❌ Error: The file '{filename}' was not found.")
            return

        # Clear existing data to ensure a fresh start for this load
        self.graph.clear()
        self.nodes_data.clear()
        
        # 1. Load Nodes
        for node in data['nodes']:
            self.nodes_data[node['id']] = node
            # Add node to graph with position data for visualization
            self.graph.add_node(node['id'], pos=(node['x'], node['y']), type=node['type'])
            
        # 2. Load Edges
        for edge in data['edges']:
            # TASK B2 Logic: If an edge is marked 'restricted', it is a permanent No-Fly Zone.
            # We skip adding it to the graph entirely so no algorithm can use it.
            if edge.get('restricted', False):
                continue
                
            u, v = edge['from'], edge['to']
            
            # Robustness: Check for 'energy_cost' OR 'energy' to handle different JSON formats
            energy = edge.get('energy_cost', edge.get('energy', 0))
            
            # Add the forward edge
            self.graph.add_edge(u, v, energy=energy, capacity=edge['capacity'], distance=edge.get('distance', 1))
            
            # If the flight path is bidirectional, we must manually add the reverse edge
            # because DiGraph edges are strictly one-way.
            if edge.get('bidirectional', False):
                self.graph.add_edge(v, u, energy=energy, capacity=edge['capacity'], distance=edge.get('distance', 1))

        print(f"✅ Network loaded from {filename}: {self.graph.number_of_nodes()} nodes, {self.graph.number_of_edges()} edges.")
    
    def set_no_fly_zone(self, u, v):
        """
        Manually activates a No-Fly Zone between two specific nodes (Task B2).

        This effectively removes the flight corridor from the graph. Algorithms
        like Dijkstra or BFS will treat this path as non-existent.

        Args:
            u (str): The start node ID of the restricted corridor.
            v (str): The end node ID of the restricted corridor.
        """
        # Block the forward path
        if self.graph.has_edge(u, v):
            self.graph.remove_edge(u, v)
            print(f"🚫 No-Fly Zone Activated: Path {u} -> {v} removed.")
        else:
            print(f"⚠️ Warning: No path exists from {u} to {v} to block.")

        # Block the return path if it exists (assuming the storm/issue affects both directions)
        if self.graph.has_edge(v, u): 
            self.graph.remove_edge(v, u)
            print(f"🚫 No-Fly Zone Activated: Path {v} -> {u} removed.")

    # -------------------------------------------------------------------------
    # TASK B3: Extend and Modify the Drone Network
    # -------------------------------------------------------------------------

    def add_node(self, node_id, node_type, x=0, y=0):
        """
        Adds a new node (location) to the drone network (Task B3).

        Can represent any location type: hub, delivery, charging, or relay.
        If the node already exists, a warning is shown and nothing is changed.

        Args:
            node_id  (str): Unique identifier for the node (e.g. 'CH3', 'D5').
            node_type (str): Type of the node ('hub', 'delivery', 'charging', 'relay').
            x        (float): X coordinate for visualization. Defaults to 0.
            y        (float): Y coordinate for visualization. Defaults to 0.
        """
        if node_id in self.graph:
            print(f"⚠️  Warning: Node '{node_id}' already exists. No changes made.")
            return

        # Store in nodes_data so the visualizer can read type and coordinates
        self.nodes_data[node_id] = {'id': node_id, 'type': node_type, 'x': x, 'y': y}
        self.graph.add_node(node_id, pos=(x, y), type=node_type)
        print(f"✅ Node added: '{node_id}' (type: {node_type}) at ({x}, {y}).")

    def add_corridor(self, u, v, energy, capacity, distance=1, bidirectional=False):
        """
        Adds a new flight corridor (edge) between two existing nodes (Task B3).

        If either node does not exist, the corridor cannot be added.
        If the edge already exists, a warning is shown and nothing is changed.

        Args:
            u            (str):   Source node ID.
            v            (str):   Destination node ID.
            energy       (float): Energy cost to fly this corridor.
            capacity     (int):   Max simultaneous drones allowed.
            distance     (float): Physical distance of the corridor. Defaults to 1.
            bidirectional (bool): If True, also adds the reverse corridor. Defaults to False.
        """
        # Safety check: both nodes must exist before we can connect them
        if u not in self.graph or v not in self.graph:
            print(f"❌ Error: Cannot add corridor. One or both nodes ('{u}', '{v}') do not exist.")
            return

        if self.graph.has_edge(u, v):
            print(f"⚠️  Warning: Corridor '{u}' -> '{v}' already exists. Use update_energy() to modify it.")
            return

        self.graph.add_edge(u, v, energy=energy, capacity=capacity, distance=distance)
        print(f"✅ Corridor added: {u} -> {v} (energy: {energy}, capacity: {capacity}).")

        if bidirectional:
            if self.graph.has_edge(v, u):
                print(f"⚠️  Warning: Return corridor '{v}' -> '{u}' already exists. Skipping.")
            else:
                self.graph.add_edge(v, u, energy=energy, capacity=capacity, distance=distance)
                print(f"✅ Corridor added: {v} -> {u} (energy: {energy}, capacity: {capacity}).")

    def update_energy(self, u, v, new_energy):
        """
        Updates the energy cost of an existing flight corridor (Task B3).

        Useful when weather conditions or drone upgrades change the cost
        of flying a specific route.

        Args:
            u          (str):   Source node ID.
            v          (str):   Destination node ID.
            new_energy (float): The new energy cost to assign to this corridor.
        """
        if not self.graph.has_edge(u, v):
            print(f"❌ Error: No corridor exists from '{u}' to '{v}'. Cannot update.")
            return

        old_energy = self.graph[u][v]['energy']
        self.graph[u][v]['energy'] = new_energy
        print(f"✅ Energy updated: {u} -> {v} changed from {old_energy} to {new_energy}.")


# -----------------------------------------------------------------------------
# Quick self-test — run this file directly to verify B1, B2, B3 all work
# -----------------------------------------------------------------------------

if __name__ == "__main__":
    print("=== Testing structures.py ===\n")
    net = DroneNetwork()
    net.load_from_json('drone_testdata_1.json')

    print("\n--- B3: Add new node and corridor ---")
    net.add_node('CH3', 'charging', x=6, y=1)
    net.add_corridor('D2', 'CH3', energy=3, capacity=2, bidirectional=True)

    print("\n--- B3: Update energy on existing corridor ---")
    net.update_energy('HUB', 'D1', new_energy=8)

    print("\n--- B3: Edge case checks ---")
    net.add_node('CH3', 'charging')          # duplicate node
    net.add_corridor('HUB', 'GHOST', 5, 1)  # non-existent target
    net.update_energy('HUB', 'GHOST', 99)   # non-existent edge

    print("\n--- B2: No-Fly Zone ---")
    net.set_no_fly_zone('HUB', 'CH1')

    print("\nNodes:", list(net.graph.nodes()))
    print("Edges:", list(net.graph.edges()))
