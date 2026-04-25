import networkx as nx
import matplotlib.pyplot as plt


def visualize_network(network, path=None, critical_edges=None, charging_stations=None, title="Drone Network"):
    """
    A "Swiss Army Knife" visualizer.
    Draws the base network and overlays any specific results on top.

    Args:
        network          (DroneNetwork): The network object.
        path             (list):         Node list for a route (F7/F8).
        critical_edges   (list):         Edge tuples for bottlenecks (F4).
        charging_stations (list):        Node IDs for new chargers (F5).
        title            (str):          Chart title.
    """
    plt.figure(figsize=(12, 10))

    # Get node positions (x, y coordinates)
    pos = nx.get_node_attributes(network.graph, 'pos')

    # --- Base layer: colour nodes by type ---
    colors = []
    for n in network.graph.nodes():
        node_type = network.nodes_data.get(n, {}).get('type', 'unknown')
        if node_type == 'hub':
            colors.append('#FFD700')    # Gold
        elif node_type == 'delivery':
            colors.append('#ADD8E6')    # Light blue
        else:
            colors.append('#D3D3D3')    # Grey (charging, relay, etc.)

    nx.draw_networkx_nodes(network.graph, pos, node_color=colors, node_size=700, edgecolors='black')
    nx.draw_networkx_edges(network.graph, pos, edge_color='gray', arrows=True, width=1, arrowstyle='-|>', arrowsize=15)
    nx.draw_networkx_labels(network.graph, pos, font_size=10, font_family="sans-serif")

    # Edge labels (energy cost | capacity) — only if graph is small enough
    edge_labels = {}
    for u, v, data in network.graph.edges(data=True):
        energy   = data.get('energy', '')
        capacity = data.get('capacity', '')
        edge_labels[(u, v)] = f"E:{energy} | C:{capacity}"

    if len(network.graph.edges()) < 50:
        nx.draw_networkx_edge_labels(network.graph, pos, edge_labels=edge_labels, font_size=8)

    # --- Layer 1: Highlight route (F7 / F8) ---
    if path:
        path_edges = list(zip(path, path[1:]))
        nx.draw_networkx_edges(network.graph, pos, edgelist=path_edges, edge_color='green', width=4)
        nx.draw_networkx_nodes(network.graph, pos, nodelist=path, node_color='lightgreen', node_size=800)

    # --- Layer 2: Highlight bottleneck edges (F4) ---
    if critical_edges:
        nx.draw_networkx_edges(network.graph, pos, edgelist=critical_edges, edge_color='red', width=5)

    # --- Layer 3: Highlight new charging stations (F5) ---
    if charging_stations:
        nx.draw_networkx_nodes(network.graph, pos, nodelist=charging_stations,
                               node_color='orange', node_shape='*', node_size=1000, label="New Charger")

    plt.title(title, fontsize=15)
    plt.axis('off')
    plt.tight_layout()
    plt.show()
    plt.close('all')


def visualize_mst(mst_graph, title="F9: Communication Backbone (Minimum Spanning Tree)"):
    """
    Visualizer for the communication backbone (F9).
    Uses spring layout since MST nodes don't have fixed coordinates.

    Args:
        mst_graph (nx.Graph): The MST graph with radio links as edges.
        title     (str):      Chart title. Defaults to F9 label.
    """
    plt.figure(figsize=(10, 8))
    pos = nx.spring_layout(mst_graph)

    nx.draw(mst_graph, pos, with_labels=True, node_color='violet',
            node_size=800, edge_color='purple', width=2, style='dashed')

    labels = nx.get_edge_attributes(mst_graph, 'weight')
    nx.draw_networkx_edge_labels(mst_graph, pos,
                                 edge_labels={k: f"{v:.2f}" for k, v in labels.items()})

    plt.title(title, fontsize=15)
    plt.show()
    plt.close('all')
