from structures import DroneNetwork
import new_algorithms
import visualisation


def main():

    # ---------------------------------------------------------
    # SETUP & LOADING
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" NOVA SCHILDA DRONE NETWORK — NEW TASKS")
    print("="*60)

    net = DroneNetwork()
    net.load_from_json('drone_testdata_1.json')


    # ---------------------------------------------------------
    # TASK B3: EXTEND THE NETWORK
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" TASK B3: NETWORK EXTENSION")
    print("="*60)

    net.add_node('CH3', 'charging', x=6, y=1)
    net.add_corridor('D2', 'CH3', energy=3, capacity=2, bidirectional=True)
    net.update_energy('HUB', 'D1', new_energy=8)


    # ---------------------------------------------------------
    # TASK F7: EMERGENCY DELIVERY ROUTE
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" TASK F7: EMERGENCY DELIVERY ROUTE")
    print("="*60)

    # Test A: Standard case
    print("\n--- TEST A: HUB → D3 ---")
    path_f7, cost_f7 = new_algorithms.find_emergency_route(net, end='D3')
    if path_f7:
        visualisation.visualize_network(net, path=path_f7,
            title=f"F7: Emergency Route to D3 (Energy: {cost_f7})")

    # Test B: No-fly zone forces a detour
    print("\n--- TEST B: HUB → D3 with No-Fly Zone on CH1 → R1 ---")
    net.set_no_fly_zone('CH1', 'R1')
    path_f7b, cost_f7b = new_algorithms.find_emergency_route(net, end='D3')
    if path_f7b:
        visualisation.visualize_network(net, path=path_f7b,
            title=f"F7: Emergency Route after No-Fly Zone (Energy: {cost_f7b})")
    net.add_corridor('CH1', 'R1', energy=3, capacity=2, bidirectional=True)
    print("   (Corridor CH1 ↔ R1 restored)")

    # Test C: Non-existent destination
    print("\n--- TEST C: HUB → GHOST (non-existent node) ---")
    new_algorithms.find_emergency_route(net, end='GHOST')


    # ---------------------------------------------------------
    # TASK F8: NEAREST CHARGING STATION
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" TASK F8: NEAREST CHARGING STATION")
    print("="*60)

    # Test A: Drone at delivery point with no outgoing corridors
    print("\n--- TEST A: Drone at D3 ---")
    path_f8a, charger_a, cost_f8a = new_algorithms.find_nearest_charger(net, 'D3')
    if path_f8a:
        visualisation.visualize_network(net, path=path_f8a,
            title=f"F8: Nearest Charger from D3 → {charger_a} (Energy: {cost_f8a})")

    # Test B: Drone at hub
    print("\n--- TEST B: Drone at HUB ---")
    path_f8b, charger_b, cost_f8b = new_algorithms.find_nearest_charger(net, 'HUB')
    if path_f8b:
        visualisation.visualize_network(net, path=path_f8b,
            title=f"F8: Nearest Charger from HUB → {charger_b} (Energy: {cost_f8b})")

    # Test C: Drone at relay node
    print("\n--- TEST C: Drone at R1 ---")
    path_f8c, charger_c, cost_f8c = new_algorithms.find_nearest_charger(net, 'R1')
    if path_f8c:
        visualisation.visualize_network(net, path=path_f8c,
            title=f"F8: Nearest Charger from R1 → {charger_c} (Energy: {cost_f8c})")


    # ---------------------------------------------------------
    # TASK F9: COMMUNICATION BACKBONE
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" TASK F9: MINIMAL COST COMMUNICATION BACKBONE")
    print("="*60)

    backbone, total_cost = new_algorithms.build_communication_backbone(net)
    if backbone:
        import networkx as nx
        mst_graph = nx.Graph()
        for u, v, cost in backbone:
            mst_graph.add_node(u)
            mst_graph.add_node(v)
            mst_graph.add_edge(u, v, weight=cost)
        visualisation.visualize_mst(mst_graph, title=f'F9: Communication Backbone (Total Cost: {total_cost:.2f})')


    # ---------------------------------------------------------
    # TASK F10: MAXIMUM DELIVERY THROUGHPUT
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" TASK F10: MAXIMUM DELIVERY THROUGHPUT")
    print("="*60)

    # Test A: Single delivery node
    print("\n--- TEST A: Max throughput to single node D3 ---")
    new_algorithms.calculate_max_throughput(net, 'D3')

    # Test B: Full urban area
    print("\n--- TEST B: Max throughput to full urban area [D1, D2, D3] ---")
    new_algorithms.calculate_max_throughput(net, ['D1', 'D2', 'D3'])

    # Test C: With a no-fly zone to show capacity reduction
    print("\n--- TEST C: Max throughput to D3 with HUB → CH1 blocked ---")
    net.set_no_fly_zone('HUB', 'CH1')
    new_algorithms.calculate_max_throughput(net, 'D3')
    net.add_corridor('HUB', 'CH1', energy=5, capacity=3, bidirectional=True)
    print("   (Corridor HUB ↔ CH1 restored)")



    # ---------------------------------------------------------
    # TASK F11: DRONE ASSIGNMENT
    # Uses drone_testdata_2.json for a more interesting demo
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" TASK F11: ASSIGN DRONES TO DELIVERY REQUESTS")
    print("="*60)

    import random
    random.seed(42)  # Change or remove seed for different random results each run

    # Load the larger network for F11
    net2 = DroneNetwork()
    net2.load_from_json('drone_testdata_2.json')

    # -------------------------------------------------------
    # F11 CONFIGURATION — adjust these before running
    # -------------------------------------------------------
    BATTERY_LIMIT  = 50   # Max energy a drone can spend on one delivery
    NUM_DRONES     = 10    # How many drones are available
    NUM_REQUESTS   = 10   # How many delivery requests are waiting
    # -------------------------------------------------------

    # Possible drone starting locations: C1-C10, R1-R5, HUB
    possible_drone_locs = (
        [f'C{i}' for i in range(1, 11)] +
        [f'R{i}' for i in range(1, 6)] +
        ['HUB']
    )

    # Randomly pick NUM_DRONES drone locations and NUM_REQUESTS delivery nodes
    drone_locations   = random.sample(possible_drone_locs, NUM_DRONES)
    delivery_requests = random.sample([f'D{i}' for i in range(1, 26)], NUM_REQUESTS)

    print(f"\n   🚁 Drone locations  : {drone_locations}")
    print(f"   📦 Delivery requests: {delivery_requests}")

    # Test A: Normal scenario using configured battery limit
    print("\n--- TEST A: Normal assignment ---")
    new_algorithms.assign_drones_to_requests(
        net2, drone_locations, delivery_requests, BATTERY_LIMIT
    )

    # Test B: Tight battery — shows how fewer assignments happen at low range
    print("\n--- TEST B: Tight battery (limit=10) ---")
    new_algorithms.assign_drones_to_requests(
        net2, drone_locations, delivery_requests, battery_limit=10
    )

    # ---------------------------------------------------------
    # DONE
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print(" EXECUTION COMPLETE")
    print("="*60 + "\n")


if __name__ == "__main__":
    main()
