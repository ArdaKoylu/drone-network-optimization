# 🚁 Drone Network Optimization & Routing

A Python-based algorithmic project designed to simulate, analyze, and optimize a drone delivery network. This project serves as a comprehensive showcase of **Data Structures and Algorithms (DSA)**, focusing on graph theory, pathfinding, and resource optimization.

## 🎯 Project Overview
The project is divided into two logical parts, comprising 10 complex algorithmic tasks. It processes raw JSON test data to build a network of delivery nodes and applies custom-built algorithms to find the most efficient routes and manage drone capacities.

### 🧠 Key Algorithmic Implementations
* **Network Representation:** Parses JSON data to dynamically build graph structures (Nodes and Edges) representing drone hubs and delivery destinations.
* **Pathfinding & Routing (Part 1):** Implements core traversal and shortest-path algorithms to calculate the most efficient flight paths between network nodes.
* **Logistics & Optimization (Part 2):** Handles advanced constraints, such as drone battery limits, payload capacities, and fleet distribution logic.
* **Custom Data Structures:** Utilizes tailored data structures (`structures.py`) to manage queues, stacks, and graphs efficiently without relying heavily on external libraries.

## 🏗️ Architecture & Project Structure
The repository is strictly organized to separate logic, data, and visualization:
* `data/` - Contains the parsed JSON datasets representing different drone network scenarios.
* `main_part1.py` & `main_part2.py` - The main execution entry points handling different sets of tasks.
* `algorithms.py` - The brain of the project, containing pure algorithmic logic (sorting, searching, pathfinding).
* `structures.py` - Custom object-oriented data structures (e.g., Graphs, Nodes, Drones).
* `visualisation.py` - Generates visual representations of the drone network and flight paths.

## 💻 Tech Stack
* **Language:** Python 3.x
* **Core Concepts:** Object-Oriented Programming (OOP), Graph Theory, Pathfinding Algorithms, JSON Parsing, Data Visualization
