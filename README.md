# CarNav

CarNav (ALF MAP 4.0) is a desktop route planner and navigation simulator for a simplified road network in Sendai, Japan. Pick a starting intersection and a destination to see the shortest route highlighted in red. Start the simulation to watch a vehicle marker follow the route as the map pans and rotates, with the next intersection shown in the sidebar.

I built CarNav as a course project for **Computer Seminar I**, offered at **Tohoku University** in **Fall 2018**.

## GUI demo

![CarNav's interactive road map and route selection sidebar](assets/demo.gif)

## How it works

- **Road graph.** [`map.dat`](map.dat) describes 90 intersections, each with a name, position, and list of connected intersections. Each road segment is weighted by the Euclidean distance between its endpoints in map coordinates.
- **Dijkstra’s shortest-path algorithm.** The search starts at the destination with a distance of zero and works back through the bidirectional road network. It scans for the unvisited intersection with the smallest tentative distance, then updates its neighbors when it finds a shorter path. Each update records the next intersection toward the destination. Following those pointers from the start reconstructs the route with the shortest total distance.
- **Intersection lookup.** A map click selects the closest intersection within a small radius of the cursor. The coordinate search scans all intersections for the nearest one by Euclidean distance, and name search matches case-insensitive substrings.
- **Navigation animation.** The vehicle marker moves along each road segment using linear interpolation. The map centers on the vehicle and rotates as it changes direction at intersections.

## Build and run

CarNav is written in C. It uses GLFW 3 for windowing and input, OpenGL for rendering, and FTGL with FreeType for text. The makefile uses `pkg-config` to locate the libraries.

On macOS, install the build dependencies with Homebrew.

```sh
brew install pkgconf glfw ftgl
```

Run these commands from the project directory so the program can find `map.dat` and its bundled font.

```sh
make
./carnav
```

Enter `y` at the terminal prompt to open the map.

## Controls

| Action | Control |
| --- | --- |
| Pick a start and destination | Left-click the two intersections on the map, in order. |
| Search by intersection ID | Select **crossing ID** in the sidebar, click the start or destination field, enter an ID, and press **Enter**. |
| Search by intersection name | Select **crossing name**, type part of a name, then click a match or select it with the arrow keys and **Enter**. |
| Search by coordinates | Select **nearest from you**, press **E**, and enter the start and destination coordinates in the terminal. |
| Pan and zoom | Use **W**, **A**, **S**, and **D** to pan. Scroll over the map to zoom. |
| Simulate the route | Press **Space** after choosing both endpoints. Click **Restart** after arrival to plan another route. |
| Close the map | Press **Esc** or close the window. |
