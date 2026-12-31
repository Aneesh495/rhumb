# Rhumb

```
  ____  _   _ _   _ __  __ ____  
 |  _ \| | | | | | |  \/  | __ ) 
 | |_) | |_| | | | | |\/| |  _ \ 
 |  _ <|  _  | |_| | |  | | |_) |
 |_| \_\_| |_|\___/|_|  |_|____/ 
```

**Rhumb** is a native V geospatial routing, map-matching, and vector tile engine. Its core operates on directed compressed-sparse-row graphs, spatial candidates and explicit edge geometry.

Rhumb unifies hierarchical graph contraction, Hidden Markov Model trajectory alignment, space-filling curve spatial indexing, and on-the-fly Mapbox Vector Tile encoding into a single, cohesive engine.

---

## Verification and performance

The native verification workflow builds V with a pinned upstream compiler, runs all discovered native test files, and exercises the CLI. Synthetic directed graph tests compare routing results against independent shortest-path oracles, including overflow boundaries and unreachable vertices. These are correctness checks, not measured continental-scale throughput.

`make bench` runs the synthetic routing benchmark locally. Use its output for that specific workload and machine rather than treating old fixed figures as current guarantees. Allocation-free execution and sub-millisecond continental routing are not established by this suite.

---

## System Architecture

```
                           +------------------------------------------------+
                           |             Client Applications                |
                           |   (Web UI, CLI, Python SDK, C Shared Library)  |
                           +------------------------------------------------+
                                                   |
                     +-----------------------------+-----------------------------+
                     |                             |                             |
                     v                             v                             v
           +-------------------+         +-------------------+         +-------------------+
           | Embedded HTTP API |         |    Rhumb CLI      |         |   C Foreign ABI   |
           |   (local REST)   |         | (Terminal Driver) |         |   (librhumb.so)   |
           +-------------------+         +-------------------+         +-------------------+
                     |                             |                             |
                     +-----------------------------+-----------------------------+
                                                   |
                                                   v
           +-------------------------------------------------------------------------------+
           |                            Engine Core Subsystems                             |
           +-------------------------------------------------------------------------------+
           |                                                                               |
           |  [ Routing Pipeline ]                  [ Spatial Indexing & Topology ]        |
           |  * Contraction Hierarchies (CH)        * Forward/Backward CSR Directed Graph  |
           |  * Bidirectional A* (ALT / Landmarks)  * 2D Hilbert R*-Tree Index             |
           |  * Isochrone Wavefront Expansion       * WGS84 Vincenty & Haversine Geodesy   |
           |  * Held-Karp & 2-Opt TSP Solver        * Sutherland-Hodgman Polygon Clipping  |
           |                                                                               |
           |  [ Map-Matching Engine ]               [ Vector Tile Dispatcher ]             |
           |  * Hidden Markov Model (HMM)           * Mapbox Vector Tile (MVT v2.1)        |
           |  * Gaussian Observation Emission       * Google Protocol Buffers Wire Encoder |
           |  * Exponential Transition Probability  * Web Mercator EPSG:3857 Projection    |
           |  * Gap-Resilient Viterbi Trellis DP    * Geometric Simplification (DP / VW)   |
           |                                                                               |
           +-------------------------------------------------------------------------------+
                                                   |
                                                   v
           +-------------------------------------------------------------------------------+
           |                                Storage Layer                                  |
           |  * Native Compressed Binary (.rhumb)   * GeoJSON Feature Collection           |
           |  * OpenStreetMap PBF (Blob / Zlib)     * GPX 1.1 Trajectory XML               |
           +-------------------------------------------------------------------------------+
```

---

## Core Technical Features

### 1. Dual Forward/Backward Compressed Sparse Row (CSR) Topology
- Replaces pointer-heavy adjacency lists with contiguous primitive arrays (`first_out`, `first_in`, `edges`).
- Compact sequential node and edge descriptors.
- O(1) degree lookup through CSR offset pairs; the current public edge-list accessors allocate result arrays.

### 2. Contraction Hierarchies (CH)
- Preprocessing stage contracts vertices in order of increasing topological importance using an Edge Difference heuristic.
- Local Dijkstra witness path searches identify and inject shortcut edges, eliminating redundant nodes.
- Bidirectional upward query with iterative expansion of immutable shortcut child IDs into original directed edges; see the [actual contraction hierarchy contract](docs/CONTRACTION_HIERARCHIES.md).

### 3. Hidden Markov Model (HMM) Map-Matching
- Implements the Newson-Krumm 2009 formulation for snapping noisy GPS traces onto road centerlines.
- Gaussian emission probability accounts for orthogonal GPS sensor variance.
- Exponential transition probability penalizes deviations between Euclidean trace distance and actual network routing distance.
- Log-space Viterbi trellis dynamic programming, resetting when a step has no candidate. Temporal and disconnected-path semantics remain bounded prototype behavior.

### 4. 28-Bit Hilbert Space-Filling Curve & R*-Tree Indexing
- Quantizes 2D coordinates into a 56-bit integer space across 268 million bins per axis (14.9 cm equatorial resolution).
- Hierarchical R*-Tree index with branch-and-bound k-Nearest Neighbor search pruned by minimum bounding box distance.

### 5. Native MVT v2.1 Vector Tile Encoder
- Zero-dependency Google Protocol Buffers wire encoder supporting Varint, ZigZag, Fixed32, Fixed64, and Length-Delimited fields.
- Vector tile command stream synthesis (`MoveTo`, `LineTo`, `ClosePath`) for Web Mercator (EPSG:3857) tile pyramids.
- Built-in Douglas-Peucker and Visvalingam-Whyatt polyline simplification.

### 6. Multi-Modal Navigational Profiles & Guidance
- Dedicated routing profiles for Car, Bicycle, and Foot.
- Turn maneuver classification (Slight Left, Sharp Right, U-Turn, Keep Straight) synthesized from relative azimuth deltas.

---

## Quickstart

### Prerequisites

- [V Compiler](https://vlang.io/) (version 0.4.x or 0.5.x)
- C compiler (Clang or GCC)
- Python 3.9+ (optional, for Python SDK)

### Building the Engine

```bash
# Clone the repository
git clone https://github.com/Aneesh495/rhumb.git
cd rhumb

# Compile the production CLI executable
make build

# Verify the build
./bin/rhumb version
```

### Running the Verification Suite

The native suite and CLI are verified by the standard V workflow:

```bash
make test
make build
```

The workflow also constructs a deterministic native source archive from exact Git blobs, checks its manifest and SHA-256, extracts it into an independent directory, rebuilds and runs the suite there. Detached CLI and loopback HTTP probes verify four routing algorithms, the segmented GPS receipt and Python SDK consumption against the same synthetic graph. The archive includes the companion Python SDK source and verifies it against the relocated local server. The archive is a CI artifact; it is not a published versioned release or proof of the separate C ABI/SDK deployment.

---

## Command Line Interface

### 1. Shortest Path Routing

```bash
# Compute route between coordinates (latitude,longitude)
./bin/rhumb route --from 37.7850,-122.4150 --to 37.7730,-122.3990 --algo astar
```

Output:
```
ROUTE SUMMARY:
  Total Distance: 2720.0 meters (2.72 km)
  Travel Duration: 230.8 seconds (3.8 minutes)
  Nodes Traversed: 9
  Edges Traversed: 8

TURN-BY-TURN INSTRUCTIONS:
  1. Depart on Market St (350m)
  2. Continue straight onto Market St (350m)
  3. Turn right onto 3rd St (330m)
  4. Continue straight onto 3rd St (330m)
  5. Turn left onto Howard St (350m)
  6. Turn right onto 4th St (330m)
  7. Turn left onto Folsom St (350m)
  8. Turn right onto 5th St (330m)
  9. Arrive at destination on 5th St (0m)
```

### 2. GPS Trajectory Map-Matching

```bash
# Snap a noisy GPX trace onto the road network
./bin/rhumb match --gpx data/sample_traces/urban_delivery.gpx --output matched.geojson
```

The match output is a GeoJSON FeatureCollection with a separate LineString for each contiguous decoded segment. Its summary counts input and matched fixes, lists unmatched sample indices, gives segment count, selected network transition distance and average confidence. Feature properties include a half-open input sample range and projected geometry kind. Singleton segments duplicate the coordinate only for valid GeoJSON; no chord joins explicit track boundaries, observed long time gaps or unmatched samples. The displayed geometry is projected observations, not reconstructed road geometry. Distance is the selected network transition length; GPX duration is not inferred.

### 3. Network Inspection

```bash
# Inspect graph topology and spatial index statistics
./bin/rhumb info data/san_francisco_downtown.geojson
```

### 4. Local HTTP server and offline workbench

Run `make build` followed by `bin/rhumb serve --port 8080` from the repository root. The V standard HTTP server binds to `127.0.0.1` only and dispatches health, routing, GPX matching, directed network geometry, isochrone and vector tile endpoints through the native engine. The default data is a synthetic San Francisco grid; the preview uses a local server, not a standalone static deployment. Open `http://127.0.0.1:8080` in a browser: it renders the actual directed graph with no external map assets, offers all four native routing algorithms and accepts a GPX trace. A local equirectangular projection is for this small synthetic grid, not a full cartographic basemap. The graph preview limits exports to 5,000 edges and 100,000 geometry points. Same-origin routes return zero duration/distance and two identical exported positions (valid LineString), with an explicit original geometry count of one. The listener has bounded request bodies and timeouts and is intended for workstation use, not public production traffic.

---

## Embedded REST API

The dispatcher implements these request routes:

| Endpoint | Method | Description |
| :------- | :----- | :---------- |
| `/api/v1/health` | GET | System health, version, and active vehicle profile |
| `/api/v1/network` | GET | Bounded directed graph geometry |
| `/api/v1/route?from=lat,lon&to=lat,lon&algo=astar` | GET | Shortest path geometry, distance, duration and original geometry count |
| `/api/v1/match` | POST | GPX to segmented GeoJSON with native match summary (same schema as CLI) |
| `/api/v1/isochrone?center=lat,lon&time=300` | GET | Reachable travel-time boundary polygon |
| `/api/v1/tiles/{z}/{x}/{y}.mvt` | GET | Dynamic Mapbox Vector Tile protobuf |

---

## Multi-Language SDKs & Foreign ABI

### Python SDK

A full-featured Python client is included in `python/`:

```python
from rhumb import RhumbClient

client = RhumbClient(base_url="http://127.0.0.1:8080")

# Compute shortest path
route = client.route(
    from_coord=(37.7850, -122.4150),
    to_coord=(37.7730, -122.3990),
    algo="astar"
)
print(f"Distance: {route.distance_m:.1f} m, Duration: {route.duration_s:.1f} s")
for step in route.instructions:
    print(f"  {step.step_number}. {step.instruction_text}")

# Map-match raw GPS telemetry
matched = client.match([
    (37.7850, -122.4150),
    (37.7845, -122.4140),
    (37.7840, -122.4130)
])
print(f"Matched distance: {matched.total_distance_m:.1f} m")
# The current daemon reports confidence, excluded fixes and separate segments.
for segment in matched.segments:
    print(segment.sample_start, segment.sample_end_exclusive, segment.geometry)
# For explicit GPX section boundaries and timestamps:
# matched = client.match_gpx(gpx_text)
# Legacy single-feature responses remain accepted, without invented metadata.
```

The SDK returns `segments` as separate projected observation ranges; `matched_geometry` is populated only for a single decoded segment (or the historical flat response), so consumers cannot accidentally draw a cross-gap line from the current response. The native server does not expose individual matched edge IDs; `matched_points` remains empty for this GeoJSON format. Route responses continue to include routing duration estimates.

### C Foreign Function Interface (ABI)

Rhumb can be compiled as a standalone shared library (`librhumb.dylib` / `librhumb.so`) with native C headers in `c_api/include/rhumb.h`:

```c
#include <stdio.h>
#include "rhumb.h"

int main(void) {
    rhumb_graph_t* g = rhumb_create_graph();
    uint32_t n0 = rhumb_add_node(g, 1, 37.7740, -122.4200, 0.0);
    uint32_t n1 = rhumb_add_node(g, 2, 37.7780, -122.4200, 0.0);
    rhumb_add_edge(g, n0, n1, 450.0, 50.0f, "Market St");
    rhumb_finalize_graph(g);

    rhumb_route_result_t* res = rhumb_route_dijkstra(g, 37.7740, -122.4200, 37.7780, -122.4200);
    printf("Calculated route: %.1f meters\n", res->total_distance_m);

    rhumb_free_route_result(res);
    rhumb_free_graph(g);
    return 0;
}
```

Compile and run the C example:
```bash
cd c_api && make test
```

---

## Repository Structure

```
rhumb/
├── src/
│   ├── main.v                 # Engine CLI entrypoint
│   ├── app/                   # Subcommand routing and terminal formatting
│   ├── core/                  # Geodesic math, geometry algorithms, Hilbert R*-Tree
│   ├── graph/                 # CSR topology, vehicle profiles, and graph builder
│   ├── routing/               # Dijkstra, A*, Contraction Hierarchies, TSP, Isochrone
│   ├── matcher/               # Hidden Markov Model Viterbi map-matching
│   ├── tiles/                 # Protobuf wire encoder and MVT v2.1 vector tile engine
│   ├── formats/               # GeoJSON, GPX, Polyline, OSM PBF, and native .rhumb binary
│   ├── navigation/            # Relative azimuth calculations and turn guidance
│   └── server/                # Embedded HTTP daemon and REST API router
├── benches/                   # Micro-benchmark suites for routing, matching, spatial index
├── c_api/                     # C header (rhumb.h), shared library, and C verification
├── python/                    # Python SDK, dataclasses, and test suite
├── data/                      # Synthetic GeoJSON street networks and GPX traces
├── docs/                      # Architectural and mathematical documentation
│   ├── ARCHITECTURE.md
│   ├── CONTRACTION_HIERARCHIES.md
│   ├── MAP_MATCHING_HMM.md
│   └── SPATIAL_INDEXING.md
├── scripts/                   # Automated test runners and zero-dash character verifier
├── web/                       # Offline native-engine routing workbench
└── v.mod                      # V module metadata
```

---

## Technical Documentation

For in-depth mathematical formulations and systems engineering details, refer to the documentation:

- [System Architecture Specification](docs/ARCHITECTURE.md)
- [Contraction Hierarchies Algorithm](docs/CONTRACTION_HIERARCHIES.md)
- [Binary graph integrity and CSR invariants](docs/BINARY_GRAPH_INTEGRITY.md)
- [HMM Map-Matching Mathematical Formulation](docs/MAP_MATCHING_HMM.md)
- [Spatial Indexing with Hilbert R*-Trees](docs/SPATIAL_INDEXING.md)

---

## License

MIT License. Designed and crafted with precision by Aneesh Krishna.
