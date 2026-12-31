# Hidden Markov Model (HMM) Map-Matching

Map-matching is the process of aligning a noisy, discretely sampled sequence of GPS coordinates onto a digital road network graph. Sensor multipath errors, urban canyon effects, and GPS jitter frequently place recorded coordinates dozens of meters away from the true road centerlines.

Rhumb implements the probabilistic Hidden Markov Model framework introduced by Paul Newson and John Krumm (ACM SIGSPATIAL 2009), using native log-space Viterbi trellis decoding.

---

## 1. Probabilistic Formulation

Given a sequence of `T` raw GPS observations `Z = (z_1, z_2, ..., z_T)` and a road network graph `G = (V, E)`, the goal is to determine the most probable sequence of road network states `S = (s_1, s_2, ..., s_T)` that generated the observations.

Each state `s_t` represents a specific projection onto a road segment `e in E`.

```
          z_1 (GPS Fix)          z_2 (GPS Fix)          z_3 (GPS Fix)
            o                      o                      o
            | (Emission)           | (Emission)           | (Emission)
            v                      v                      v
        [State s_1,1] --------> [State s_2,1] --------> [State s_3,1]
        [State s_1,2]    (Trans) [State s_2,2]    (Trans) [State s_3,2]
        [State s_1,3] --------> [State s_2,3] --------> [State s_3,3]
             t=1                    t=2                    t=3
```

By Bayes' theorem and the Markov property:
`P(S | Z) proportional to P(s_1) * p(z_1 | s_1) * Product_{t=2}^T [ p(z_t | s_t) * p(s_t | s_{t-1}) ]`

To avoid floating-point underflow, Rhumb operates strictly in log-likelihood space:
`L(S | Z) = ln p(z_1 | s_1) + Sum_{t=2}^T [ ln p(z_t | s_t) + ln p(s_t | s_{t-1}) ]`

---

## 2. Emission Probability Distribution

The emission probability `p(z_t | s_t)` models measurement error: the likelihood that a vehicle at network position `s_t` produces a recorded GPS fix `z_t`.

Rhumb models measurement error as a zero-mean Gaussian distribution with standard deviation `sigma_z` (typically 4.07 meters):
`p(z_t | s_t) = (1 / (sqrt(2 * pi) * sigma_z)) * exp(-0.5 * (||z_t - s_t|| / sigma_z)^2)`

In log-space:
`ln p(z_t | s_t) = -ln(sqrt(2 * pi) * sigma_z) - 0.5 * (d_m / sigma_z)^2`

Where `d_m = ||z_t - s_t||` is the orthogonal Haversine distance between the raw GPS fix `z_t` and its projection onto the road segment `s_t`. Projections with distances exceeding the spatial search radius (e.g. 50 meters) are pruned.

---

## 3. Transition Probability Distribution

The transition probability `p(s_t | s_{t-1})` models network connectivity: the likelihood that a vehicle moves from road state `s_{t-1}` to road state `s_t` during the elapsed sampling interval `Delta t`.

Newson and Krumm observe that on a road network, the actual road distance between two consecutive observations should closely match the straight-line Great-Circle distance between the raw GPS fixes:
- `d_euclid = Haversine(z_{t-1}, z_t)`
- `d_route = ShortestPath(s_{t-1}, s_t)`

The discrepancy `Delta d = |d_route - d_euclid|` is modeled using an exponential distribution with parameter `beta` (typically 3.0 meters):
`p(s_t | s_{t-1}) = (1 / beta) * exp(-|d_route - d_euclid| / beta)`

In log-space:
`ln p(s_t | s_{t-1}) = -ln(beta) - (|d_route - d_euclid| / beta)`

### Feasible Transitions
- If two candidates lie on the same directed edge and their along-track fractions are nondecreasing, `d_route` is calculated directly from their fractions `(frac_t - frac_{t-1}) * length_m`.
- Moving backward on a directed edge requires a real route from its target back to its source, with the two partial-edge lengths. Two-way road import creates two oriented arcs; each candidate still follows its stored orientation. A direction flag alone does not synthesize a reverse arc.
- If two candidates are geographically disconnected in the road graph, `ln p(s_t | s_{t-1}) = -infinity`.

---

## 4. Viterbi Trellis Dynamic Programming

The optimal state sequence `S* = argmax_S L(S | Z)` is computed using the Viterbi dynamic programming algorithm over a trellis matrix:

1. **Initialization (t = 0):**
   For each candidate `j` at step 0:
   `V(0, j) = ln p(z_0 | s_{0,j})`
   `backtrack[0][j] = -1`

2. **Recursion (t = 1 to T - 1):**
   For each candidate `j` at step `t`:
   `V(t, j) = ln p(z_t | s_{t,j}) + max_i [ V(t - 1, i) + ln p(s_{t,j} | s_{t-1,i}) ]`
   `backtrack[t][j] = argmax_i [ V(t - 1, i) + ln p(s_{t,j} | s_{t-1,i}) ]`

3. **Termination:**
   `best_final = argmax_j V(T - 1, j)`

4. **Backtracking:**
   Trace `backtrack[t][current_state]` from `t = T - 1` back to `t = 0` to yield the maximum-scoring sequence within each connected decoded segment.

---

## 5. Discontinuity Handling and Gap Recovery

In real-world tracking datasets, vehicles pass through tunnels, experience GPS dropouts, or temporarily drive outside mapped areas.

Rhumb provides gap-resilient recovery:
- If observation `t` has zero road candidates within the search radius, the trellis treats step `t` as a discontinuity, resetting state expansion at step `t + 1`.
- An unmatched observation retains its raw coordinate; a layer without reachable predecessors begins another decoded segment. Neither establishes a continuous road route.
- Average match confidence is reported as the normalized mean of individual candidate emission confidences.


### Temporal segment boundaries

A GPX timestamp is explicitly observed even when its Unix value is zero or
negative. For older callers, a positive finite timestamp without an explicit
presence flag is also observed. Absent or non-finite values do not establish
a temporal gap. A new GPX track or track section always separates decoding,
even when its first sample has no timestamp. For successive
known timestamps, a forward interval strictly greater than the configured
`MapMatcher.max_gap_sec` (default 120 seconds) starts a new trellis segment.
An empty candidate layer also separates segments. The next segment starts
with its local emission values and no predecessor link. Backtracking
therefore selects the best path within each previous segment independently.
Equal scores choose the lower edge ID, keeping the result deterministic.

The native match result exposes `segment_starts`, the zero-based indices
of the first matched sample in each segment, excluding unmatched fixes, and
`segments` with half-open observation ranges and selected transition lengths.
The forward trellis retains the length corresponding to each winning
predecessor; backtracking selects that same length without another routing
query. Each segment sums only adjacent transitions in its selected path;
there is no length contribution at reset or unmatched samples. This adds
one scalar per candidate state (O(sum of candidate counts) storage), not
another graph search.
It still returns one aligned point per input fix and the unmatched sentinel.
The existing flat geometry and total distance remain a projection-sample
polyline and sum of geodesic chords (including original unmatched fixes),
not a continuous road path or a network-distance measurement. Segment
indices can be used to avoid joining observations across known gaps.
A layer with no reachable predecessor also starts a new segment. Unreachable candidates in a layer with at least one valid predecessor remain excluded; they do not receive a separate emission-only restart. The network distance is the length of the path selected by the existing vehicle-profile cost router, not a pure geometric shortest-path distance.

The native fixtures cover parallel road candidates at temporal thresholds,
equal and absent times, missing fixes, one-point traces, duplicate-projection
ties, disconnected layers, infeasible backward arcs, reachable cycles, and
mixed layers with one unreachable candidate. All coordinates are synthetic.

### Per-trace directed link reuse

A transition between different projected arcs decomposes into the distance
from the first projection to its arc target, the profile-cost route between
ordered endpoint nodes, and the distance from the second arc source to its
projection. For a fixed graph and profile the middle link is independent of
the projection fractions. The matcher keeps a request-local cache keyed by
ordered node pair, including unreachable links. It admits at most 4,096
entries; after saturation new links are searched normally. Direct forward
same-arc and adjacent-node transitions require no graph search. No cache
survives a separate match request or profile change.

Cache keys are directional and do not change the chosen route or the
probability recurrence. The reference test checks 10,752 projected
transitions across 64 tiny graph subsets against a separate Floyd-Warshall
oracle with uniform traversal speed. Additional fixtures compare exhaustive
three-state paths against the native trellis, and compare a cache-enabled
full trace against the uncached implementation. A repeated-link fixture
checks 256 actual router invocations without reuse versus two with reuse;
a no-reuse fixture checks twelve invocations on both paths. These are
operation counts, not runtime throughput or reconstructed road geometry.

### GPX ingestion and native CLI export

The pinned V standard XML parser reads unprefixed GPX track/section/point
children, including inline and multiline elements, quoted attributes, and
self-closing points. DTDs are rejected before parsing; malformed document,
strict coordinate and supplied timestamp/speed errors reject the trace.
RFC 3339 timestamps are normalized to absolute seconds, including numeric
UTC offsets and fractional seconds. Missing time remains unspecified rather
than being replaced by an invented cadence. A track section start survives
round-trip export, including epoch zero and ordinary positive timestamps.
The CLI exports one GeoJSON LineString per selected contiguous segment;
its geometry is projected samples, not reconstructed road geometry. A
single selected sample repeats its position solely to meet the LineString
minimum. The collection summary contains matched/unmatched counts, explicit
unmatched sample indices, segment count and selected network transition
length. It does not invent an elapsed trip duration. The older local HTTP
match response still has its legacy flat projected geometry and distance-based
duration estimate until its SDK and workbench consumers migrate together.
