# Geographic A* potential contract

A straight-line distance divided by a nominal maximum speed is a useful ordering estimate, not an unconditional lower bound: imported edge lengths, explicit speed overrides and profile surface multipliers need not obey that assumption. Before running A*, Rhumb checks the actual integer heuristic \(h(t)=0\) and \(h(u)\le c(u,v)+h(v)\) for every usable directed edge. Telescoping along any path proves admissibility; the inequality also implies nondecreasing A* path priorities. For symmetric bidirectional search with \(p=(h_t-h_s)/2\), verify \(p(u)-p(v)\le c(u,v)\) for every forward arc, which is exactly nonnegative reduced cost in both directions. If the check fails, use the corresponding exact Dijkstra search instead. No profile or public mutable graph is assumed to retain an earlier certificate.

A three-node shortcut fixture intentionally contains inconsistent imported coordinates/lengths; its exact cost is 2000 ms, while the direct route costs 10000 ms. Both A* variants must agree with the native Dijkstra control. This validation costs O(V+E) once per query and prevents unsupported early termination on nonadmissible potentials; it is not a latency improvement. A future graph/profile-bound immutable index can amortize the certificate. Unreachable arcs are excluded from the check, and arithmetic uses wide comparison so a sentinel overflow does not masquerade as a violation.


## Landmark tables are evidence about a particular graph

For ALT, the two directed landmark inequalities are
`d(u,t) >= d(L,t)-d(L,u)` and `d(u,t) >= d(u,L)-d(t,L)`.
Their maximum with zero is a lower bound when the distances correspond to
the current graph and traversal costs. A public table can outlive its graph
or vehicle profile, so the query first checks dimensions, computes the
current target potential for every vertex, and verifies the same integer
edge inequality as geographic A*. An invalid certificate falls back to
Dijkstra, not a stale priority. Undefined (infinite) landmark differences
contribute no bound. A malformed table queried directly returns zero.

With `k` landmarks, the query certification costs `O(kV+E)` time and
`O(V)` temporary potential storage, beyond the `O(kV)` precomputed tables.
This is a correctness contract, not a claimed acceleration.
A directed fixture makes a previous 100,000 ms landmark estimate invalid
by shortening an edge, giving a literal current 2,000 ms route versus the
10,000 ms direct route. A larger graph and malformed table must also use
the exact fallback rather than access an invalid array index.
