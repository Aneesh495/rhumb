module routing

import core
import graph

const oracle_nodes = 6
const oracle_unreachable = u64(0xffffffffffffffff)

fn small_oracle_fixture(seed int) (graph.Graph, []u64) {
	point := core.Coord{lat: 0.0, lon: 0.0}
	mut b := graph.new_graph_builder()
	mut reference := []u64{len: oracle_nodes * oracle_nodes, init: oracle_unreachable}
	for i in 0 .. oracle_nodes {
		b.add_node(i64(i + 1), point, 0.0)
		reference[i * oracle_nodes + i] = 0
	}
	for i in 0 .. oracle_nodes {
		for j in 0 .. oracle_nodes {
			if i == j {
				continue
			}
			// Vary topology, include disjoint components and parallel edges.
			if seed % 4 == 0 && (i < 3) != (j < 3) {
				continue
			}
			if (i * 37 + j * 19 + seed * 13 + i * j * 7) % 5 >= 2 {
				continue
			}
			metres := 1 + (i * 11 + j * 17 + seed * 5) % 29
			b.add_edge(u32(i), u32(j), f64(metres), 36.0, graph.HighwayClass.primary,
				graph.access_car, graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'edge', [point, point])
			reference[i * oracle_nodes + j] = u64(metres) * 100
			if (i + j + seed) % 3 == 0 {
				b.add_edge(u32(i), u32(j), f64(metres + 13), 36.0, graph.HighwayClass.primary,
					graph.access_car, graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'parallel', [point, point])
			}
		}
	}
	// Floyd-Warshall with u64 costs, deliberately independent of the native
	// priority queue, path builder, heuristic and reserved u32 cost algebra.
	for k in 0 .. oracle_nodes {
		for i in 0 .. oracle_nodes {
			for j in 0 .. oracle_nodes {
				left := reference[i * oracle_nodes + k]
				right := reference[k * oracle_nodes + j]
				if left != oracle_unreachable && right != oracle_unreachable {
					candidate := left + right
					if candidate < reference[i * oracle_nodes + j] {
						reference[i * oracle_nodes + j] = candidate
					}
				}
			}
		}
	}
	return b.build(), reference
}

fn check_oracle_route(res RouteResult, expected u64, g &graph.Graph, source u32, target u32) {
	assert expected != oracle_unreachable
	assert res.found
	assert u64(res.duration_ms) == expected
	assert res.node_path.len == res.edge_path.len + 1
	assert res.node_path[0] == source
	assert res.node_path.last() == target
	mut independent_sum := u64(0)
	for i, e_id in res.edge_path {
		assert int(e_id) < g.edges.len
		edge := g.edges[e_id]
		assert edge.source == res.node_path[i]
		assert edge.target == res.node_path[i + 1]
		independent_sum += u64(edge.length_m) * 100
	}
	assert independent_sum == expected
}

fn test_directed_graph_oracle_for_standard_routers() {
	car := graph.car_profile()
	for seed in 0 .. 20 {
		g, matrix := small_oracle_fixture(seed)
		alt := preprocess_alt(&g, 3, car)
		for i in 0 .. oracle_nodes {
			for j in 0 .. oracle_nodes {
				s := u32(i)
				t := u32(j)
				expected := matrix[i * oracle_nodes + j]
				if result := dijkstra_shortest_path(&g, s, t, car) {
					check_oracle_route(result, expected, &g, s, t)
				} else { assert expected == oracle_unreachable }
				if result := bidirectional_dijkstra(&g, s, t, car) {
					check_oracle_route(result, expected, &g, s, t)
				} else { assert expected == oracle_unreachable }
				if result := astar_shortest_path(&g, s, t, car) {
					check_oracle_route(result, expected, &g, s, t)
				} else { assert expected == oracle_unreachable }
				if result := bidirectional_astar(&g, s, t, car) {
					check_oracle_route(result, expected, &g, s, t)
				} else { assert expected == oracle_unreachable }
				if result := alt.query(&g, s, t, car) {
					check_oracle_route(result, expected, &g, s, t)
				} else { assert expected == oracle_unreachable }
			}
		}
	}
	println('directed oracle: 3600 standard route comparisons')
}

fn test_directed_graph_oracle_for_contraction_hierarchies() {
	car := graph.car_profile()
	for seed in 0 .. 20 {
		g, matrix := small_oracle_fixture(seed)
		ch := ch_preprocess(&g, car)
		for i in 0 .. oracle_nodes {
			for j in 0 .. oracle_nodes {
				s := u32(i)
				t := u32(j)
				expected := matrix[i * oracle_nodes + j]
				if result := ch_query(&ch, s, t, &g) {
					check_oracle_route(result, expected, &g, s, t)
				} else { assert expected == oracle_unreachable }
			}
		}
	}
	println('directed oracle: 720 contraction hierarchy comparisons')
}

fn test_astar_validates_heuristic_against_actual_edge_costs() {
	// A synthetic imported shortcut has a short authoritative length despite
	// a distant displayed vertex. Geometric heuristics cannot assume the
	// coordinates bound traversal time without validating that condition.
	mut b := graph.new_graph_builder()
	coords := [core.Coord{lat: 0.0, lon: 0.0}, core.Coord{lat: 0.0, lon: 0.001},
		core.Coord{lat: 0.0, lon: 1.0}]
	for i, pos in coords {
		b.add_node(i64(i + 1), pos, 0.0)
	}
	b.add_edge(0, 1, 100.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'direct', [coords[0], coords[1]])
	b.add_edge(0, 2, 10.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'short1', [coords[0], coords[2]])
	b.add_edge(2, 1, 10.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'short2', [coords[2], coords[1]])
	g := b.build()
	car := graph.car_profile()
	d := dijkstra_shortest_path(&g, 0, 1, car) or { panic('Dijkstra reference missing') }
	a := astar_shortest_path(&g, 0, 1, car) or { panic('A* route missing') }
	bi := bidirectional_astar(&g, 0, 1, car) or { panic('bidirectional A* route missing') }
	println('shortcut distances: ${d.duration_ms} ${a.duration_ms} ${bi.duration_ms}')
	assert d.duration_ms == 2000
	assert a.duration_ms == 2000 && a.node_path == [u32(0), u32(2), u32(1)]
	assert bi.duration_ms == 2000 && bi.node_path == a.node_path
}
