module matcher

import core
import graph
import math

fn test_projection_is_global_along_bent_edge() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 0.0}
	knee := core.Coord{lat: 0.0, lon: 0.0001}
	z := core.Coord{lat: 0.0002, lon: 0.0001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	b.add_edge(u, v, 30.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'bent', [a, knee, knee, z])
	g := b.build()
	p := core.Coord{lat: 0.00015, lon: 0.0001}
	edge_id, proj := g.find_nearest_edge(p, 50.0) or { panic('nearest edge missing') }
	assert edge_id == 0
	assert proj.distance_m < 0.01
	// 1 unit along the horizontal leg and 1.5 along the vertical leg.
	assert math.abs(proj.fraction - 5.0 / 6.0) < 0.0001
	m := new_map_matcher()
	res := m.match_trajectory(&g, [GPSPoint{coord: a}, GPSPoint{coord: p}], graph.car_profile()) or {
		panic('match failed')
	}
	assert res.matched_points.len == 2
	assert res.matched_points[0].confidence > 0.99
	assert res.matched_points[1].distance_m < 0.01
	assert res.matched_edges == [u32(0)]
	assert math.abs(res.matched_points[1].matched_coord.lat - p.lat) < 1e-8
}

fn test_match_candidates_obey_vehicle_access() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	c := core.Coord{lat: 0.0002, lon: 1.0}
	d := core.Coord{lat: 0.0002, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	w := b.add_node(3, c, 0)
	x := b.add_node(4, d, 0)
	b.add_edge(u, v, 111.0, 20.0, .footway, graph.access_foot, .forward_only,
		.asphalt, 'foot only', []core.Coord{})
	b.add_edge(w, x, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'car only', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	points := [GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0002}},
		GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0008}}]
	for n in 1 .. 3 {
		res := m.match_trajectory(&g, points[..n], graph.car_profile()) or {
			panic('car match missing')
		}
		assert res.matched_edges == [u32(1)]
		foot := m.match_trajectory(&g, points[..n], graph.foot_profile()) or {
			panic('foot match missing')
		}
		assert foot.matched_edges == [u32(0)]
	}
}

fn test_unmatched_fix_does_not_alias_edge_zero() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'road', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	pts := [GPSPoint{coord: a}, GPSPoint{coord: core.Coord{lat: 0.1, lon: 1.0}},
		GPSPoint{coord: z}]
	res := m.match_trajectory(&g, pts, graph.car_profile()) or { panic('match missing') }
	assert res.matched_points[0].edge_id == 0
	assert res.matched_points[1].edge_id == graph.infinity_weight
	assert res.matched_points[2].edge_id == 0
}


fn test_temporal_gap_restarts_viterbi_from_local_emissions() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	c := core.Coord{lat: 0.0002, lon: 1.0}
	d := core.Coord{lat: 0.0002, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	w := b.add_node(3, c, 0)
	x := b.add_node(4, d, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'lower', []core.Coord{})
	b.add_edge(w, x, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'upper', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	first := GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0002}, timestamp_sec: 1000.0}
	second := GPSPoint{coord: core.Coord{lat: 0.0002, lon: 1.0008}, timestamp_sec: 1120.01}
	res := m.match_trajectory(&g, [first, second], graph.car_profile()) or {
		panic('gap match missing')
	}
	// The disconnected roads both lie within the candidate radius. A long
	// sampling gap means each segment must choose its own closest candidate.
	assert res.matched_points[0].edge_id == 0
	assert res.matched_points[1].edge_id == 1
	assert res.segment_starts == [0, 1]

	// Exactly the threshold, equal timestamps and absent telemetry keep
	// the previous transition semantics, rather than splitting on every fix.
	for ts in [f64(1120.0), 1000.0, 0.0] {
		continuous := m.match_trajectory(&g, [first, GPSPoint{coord: second.coord, timestamp_sec: ts}], graph.car_profile()) or {
			panic('continuous match missing')
		}
		assert continuous.segment_starts == [0]
		assert continuous.matched_points[0].edge_id == continuous.matched_points[1].edge_id
	}
	missing := GPSPoint{coord: core.Coord{lat: 0.1, lon: 1.0}}
	split := m.match_trajectory(&g, [missing, first, missing, second, missing], graph.car_profile()) or {
		panic('missing-fix match missing')
	}
	assert split.segment_starts == [1, 3]
	assert split.matched_points.len == 5
	for i in [0, 2, 4] {
		assert split.matched_points[i].edge_id == graph.infinity_weight
	}
	assert split.matched_points[1].edge_id == 0
	assert split.matched_points[3].edge_id == 1
	single := m.match_trajectory(&g, [first], graph.car_profile()) or { panic('single match missing') }
	assert single.segment_starts == [0]
}

fn test_duplicate_projection_ties_choose_lower_edge_id() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	w := b.add_node(3, a, 0)
	x := b.add_node(4, z, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'first', []core.Coord{})
	b.add_edge(w, x, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'duplicate', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	pts := [GPSPoint{coord: a}, GPSPoint{coord: z}]
	res := m.match_trajectory(&g, pts, graph.car_profile()) or { panic('tie match missing') }
	assert res.segment_starts == [0]
	assert res.matched_edges == [u32(0)]
}


fn test_short_gap_between_disconnected_roads_starts_new_segment() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	c := core.Coord{lat: 0.002, lon: 1.0}
	d := core.Coord{lat: 0.002, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	w := b.add_node(3, c, 0)
	x := b.add_node(4, d, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'lower', []core.Coord{})
	b.add_edge(w, x, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'upper', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	pts := [
		GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0002}, timestamp_sec: 1000.0},
		GPSPoint{coord: core.Coord{lat: 0.002, lon: 1.0008}, timestamp_sec: 1001.0},
	]
	res := m.match_trajectory(&g, pts, graph.car_profile()) or { panic('disconnected match missing') }
	assert res.matched_points[0].edge_id == 0
	assert res.matched_points[1].edge_id == 1
	assert res.segment_starts == [0, 1]
}

fn test_infeasible_backward_oneway_does_not_join_samples() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'one way', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	pts := [
		GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0008}, timestamp_sec: 1000.0},
		GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0002}, timestamp_sec: 1001.0},
	]
	res := m.match_trajectory(&g, pts, graph.car_profile()) or { panic('reverse match missing') }
	assert res.matched_points[0].edge_id == 0
	assert res.matched_points[1].edge_id == 0
	assert res.segment_starts == [0, 1]
}


fn test_backward_directed_transition_requires_reachable_cycle() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'forward', []core.Coord{})
	b.add_edge(v, u, 300.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'return arc', [z, core.Coord{lat: 0.001, lon: 1.0005}, a])
	g := b.build()
	m := new_map_matcher()
	start := MatchCandidate{edge_id: 0, fraction: 0.8}
	finish := MatchCandidate{edge_id: 0, fraction: 0.2}
	distance := m.compute_network_distance(&g, start, finish, graph.car_profile()) or {
		panic('cycle should be reachable')
	}
	assert math.abs(distance - 344.4) < 1e-9
}

fn test_unreachable_candidate_does_not_restart_connected_layer() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	c := core.Coord{lat: 0.0004, lon: 1.0006}
	d := core.Coord{lat: 0.0004, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	w := b.add_node(3, c, 0)
	x := b.add_node(4, d, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'lower', []core.Coord{})
	b.add_edge(w, x, 44.0, 30.0, .residential, graph.access_car, .forward_only,
		.asphalt, 'upper', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	pts := [
		GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0001}, timestamp_sec: 1000.0},
		GPSPoint{coord: core.Coord{lat: 0.0004, lon: 1.0008}, timestamp_sec: 1001.0},
	]
	// The first sample has only the lower candidate. The upper candidate
	// is a better local emission for the second but has no predecessor.
	assert m.find_candidates(&g, pts[0], graph.car_profile()).len == 1
	assert m.find_candidates(&g, pts[1], graph.car_profile()).len == 2
	res := m.match_trajectory(&g, pts, graph.car_profile()) or { panic('mixed match missing') }
	assert res.segment_starts == [0]
	assert res.matched_edges == [u32(0)]
}

fn test_bidirectional_metadata_does_not_invent_reverse_arc() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 0.0, lon: 1.0}
	z := core.Coord{lat: 0.0, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	b.add_edge(u, v, 111.0, 30.0, .residential, graph.access_car, .bidirectional,
		.asphalt, 'single stored arc', []core.Coord{})
	g := b.build()
	m := new_map_matcher()
	pts := [GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0008}},
		GPSPoint{coord: core.Coord{lat: 0.0, lon: 1.0002}}]
	res := m.match_trajectory(&g, pts, graph.car_profile()) or { panic('match missing') }
	assert res.segment_starts == [0, 1]
	// The same metadata with an actual reverse arc admits the reverse trace.
	b.add_edge(v, u, 111.0, 30.0, .residential, graph.access_car, .bidirectional,
		.asphalt, 'stored reverse arc', []core.Coord{})
	both := b.build()
	joined := m.match_trajectory(&both, pts, graph.car_profile()) or { panic('match missing') }
	assert joined.segment_starts == [0]
	assert joined.matched_edges == [u32(1)]
}

// Independent all-pairs distance oracle. Every road has the same speed, so
// integer metres order paths exactly as the native profile-cost router does.
fn test_directed_transition_distance_oracle() {
	mut checked := 0
	mut unreachable := 0
	m := new_map_matcher()
	profile := graph.car_profile()
	from_nodes := [0, 0, 1, 2, 2, 3]
	to_nodes := [1, 2, 2, 0, 3, 1]
	lengths := [f64(10.0), 40.0, 20.0, 30.0, 15.0, 25.0]
	for mask in 0 .. 64 {
		mut b := graph.new_graph_builder()
		for k in 0 .. 4 {
			b.add_node(i64(k + 1), core.Coord{lat: 1.0, lon: 1.0 + f64(k) * 0.001}, 0)
		}
		for k in 0 .. from_nodes.len {
			if (mask & (1 << k)) != 0 {
				b.add_edge(u32(from_nodes[k]), u32(to_nodes[k]), lengths[k], 36.0,
					.residential, graph.access_car, .forward_only, .asphalt, 'fixture', []core.Coord{})
			}
		}
		g := b.build()
		mut dist := []f64{len: 16, init: -1.0}
		for k in 0 .. 4 {
			dist[k * 4 + k] = 0.0
		}
		for edge in g.edges {
			idx := int(edge.source) * 4 + int(edge.target)
			if dist[idx] < 0.0 || edge.length_m < dist[idx] {
				dist[idx] = edge.length_m
			}
		}
		for k in 0 .. 4 {
			for i in 0 .. 4 {
				for j in 0 .. 4 {
					left := dist[i * 4 + k]
					right := dist[k * 4 + j]
					if left >= 0.0 && right >= 0.0 {
						alt := left + right
						idx := i * 4 + j
						if dist[idx] < 0.0 || alt < dist[idx] {
							dist[idx] = alt
						}
					}
				}
			}
		}
		for first in g.edges {
			for second in g.edges {
				for f in [f64(0.0), 0.2, 0.8, 1.0] {
					for h in [f64(0.0), 0.2, 0.8, 1.0] {
						mut expected := -1.0
						if first.edge_id == second.edge_id && h >= f {
							expected = (h - f) * first.length_m
						} else {
							link := dist[int(first.target) * 4 + int(second.source)]
							if link >= 0.0 {
								expected = (1.0 - f) * first.length_m + link + h * second.length_m
							}
						}
						checked++
						actual := m.compute_network_distance(&g,
							MatchCandidate{edge_id: first.edge_id, fraction: f},
							MatchCandidate{edge_id: second.edge_id, fraction: h}, profile) or {
							assert expected < 0.0
							unreachable++
							continue
						}
						assert expected >= 0.0
						assert math.abs(actual - expected) < 1e-9
					}
				}
			}
		}
	}
	assert checked == 10752
	assert unreachable > 0
}

fn test_transition_cache_reuses_reachable_and_unreachable_links() {
	mut b := graph.new_graph_builder()
	for k in 0 .. 6 {
		b.add_node(i64(k + 1), core.Coord{lat: 1.0, lon: 1.0 + f64(k) * 0.001}, 0)
	}
	for arc in [[0, 1], [1, 2], [2, 3], [4, 5]] {
		b.add_edge(u32(arc[0]), u32(arc[1]), 100.0, 36.0, .residential,
			graph.access_car, .forward_only, .asphalt, 'fixture', []core.Coord{})
	}
	g := b.build()
	m := new_map_matcher()
	profile := graph.car_profile()
	mut cached := TransitionDistanceCache{}
	mut literal := TransitionDistanceCache{enabled: false}
	for i in 0 .. 128 {
		a := MatchCandidate{edge_id: 0, fraction: f64(i % 10) / 10.0}
		connected := MatchCandidate{edge_id: 2, fraction: f64((i + 3) % 10) / 10.0}
		missing := MatchCandidate{edge_id: 3, fraction: 0.5}
		expected := m.compute_network_distance_cached(&g, a, connected, profile, mut literal) or {
			panic('expected connected route')
		}
		actual := m.compute_network_distance_cached(&g, a, connected, profile, mut cached) or {
			panic('cached connected route missing')
		}
		assert actual == expected
		if unexpected := m.compute_network_distance_cached(&g, a, missing, profile, mut literal) {
			panic('unexpected literal distance ${unexpected}')
		}
		if unexpected := m.compute_network_distance_cached(&g, a, missing, profile, mut cached) {
			panic('unexpected cached distance ${unexpected}')
		}
	}
	assert literal.route_queries == 256
	assert cached.route_queries == 2
	assert cached.cache_hits == 254
	assert cached.links.len == 2
}

fn test_full_match_cache_preserves_decoding() {
	mut b := graph.new_graph_builder()
	a := core.Coord{lat: 1.0, lon: 1.0}
	z := core.Coord{lat: 1.0, lon: 1.001}
	c := core.Coord{lat: 1.0002, lon: 1.0}
	d := core.Coord{lat: 1.0002, lon: 1.001}
	u := b.add_node(1, a, 0)
	v := b.add_node(2, z, 0)
	w := b.add_node(3, c, 0)
	x := b.add_node(4, d, 0)
	for arc in [[u, v], [v, u], [w, x], [x, w], [v, x], [x, v], [u, w], [w, u]] {
		b.add_edge(arc[0], arc[1], 100.0, 36.0, .residential, graph.access_car,
			.forward_only, .asphalt, 'synthetic', []core.Coord{})
	}
	g := b.build()
	m := new_map_matcher()
	profile := graph.car_profile()
	mut pts := []GPSPoint{}
	for i in 0 .. 48 {
		pts << GPSPoint{coord: core.Coord{lat: 1.0 + f64(i % 2) * 0.00016,
			lon: 1.0001 + f64(i % 8) * 0.0001}, timestamp_sec: 1000.0 + f64(i)}
	}
	mut cached := TransitionDistanceCache{}
	mut literal := TransitionDistanceCache{enabled: false}
	first := m.match_trajectory_with_cache(&g, pts, profile, mut literal) or { panic('literal match missing') }
	second := m.match_trajectory_with_cache(&g, pts, profile, mut cached) or { panic('cached match missing') }
	assert first.matched_edges == second.matched_edges
	assert first.segment_starts == second.segment_starts
	assert first.total_distance_m == second.total_distance_m
	assert first.average_confidence == second.average_confidence
	assert first.matched_points.len == second.matched_points.len
	for i in 0 .. first.matched_points.len {
		assert first.matched_points[i].edge_id == second.matched_points[i].edge_id
		assert first.matched_points[i].distance_m == second.matched_points[i].distance_m
	}
	assert literal.route_queries > cached.route_queries
	assert cached.route_queries <= 12
	assert cached.links.len <= transition_cache_limit

	// Independently enumerate every three-state path instead of a trellis.
	// The route primitive is separately checked against Floyd-Warshall.
	short := pts[..3]
	first_c := m.find_candidates(&g, short[0], profile)
	middle_c := m.find_candidates(&g, short[1], profile)
	last_c := m.find_candidates(&g, short[2], profile)
	d01 := core.haversine_distance_m(short[0].coord, short[1].coord)
	d12 := core.haversine_distance_m(short[1].coord, short[2].coord)
	mut best := -math.max_f64
	mut best_edges := []u32{}
	for a0 in first_c {
		for a1 in middle_c {
			r01 := m.compute_network_distance(&g, a0, a1, profile) or { continue }
			for a2 in last_c {
				r12 := m.compute_network_distance(&g, a1, a2, profile) or { continue }
				e0 := -math.log(math.sqrt(2.0 * math.pi) * m.sigma_z) -
					a0.distance_m * a0.distance_m / (2.0 * m.sigma_z * m.sigma_z)
				e1 := -math.log(math.sqrt(2.0 * math.pi) * m.sigma_z) -
					a1.distance_m * a1.distance_m / (2.0 * m.sigma_z * m.sigma_z)
				e2 := -math.log(math.sqrt(2.0 * math.pi) * m.sigma_z) -
					a2.distance_m * a2.distance_m / (2.0 * m.sigma_z * m.sigma_z)
				t01 := -math.log(m.beta) - math.abs(r01 - d01) / m.beta
				t12 := -math.log(m.beta) - math.abs(r12 - d12) / m.beta
				score := e0 + t01 + e1 + t12 + e2
				tie := best_edges.len == 0 || a2.edge_id < best_edges[2] ||
					(a2.edge_id == best_edges[2] && (a1.edge_id < best_edges[1] ||
					(a1.edge_id == best_edges[1] && a0.edge_id < best_edges[0])))
				if score > best || (score == best && tie) {
					best = score
					best_edges = [a0.edge_id, a1.edge_id, a2.edge_id]
				}
			}
		}
	}
	assert best_edges.len == 3
	literal_short := m.match_trajectory(&g, short, profile) or { panic('short match missing') }
	assert literal_short.segment_starts == [0]
	assert literal_short.matched_points.map(it.edge_id) == best_edges
	println('MATCH-CACHE literal_routes=${literal.route_queries} cached_routes=${cached.route_queries} hits=${cached.cache_hits}')
}

fn test_transition_cache_no_reuse_control() {
	mut b := graph.new_graph_builder()
	for k in 0 .. 4 {
		b.add_node(i64(k + 1), core.Coord{lat: 1.0, lon: 1.0 + f64(k) * 0.001}, 0)
	}
	for arc in [[0, 1], [1, 2], [2, 3], [3, 0]] {
		b.add_edge(u32(arc[0]), u32(arc[1]), 100.0, 36.0, .residential,
			graph.access_car, .forward_only, .asphalt, 'fixture', []core.Coord{})
	}
	g := b.build()
	profile := graph.car_profile()
	mut cache := TransitionDistanceCache{}
	mut literal := TransitionDistanceCache{enabled: false}
	for u in 0 .. 4 {
		for v in 0 .. 4 {
			if u == v { continue }
			expected := literal.link_distance(&g, u32(u), u32(v), profile) or {
				panic('ring should be reachable')
			}
			actual := cache.link_distance(&g, u32(u), u32(v), profile) or {
				panic('cached ring route missing')
			}
			assert actual == expected
		}
	}
	assert cache.route_queries == 12
	assert literal.route_queries == 12
	assert cache.cache_hits == 0
}
