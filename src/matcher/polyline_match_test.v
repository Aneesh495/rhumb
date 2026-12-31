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
