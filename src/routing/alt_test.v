module routing

import graph
import core
import math

fn test_alt_preprocessing_and_routing() {
	g := create_sample_grid_graph()
	car := graph.car_profile()

	alt := preprocess_alt(&g, 4, car)
	assert alt.landmarks.len > 0
	assert alt.landmarks.len <= 4

	// Heuristic bound from node 0 to node 8 should be positive and <= true distance
	h := alt.heuristic_ms(0, 8)
	res_dijkstra := dijkstra_shortest_path(&g, 0, 8, car) or { panic('dijkstra failed') }

	assert h <= res_dijkstra.duration_ms

	// ALT query must match Dijkstra shortest path result
	res_alt := alt.query(&g, 0, 8, car) or { panic('alt query failed') }
	assert res_alt.found
	assert res_alt.duration_ms == res_dijkstra.duration_ms
	assert res_alt.distance_m == res_dijkstra.distance_m
	assert res_alt.node_path[0] == 0
	assert res_alt.node_path[res_alt.node_path.len - 1] == 8
}


fn alt_profile_fixture(detour_second f64, extra_node bool) graph.Graph {
	point := core.Coord{lat: 0.0, lon: 0.0}
	mut builder := graph.new_graph_builder()
	count := if extra_node { 4 } else { 3 }
	for i in 0 .. count {
		builder.add_node(i64(i + 1), point, 0.0)
	}
	builder.add_edge(0, 2, 100.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'direct', [point, point])
	builder.add_edge(0, 1, 10.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'first', [point, point])
	builder.add_edge(1, 2, detour_second, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'second', [point, point])
	if extra_node {
		builder.add_edge(2, 3, 10.0, 36.0, graph.HighwayClass.primary, graph.access_car,
			graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'extended', [point, point])
	}
	return builder.build()
}

fn test_alt_revalidates_stale_directed_landmark_distances() {
	car := graph.car_profile()
	original := alt_profile_fixture(1000.0, false)
	alt := preprocess_alt(&original, 3, car)
	assert alt.heuristic_ms(1, 2) == 100000
	// Same vertex IDs, changed authoritative traversal distance. The
	// old target landmark bound would hide the now-cheaper detour.
	current := alt_profile_fixture(10.0, false)
	actual := alt.query(&current, 0, 2, car) or { panic('route missing') }
	println('stale landmark: ${actual.duration_ms} ms; literal expected 2000 ms')
	assert actual.duration_ms == 2000
	assert actual.node_path == [u32(0), u32(1), u32(2)]
	baseline := alt.query(&original, 0, 2, car) or { panic('original route missing') }
	assert baseline.duration_ms == 10000
}

fn test_alt_handles_mismatched_and_malformed_landmark_dimensions() {
	car := graph.car_profile()
	original := alt_profile_fixture(10.0, false)
	alt := preprocess_alt(&original, 3, car)
	larger := alt_profile_fixture(10.0, true)
	route := alt.query(&larger, 0, 3, car) or { panic('extended route missing') }
	assert route.duration_ms == 3000
	assert alt.heuristic_ms(0, 3) == 0
	malformed := ALTRouter{
		landmarks: [u32(0)]
		dist_from_landmark: [[u32(0), u32(1000), u32(2000)]]
		dist_to_landmark: [][]u32{}
	}
	assert malformed.heuristic_ms(0, 2) == 0
	recovered := malformed.query(&original, 0, 2, car) or { panic('fallback missing') }
	assert recovered.duration_ms == 2000
}


fn test_alt_profile_only_changes_and_invalid_surface() {
	point := core.Coord{lat: 0.0, lon: 0.0}
	mut b := graph.new_graph_builder()
	for i in 0 .. 3 {
		b.add_node(i64(i + 1), point, 0.0)
	}
	b.add_edge(0, 2, 100.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'direct', [point, point])
	b.add_edge(0, 1, 10.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.gravel, 'first', [point, point])
	b.add_edge(1, 2, 10.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.gravel, 'second', [point, point])
	g := b.build()
	mut slow_factors := map[graph.SurfaceType]f32{}
	slow_factors[graph.SurfaceType.gravel] = f32(0.01)
	slow := graph.VehicleProfile{access_mask: graph.access_car, surface_factors: slow_factors}
	fast := graph.VehicleProfile{access_mask: graph.access_car}
	alt := preprocess_alt(&g, 3, slow)
	assert (alt.query(&g, 0, 2, slow) or { panic('slow route missing') }).duration_ms == 10000
	assert (alt.query(&g, 0, 2, fast) or { panic('fast route missing') }).duration_ms == 2000
	for count in [-1, 0] {
		none_alt := preprocess_alt(&g, count, fast)
		assert none_alt.landmarks.len == 0
		assert (none_alt.query(&g, 0, 2, fast) or { panic('fallback missing') }).duration_ms == 2000
	}
	mut invalid_factors := map[graph.SurfaceType]f32{}
	invalid_factors[graph.SurfaceType.gravel] = f32(math.inf(1))
	invalid := graph.VehicleProfile{access_mask: graph.access_car, surface_factors: invalid_factors}
	result := alt.query(&g, 0, 2, invalid) or { panic('valid direct route missing') }
	println('nonfinite surface route: ${result.duration_ms} ms; literal expected 10000 ms')
	assert result.duration_ms == 10000
	assert result.node_path == [u32(0), u32(2)]
	direct := dijkstra_shortest_path(&g, 0, 2, invalid) or { panic('valid direct route missing') }
	assert direct.duration_ms == 10000
}
