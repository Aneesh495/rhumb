module routing

import core
import graph

// At 36 km/h an integer distance of one metre costs exactly 100 ms.
// The two-edge detour costs 6,000,000,000 ms: outside the u32 cost domain.
fn long_cost_fixture(include_direct bool) graph.Graph {
	point := core.Coord{lat: 0.0, lon: 0.0}
	mut b := graph.new_graph_builder()
	for i in 0 .. 3 {
		b.add_node(i64(i + 1), point, 0.0)
	}
	b.add_edge(0, 1, 30000000.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'first', [point, point])
	b.add_edge(1, 2, 30000000.0, 36.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'second', [point, point])
	if include_direct {
		b.add_edge(0, 2, 40000000.0, 36.0, graph.HighwayClass.primary, graph.access_car,
			graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'direct', [point, point])
	}
	return b.build()
}

fn assert_long_direct(res RouteResult) {
	assert res.found
	assert res.duration_ms == u32(4000000000)
	assert res.node_path == [u32(0), u32(2)]
	assert res.edge_path.len == 1
}

fn test_dijkstra_does_not_wrap_path_cost() {
	g := long_cost_fixture(true)
	car := graph.car_profile()
	assert_long_direct(dijkstra_shortest_path(&g, 0, 2, car) or { panic('direct route missing') })
	h := long_cost_fixture(false)
	if res := dijkstra_shortest_path(&h, 0, 2, car) {
		assert !res.found
	}
}

fn test_bidirectional_dijkstra_does_not_wrap_path_cost() {
	g := long_cost_fixture(true)
	car := graph.car_profile()
	assert_long_direct(bidirectional_dijkstra(&g, 0, 2, car) or { panic('direct route missing') })
	h := long_cost_fixture(false)
	if res := bidirectional_dijkstra(&h, 0, 2, car) {
		assert !res.found
	}
}

fn test_astar_does_not_wrap_path_cost() {
	g := long_cost_fixture(true)
	car := graph.car_profile()
	assert_long_direct(astar_shortest_path(&g, 0, 2, car) or { panic('direct route missing') })
	h := long_cost_fixture(false)
	if res := astar_shortest_path(&h, 0, 2, car) {
		assert !res.found
	}
}

fn test_bidirectional_astar_does_not_wrap_path_cost() {
	g := long_cost_fixture(true)
	car := graph.car_profile()
	assert_long_direct(bidirectional_astar(&g, 0, 2, car) or { panic('direct route missing') })
	h := long_cost_fixture(false)
	if res := bidirectional_astar(&h, 0, 2, car) {
		assert !res.found
	}
}

fn test_alt_does_not_wrap_path_cost() {
	g := long_cost_fixture(true)
	car := graph.car_profile()
	alt := preprocess_alt(&g, 3, car)
	assert_long_direct(alt.query(&g, 0, 2, car) or { panic('direct route missing') })
	h := long_cost_fixture(false)
	other := preprocess_alt(&h, 3, car)
	if res := other.query(&h, 0, 2, car) {
		assert !res.found
	}
}

fn test_ch_does_not_wrap_path_cost() {
	g := long_cost_fixture(true)
	car := graph.car_profile()
	ch := ch_preprocess(&g, car)
	assert_long_direct(ch_query(&ch, 0, 2, &g) or { panic('direct route missing') })
	h := long_cost_fixture(false)
	other := ch_preprocess(&h, car)
	if res := ch_query(&other, 0, 2, &h) {
		assert !res.found
	}
}

fn test_isochrones_exclude_unrepresentable_and_unreachable_nodes() {
	g := long_cost_fixture(false)
	car := graph.car_profile()
	result := compute_isochrones(&g, 0, [u32(4000000000), graph.infinity_weight], car)
	for bucket in result.buckets {
		assert bucket.reachable_nodes == [u32(0), u32(1)]
	}
}
