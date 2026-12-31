module routing

import core
import graph

fn geometry_fixture() (graph.Graph, []core.Coord) {
	expected := [
		core.Coord{lat: 0.0, lon: 0.0},
		core.Coord{lat: 0.0, lon: 0.0025},
		core.Coord{lat: 0.0, lon: 0.005},
		core.Coord{lat: 0.0025, lon: 0.005},
		core.Coord{lat: 0.005, lon: 0.005},
	]
	mut b := graph.new_graph_builder()
	b.add_node(1, expected[0], 0.0)
	b.add_node(2, expected[2], 0.0)
	b.add_node(3, expected[4], 0.0)
	first := [expected[0], expected[1], expected[1], expected[2]]
	second := [expected[2], expected[3], expected[4]]
	b.add_edge(0, 1, 1000.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'east', first)
	b.add_edge(1, 0, 1000.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'west', first.reverse())
	b.add_edge(1, 2, 1000.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'north', second)
	b.add_edge(2, 1, 1000.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'south', second.reverse())
	return b.build(), expected
}

fn assert_route_geometry(res RouteResult, expected []core.Coord) {
	assert res.found
	assert res.edge_path.len == 2
	assert res.node_path.len == 3
	assert res.distance_m == 2000.0
	assert res.geometry.len == expected.len
	for i, pt in expected {
		assert res.geometry[i].lat == pt.lat
		assert res.geometry[i].lon == pt.lon
	}
}

fn test_dijkstra_preserves_axis_aligned_geometry() {
	g, expected := geometry_fixture()
	car := graph.car_profile()
	forward := dijkstra_shortest_path(&g, 0, 2, car) or { panic('forward route not found') }
	reverse := dijkstra_shortest_path(&g, 2, 0, car) or { panic('reverse route not found') }
	assert_route_geometry(forward, expected)
	assert_route_geometry(reverse, expected.reverse())
}

fn test_bidirectional_dijkstra_preserves_axis_aligned_geometry() {
	g, expected := geometry_fixture()
	car := graph.car_profile()
	forward := bidirectional_dijkstra(&g, 0, 2, car) or { panic('forward route not found') }
	reverse := bidirectional_dijkstra(&g, 2, 0, car) or { panic('reverse route not found') }
	assert_route_geometry(forward, expected)
	assert_route_geometry(reverse, expected.reverse())
}

fn test_astar_preserves_axis_aligned_geometry() {
	g, expected := geometry_fixture()
	car := graph.car_profile()
	forward := astar_shortest_path(&g, 0, 2, car) or { panic('forward route not found') }
	reverse := astar_shortest_path(&g, 2, 0, car) or { panic('reverse route not found') }
	assert_route_geometry(forward, expected)
	assert_route_geometry(reverse, expected.reverse())
}

fn test_bidirectional_astar_preserves_axis_aligned_geometry() {
	g, expected := geometry_fixture()
	car := graph.car_profile()
	forward := bidirectional_astar(&g, 0, 2, car) or { panic('forward route not found') }
	reverse := bidirectional_astar(&g, 2, 0, car) or { panic('reverse route not found') }
	assert_route_geometry(forward, expected)
	assert_route_geometry(reverse, expected.reverse())
}

fn test_alt_preserves_axis_aligned_geometry() {
	g, expected := geometry_fixture()
	car := graph.car_profile()
	alt := preprocess_alt(&g, 3, car)
	forward := alt.query(&g, 0, 2, car) or { panic('forward route not found') }
	reverse := alt.query(&g, 2, 0, car) or { panic('reverse route not found') }
	assert_route_geometry(forward, expected)
	assert_route_geometry(reverse, expected.reverse())
}

fn test_contraction_hierarchy_preserves_axis_aligned_geometry() {
	g, expected := geometry_fixture()
	car := graph.car_profile()
	ch := ch_preprocess(&g, car)
	forward := ch_query(&ch, 0, 2, &g) or { panic('forward route not found') }
	reverse := ch_query(&ch, 2, 0, &g) or { panic('reverse route not found') }
	assert_route_geometry(forward, expected)
	assert_route_geometry(reverse, expected.reverse())
}

