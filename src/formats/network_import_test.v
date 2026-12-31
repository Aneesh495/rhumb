module formats

import core
import graph
import os
import routing
import tiles

fn test_geojson_connections_and_directions_survive_serialization() {
	raw := '{"type":"FeatureCollection","features":[
		{"type":"Feature","geometry":{"type":"LineString","coordinates":[[1.0,1.0],[1.001,1.0]]},"properties":{"name":"first","oneway":"yes"}},
		{"type":"Feature","geometry":{"type":"LineString","coordinates":[[1.001,1.0],[1.002,1.0]]},"properties":{"name":"second","oneway":"yes"}},
		{"type":"Feature","geometry":{"type":"LineString","coordinates":[[1.002,1.0],[1.003,1.0]]},"properties":{"name":"reverse","oneway":"-1"}},
		{"type":"Feature","geometry":{"type":"LineString","coordinates":[[1.003,1.0],[1.004,1.0]]},"properties":{"name":"two-way","oneway":"no"}}
	]}'
	mut b := graph.new_graph_builder()
	count := load_geojson_to_graph(raw, mut b) or { panic('import failed') }
	g := b.build()
	assert g.node_count() == 5
	assert count == 5
	assert g.edge_count() == 5
	assert g.out_edges(1).len == 1
	car := graph.car_profile()
	path := routing.dijkstra_shortest_path(&g, 0, 2, car) or { panic('shared endpoint disconnected') }
	assert path.node_path == [u32(0), 1, 2]
	assert path.edge_path.len == 2
	if _ := routing.dijkstra_shortest_path(&g, 2, 0, car) {
		assert false, 'one-way path traversed backwards'
	}
	if _ := routing.dijkstra_shortest_path(&g, 2, 3, car) {
		assert false, 'reverse-only path traversed forwards'
	}
	rev := routing.dijkstra_shortest_path(&g, 4, 2, car) or { panic('reverse path missing') }
	assert rev.node_path == [u32(4), 3, 2]
	file := os.join_path(os.temp_dir(), 'rhumb-import-${os.getpid()}.rhumb')
	defer {
		os.rm(file) or {}
	}
	save_graph_binary(&g, file) or { panic('save failed') }
	loaded := load_graph_binary(file) or { panic('load failed') }
	again := routing.dijkstra_shortest_path(&loaded, 0, 2, car) or {
		panic('imported route lost on serialization')
	}
	assert again.node_path == path.node_path
	assert again.edge_path == path.edge_path
	assert again.duration_ms == path.duration_ms
	assert again.geometry == path.geometry
	tx, ty := tiles.coord_to_tile(core.Coord{lat: 1.0, lon: 1.002}, 12)
	assert tiles.generate_road_tile(&g, 12, tx, ty) == tiles.generate_road_tile(&loaded, 12, tx, ty)
}
