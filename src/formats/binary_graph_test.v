module formats

import core
import graph
import os

fn test_binary_graph_roundtrip() {
	mut builder := graph.new_graph_builder()
	n0 := builder.add_node(101, core.Coord{
		lat: 37.7749, lon: -122.4200
	}, 12.5)
	n1 := builder.add_node(102, core.Coord{
		lat: 37.7800, lon: -122.4150
	}, 14.0)
	n2 := builder.add_node(103, core.Coord{
		lat: 37.7850, lon: -122.4100
	}, 16.0)

	builder.add_edge(n0, n1, 550.0, 45.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'Geary Blvd', []core.Coord{})
	builder.add_edge(n1, n2, 600.0, 40.0, graph.HighwayClass.secondary, graph.access_car | graph.access_bike,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'Van Ness Ave', []core.Coord{})

	g := builder.build()

	tmp_path := '/tmp/test_roundtrip.rhumb'
	save_graph_binary(&g, tmp_path) or { panic('failed to save binary graph') }

	loaded := load_graph_binary(tmp_path) or { panic('failed to load binary graph') }
	os.rm(tmp_path) or {}

	assert loaded.node_count() == 3
	assert loaded.edge_count() == 2

	assert loaded.nodes[0].osm_id == 101
	assert loaded.edges[0].name == 'Geary Blvd'
	assert loaded.edges[1].name == 'Van Ness Ave'
	assert loaded.edges[0].length_m == 550.0
	assert loaded.edges[1].length_m == 600.0
}

fn write_graph_fixture(path string, bytes []u8) {
	mut f := os.create(path) or { panic('cannot create graph fixture') }
	f.write(bytes) or { panic('cannot write graph fixture') }
	f.close()
}

fn binary_fixture_rejected(path string, bytes []u8) bool {
	write_graph_fixture(path, bytes)
	if _ := load_graph_binary(path) {
		return false
	}
	return true
}

fn test_binary_graph_rejects_invalid_topology_and_trailing_bytes() {
	mut builder := graph.new_graph_builder()
	a := builder.add_node(1, core.Coord{lat: 1.0, lon: 1.0}, 0.0)
	b := builder.add_node(2, core.Coord{lat: 1.0, lon: 1.001}, 0.0)
	builder.add_edge(a, b, 100.0, 30.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'x', []core.Coord{})
	g := builder.build()
	path := os.join_path(os.temp_dir(), 'rhumb-corruption-${os.getpid()}.rhumb')
	defer {
		os.rm(path) or {}
	}
	save_graph_binary(&g, path) or { panic('cannot save fixture') }
	raw := os.read_bytes(path) or { panic('cannot read fixture') }
	header := binary_magic.len + 8
	edge := header + 2 * 32
	csr := edge + 34 + 1 + 2 * 16
	assert raw.len == csr + 28
	offsets := [header, edge, edge + 4, edge + 8, edge + 24,
		csr, csr + 4, csr + 12, csr + 16, csr + 24]
	values := [u8(1), 1, 2, 2, 255, 1, 0, 1, 1, 1]
	labels := ['node id', 'edge id', 'edge source', 'edge target', 'road enum',
		'forward offset start', 'forward wrong owner', 'reverse offset start', 'reverse wrong owner', 'reverse permutation']
	mut accepted := []string{}
	for i, offset in offsets {
		mut bad := raw.clone()
		bad[offset] = values[i]
		if !binary_fixture_rejected(path, bad) {
			accepted << labels[i]
		}
	}
	mut detached_geometry := raw.clone()
	detached_geometry[edge + 35] ^= u8(1)
	if !binary_fixture_rejected(path, detached_geometry) {
		accepted << 'detached geometry endpoint'
	}
	mut trailing := raw.clone()
	trailing << u8(0)
	if !binary_fixture_rejected(path, trailing) {
		accepted << 'trailing byte'
	}
	if !binary_fixture_rejected(path, raw[..raw.len - 1]) {
		accepted << 'truncated table'
	}
	// Only run these allocation-limit cases on the bounded reader.
	mut huge_nodes := raw.clone()
	huge_nodes[binary_magic.len + 3] = 0x7f
	assert binary_fixture_rejected(path, huge_nodes)
	mut huge_geometry := raw.clone()
	huge_geometry[edge + 34] = 0x7f
	assert binary_fixture_rejected(path, huge_geometry)
	println('accepted invalid binary fixtures: ${accepted}')
	assert accepted.len == 0, 'invalid binary graph accepted'
	write_graph_fixture(path, raw)
	loaded := load_graph_binary(path) or { panic('valid fixture rejected') }
	assert loaded.node_count() == 2
	assert loaded.edge_count() == 1
	assert loaded.out_edges(0) == [u32(0)]
	assert loaded.in_edges(1) == [u32(0)]
}
