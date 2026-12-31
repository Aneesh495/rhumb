module formats

import core
import graph
import math
import os

pub const binary_magic = 'RHUMB\x01\x00'

// The local loader has explicit memory and byte budgets. Format v1 uses
// native scalar layout; the pinned Linux build is little endian.
const binary_max_bytes = u64(128 * 1024 * 1024)
const binary_max_nodes = u32(1_000_000)
const binary_max_edges = u32(1_000_000)
const binary_max_points = u64(4_000_000)

// save_graph_binary serializes the graph into compact native binary format (.rhumb).
pub fn save_graph_binary(g &graph.Graph, file_path string) ! {
	mut f := os.create(file_path)!
	defer {
		f.close()
	}

	// 1. Magic Header
	f.write(binary_magic.bytes())!

	// 2. Counts
	num_nodes := u32(g.nodes.len)
	num_edges := u32(g.edges.len)
	f.write_raw(num_nodes)!
	f.write_raw(num_edges)!

	// 3. Nodes
	for node in g.nodes {
		f.write_raw(node.node_id)!
		f.write_raw(node.coord.lat)!
		f.write_raw(node.coord.lon)!
		f.write_raw(node.elevation_m)!
		f.write_raw(node.osm_id)!
	}

	// 4. Edges
	for edge in g.edges {
		f.write_raw(edge.edge_id)!
		f.write_raw(edge.source)!
		f.write_raw(edge.target)!
		f.write_raw(edge.length_m)!
		f.write_raw(edge.speed_kph)!
		f.write_raw(u8(edge.highway))!
		f.write_raw(edge.access)!
		f.write_raw(u8(edge.oneway))!
		f.write_raw(u8(edge.surface))!

		// Write name string
		name_bytes := edge.name.bytes()
		name_len := u16(name_bytes.len)
		f.write_raw(name_len)!
		if name_len > 0 {
			f.write(name_bytes)!
		}

		// Write geometry coordinates
		geom_len := u32(edge.geometry.len)
		f.write_raw(geom_len)!
		for pt in edge.geometry {
			f.write_raw(pt.lat)!
			f.write_raw(pt.lon)!
		}
	}

	// 5. CSR Index Tables
	for offset in g.first_out {
		f.write_raw(offset)!
	}
	for offset in g.first_in {
		f.write_raw(offset)!
	}
	for e_id in g.in_edges_list {
		f.write_raw(e_id)!
	}
}

// load_graph_binary reads a native binary graph (.rhumb) from disk.
pub fn load_graph_binary(file_path string) !graph.Graph {
	mut f := os.open(file_path)!
	defer {
		f.close()
	}

	// Bound the complete quiescent file before allocating from its counts.
	file_size := u64(os.file_size(file_path))
	header_bytes := u64(binary_magic.len + 8)
	if file_size < header_bytes + 8 || file_size > binary_max_bytes {
		return error('binary graph file size outside loader budget')
	}

	// 1. Verify Magic Header
	mut magic_buf := []u8{len: binary_magic.len}
	magic_read := f.read(mut magic_buf)!
	if magic_read != magic_buf.len || magic_buf.bytestr() != binary_magic {
		return error('invalid binary graph magic header')
	}

	// 2. Counts
	num_nodes := f.read_raw[u32]()!
	num_edges := f.read_raw[u32]()!
	if num_nodes > binary_max_nodes || num_edges > binary_max_edges {
		return error('binary graph count exceeds loader budget')
	}
	// Fixed widths: 32 bytes/node, 34 bytes/edge excluding name and
	// coordinates, at least two 16-byte positions, and exact CSR tables.
	node_bytes := u64(num_nodes) * 32
	table_bytes := (u64(num_nodes) + 1) * 8 + u64(num_edges) * 4
	minimum := header_bytes + node_bytes + table_bytes + u64(num_edges) * 66
	if minimum > file_size {
		return error('binary graph counts exceed available records')
	}
	mut edge_bytes := file_size - header_bytes - node_bytes - table_bytes
	mut total_points := u64(0)

	// 3. Nodes
	mut nodes := []graph.NodeAttribute{cap: int(num_nodes)}
	for i in 0 .. num_nodes {
		node_id := f.read_raw[u32]()!
		lat := f.read_raw[f64]()!
		lon := f.read_raw[f64]()!
		ele := f.read_raw[f32]()!
		osm_id := f.read_raw[i64]()!
		coord := core.Coord{lat: lat, lon: lon}
		if node_id != i || !coord.is_valid() || !(f64(ele) >= -math.max_f64 && f64(ele) <= math.max_f64) {
			return error('invalid binary graph vertex')
		}

		nodes << graph.NodeAttribute{
			node_id: node_id
			coord: core.Coord{
				lat: lat
				lon: lon
			}
			elevation_m: ele
			osm_id: osm_id
		}
	}

	// 4. Edges
	mut edges := []graph.EdgeAttribute{cap: int(num_edges)}

	for i in 0 .. num_edges {
		if edge_bytes < 66 {
			return error('truncated binary graph edge')
		}
		edge_bytes -= 34
		edge_id := f.read_raw[u32]()!
		source := f.read_raw[u32]()!
		target := f.read_raw[u32]()!
		length_m := f.read_raw[f64]()!
		speed_kph := f.read_raw[f32]()!
		highway_u8 := f.read_raw[u8]()!
		access := f.read_raw[u8]()!
		oneway_u8 := f.read_raw[u8]()!
		surface_u8 := f.read_raw[u8]()!
		if edge_id != i || source >= num_nodes || target >= num_nodes ||
			!(length_m >= 0.0 && length_m <= math.max_f64) ||
			!(f64(speed_kph) >= 0.0 && f64(speed_kph) <= math.max_f64) ||
			highway_u8 > u8(graph.HighwayClass.unclassified) || oneway_u8 > u8(graph.OnewayFlag.reverse_only) ||
			surface_u8 > u8(graph.SurfaceType.cobblestone) || access > 31 {
			return error('invalid binary graph edge metadata')
		}

		name_len := f.read_raw[u16]()!
		if u64(name_len) > edge_bytes {
			return error('truncated binary graph edge name')
		}
		edge_bytes -= u64(name_len)
		mut name := ''
		if name_len > 0 {
			mut name_bytes := []u8{len: int(name_len)}
			name_read := f.read(mut name_bytes)!
			if name_read != int(name_len) {
				return error('truncated binary graph name')
			}
			name = name_bytes.bytestr()
		}

		geom_len := f.read_raw[u32]()!
		geom_bytes := u64(geom_len) * 16
		if geom_len < 2 || geom_bytes > edge_bytes || u64(geom_len) > binary_max_points - total_points {
			return error('binary graph geometry exceeds remaining bytes or budget')
		}
		edge_bytes -= geom_bytes
		total_points += u64(geom_len)
		mut geom := []core.Coord{cap: int(geom_len)}
		for _ in 0 .. geom_len {
			pt_lat := f.read_raw[f64]()!
			pt_lon := f.read_raw[f64]()!
			pt := core.Coord{lat: pt_lat, lon: pt_lon}
			if !pt.is_valid() {
				return error('invalid binary graph geometry coordinate')
			}
			geom << pt
		}

		if geom[0] != nodes[source].coord || geom[geom.len - 1] != nodes[target].coord {
			return error('binary graph geometry does not meet declared endpoints')
		}
		bbox := core.bbox_from_points(geom)

		edges << graph.EdgeAttribute{
			edge_id: edge_id
			source: source
			target: target
			length_m: length_m
			speed_kph: speed_kph
			highway: unsafe { graph.HighwayClass(highway_u8) }
			access: access
			oneway: unsafe { graph.OnewayFlag(oneway_u8) }
			surface: unsafe { graph.SurfaceType(surface_u8) }
			name: name
			geometry: geom
			bbox: bbox
		}
	}

	if edge_bytes != 0 {
		return error('unexpected binary graph trailing record bytes')
	}
	// 5. CSR Index Tables
	mut first_out := []u32{len: int(num_nodes) + 1}
	for i in 0 .. (int(num_nodes) + 1) {
		first_out[i] = f.read_raw[u32]()!
	}

	mut first_in := []u32{len: int(num_nodes) + 1}
	for i in 0 .. (int(num_nodes) + 1) {
		first_in[i] = f.read_raw[u32]()!
	}

	mut in_edges_list := []u32{len: int(num_edges)}
	for i in 0 .. int(num_edges) {
		in_edges_list[i] = f.read_raw[u32]()!
	}

	// Prove both CSR tables belong to the decoded directed edges. Offset
	// validation precedes indexing, and the reverse table must be a
	// permutation, not merely a collection of in-range edge IDs.
	if first_out[0] != 0 || first_in[0] != 0 || first_out[num_nodes] != num_edges || first_in[num_nodes] != num_edges {
		return error('invalid binary graph CSR endpoints')
	}
	mut seen := []bool{len: int(num_edges)}
	for node in 0 .. num_nodes {
		if first_out[node] > first_out[node + 1] || first_out[node + 1] > num_edges ||
			first_in[node] > first_in[node + 1] || first_in[node + 1] > num_edges {
			return error('invalid binary graph CSR offsets')
		}
		for edge_id in first_out[node] .. first_out[node + 1] {
			if edges[edge_id].source != node {
				return error('binary graph forward CSR owner mismatch')
			}
		}
		for pos in first_in[node] .. first_in[node + 1] {
			edge_id := in_edges_list[pos]
			if edge_id >= num_edges || seen[edge_id] || edges[edge_id].target != node {
				return error('binary graph reverse CSR permutation mismatch')
			}
			seen[edge_id] = true
		}
	}
	// Construct the spatial index only after all records and cross references
	// pass validation.
	mut spatial_index := core.new_rtree()
	for edge in edges {
		spatial_index.insert(edge.bbox, edge.edge_id)
	}
	return graph.Graph{
		nodes: nodes
		edges: edges
		first_out: first_out
		first_in: first_in
		in_edges_list: in_edges_list
		spatial_index: spatial_index
	}
}
