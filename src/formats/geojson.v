module formats

import core
import graph
import matcher
import json2
import math
import os

// GeoJSONFeatureCollection models a GeoJSON document per RFC 7946.
pub struct GeoJSONFeatureCollection {
pub mut:
	doc_type string           @[json: 'type']
	features []GeoJSONFeature @[json: 'features']
}

// GeoJSONFeature represents a single geographic feature with properties.
pub struct GeoJSONFeature {
pub mut:
	feat_type  string            @[json: 'type']
	geometry   GeoJSONGeometry   @[json: 'geometry']
	properties map[string]string @[json: 'properties']
}

// GeoJSONGeometry represents geometry primitives: Point, LineString, Polygon.
pub struct GeoJSONGeometry {
pub mut:
	geom_type   string   @[json: 'type']
	coordinates [][]f64  @[json: 'coordinates'] // [lon, lat] pairs for LineString
}

// route_to_geojson exports a route polyline with navigation metrics to GeoJSON string.
pub fn route_to_geojson(geometry []core.Coord, distance_m f64, duration_ms u32) string {
	// A LineString requires at least two positions. Empty internal paths
	// produce an empty feature collection; a stationary route emits its
	// one endpoint twice without modifying the native route or its cost.
	if geometry.len == 0 {
		return json2.encode(GeoJSONFeatureCollection{
			doc_type: 'FeatureCollection'
			features: []GeoJSONFeature{}
		}, escape_unicode: true, time_as_unix: true)
	}
	mut coords := [][]f64{cap: geometry.len}
	for pt in geometry {
		coords << [pt.lon, pt.lat]
	}

	if geometry.len == 1 {
		coords << [geometry[0].lon, geometry[0].lat]
	}

	mut props := map[string]string{}
	props['geometry_points'] = geometry.len.str()
	props['distance_m'] = '${distance_m:.1f}'
	props['duration_s'] = '${f64(duration_ms) / 1000.0:.1f}'
	props['duration_ms'] = '${duration_ms}'

	feature := GeoJSONFeature{
		feat_type: 'Feature'
		geometry: GeoJSONGeometry{
			geom_type: 'LineString'
			coordinates: coords
		}
		properties: props
	}

	fc := GeoJSONFeatureCollection{
		doc_type: 'FeatureCollection'
		features: [feature]
	}

	return json2.encode(fc, escape_unicode: true, time_as_unix: true)
}


// MatchGeoJSONSummary reports selected observations separately from excluded
// fixes; network length excludes gaps rather than connecting them by chords.
pub struct MatchGeoJSONSummary {
pub:
	input_samples int
	matched_samples int
	unmatched_indices []int
	segment_count int
	network_distance_m f64
	average_confidence f64
}

pub struct MatchGeoJSONCollection {
pub:
	doc_type string @[json: 'type']
	features []GeoJSONFeature
	summary MatchGeoJSONSummary
}

// match_to_geojson exports one projected-sample LineString per decoded
// segment. The measured network transition length is not the length of
// these projected chords; no elapsed duration is inferred from distance.
pub fn match_to_geojson(result matcher.MatchResult) string {
	mut unmatched := []int{}
	for i, pt in result.matched_points {
		if pt.edge_id == graph.infinity_weight {
			unmatched << i
		}
	}
	mut features := []GeoJSONFeature{cap: result.segments.len}
	for i, segment in result.segments {
		if segment.start_index < 0 || segment.end_index > result.matched_points.len
			|| segment.start_index >= segment.end_index {
			continue
		}
		mut coords := [][]f64{cap: segment.end_index - segment.start_index}
		for pt in result.matched_points[segment.start_index..segment.end_index] {
			coords << [pt.matched_coord.lon, pt.matched_coord.lat]
		}
		count := coords.len
		if count == 1 {
			coords << coords[0].clone()
		}
		features << GeoJSONFeature{
			feat_type: 'Feature'
			geometry: GeoJSONGeometry{geom_type: 'LineString', coordinates: coords}
			properties: {
				'segment_index': i.str()
				'sample_start': segment.start_index.str()
				'sample_end_exclusive': segment.end_index.str()
				'geometry_points': count.str()
				'distance_m': '${segment.network_distance_m:.1f}'
				'distance_kind': 'selected_network_transitions'
				'geometry_kind': 'projected_samples'
			}
		}
	}
	return json2.encode(MatchGeoJSONCollection{
		doc_type: 'FeatureCollection'
		features: features
		summary: MatchGeoJSONSummary{
			input_samples: result.matched_points.len
			matched_samples: result.matched_points.len - unmatched.len
			unmatched_indices: unmatched
			segment_count: features.len
			network_distance_m: result.network_distance_m
			average_confidence: result.average_confidence
		}
	}, escape_unicode: true, time_as_unix: true)
}

// parse_geojson_linestrings extracts line string features from raw GeoJSON text.
pub fn parse_geojson_linestrings(raw_json string) ?[]GeoJSONFeature {
	fc := json2.decode[GeoJSONFeatureCollection](raw_json) or { return none }
	mut result := []GeoJSONFeature{}
	for feat in fc.features {
		if feat.geometry.geom_type == 'LineString' {
			result << feat
		}
	}
	return result
}

// Exact endpoint identity; normalize signed zero but do not snap nearby
// coordinates or create intersections at arbitrary line crossings.
fn coordinate_key(c core.Coord) string {
	lat := if c.lat == 0.0 { u64(0) } else { math.f64_bits(c.lat) }
	lon := if c.lon == 0.0 { u64(0) } else { math.f64_bits(c.lon) }
	return '${lat}:${lon}'
}

fn intern_network_node(mut builder graph.GraphBuilder, mut nodes map[string]u32, c core.Coord) u32 {
	key := coordinate_key(c)
	if key in nodes {
		return nodes[key]
	}
	mut next_id := i64(builder.nodes.len) + 1000000
	for {
		if next_id !in builder.node_map {
			break
		}
		next_id++
	}
	id := builder.add_node(next_id, c, 0.0)
	nodes[key] = id
	return id
}

// load_geojson_to_graph populates a GraphBuilder from GeoJSON LineString road network data.
pub fn load_geojson_to_graph(raw_json string, mut builder graph.GraphBuilder) ?int {
	features := parse_geojson_linestrings(raw_json) or { return none }
	mut edges_added := 0
	mut nodes := map[string]u32{}
	for node in builder.nodes {
		nodes[coordinate_key(node.coord)] = node.node_id
	}

	for feat in features {
		coords_raw := feat.geometry.coordinates
		if coords_raw.len < 2 {
			continue
		}

		mut coords := []core.Coord{cap: coords_raw.len}
		mut valid := true
		for c in coords_raw {
			if c.len < 2 {
				valid = false
				break
			}
			pt := core.Coord{lon: c[0], lat: c[1]}
			if !pt.is_valid() {
				valid = false
				break
			}
			coords << pt
		}

		if !valid || coords.len < 2 {
			continue
		}

		// Calculate total length
		mut total_len := 0.0
		for i in 0 .. (coords.len - 1) {
			total_len += core.haversine_distance_m(coords[i], coords[i + 1])
		}

		road_name := feat.properties['name'] or { 'Unnamed Road' }
		speed := if 'speed_kph' in feat.properties {
			feat.properties['speed_kph'].f32()
		} else {
			50.0
		}

		direction := feat.properties['oneway'] or { 'no' }
		oneway := direction.to_lower().trim_space()
		forward_only := oneway == 'yes' || oneway == 'true' || oneway == '1'
		reverse_only := oneway == '-1' || oneway == 'reverse'
		if !forward_only && !reverse_only && oneway !in ['no', 'false', '0', ''] {
			continue // Unsupported direction metadata is not a bidirectional road.
		}
		u := intern_network_node(mut builder, mut nodes, coords[0])
		v := intern_network_node(mut builder, mut nodes, coords[coords.len - 1])
		if !reverse_only {
			builder.add_edge(u, v, total_len, speed, graph.HighwayClass.primary,
				graph.access_car | graph.access_bike, if forward_only { graph.OnewayFlag.forward_only } else { graph.OnewayFlag.bidirectional },
				graph.SurfaceType.asphalt, road_name, coords)
			edges_added++
		}
		if !forward_only {
			reversed := coords.reverse()
			builder.add_edge(v, u, total_len, speed, graph.HighwayClass.primary,
				graph.access_car | graph.access_bike, if reverse_only { graph.OnewayFlag.forward_only } else { graph.OnewayFlag.bidirectional },
				graph.SurfaceType.asphalt, road_name, reversed)
			edges_added++
		}
	}

	return edges_added
}

// load_geojson_network reads and parses a GeoJSON file directly into a Graph.
pub fn load_geojson_network(path string) ?graph.Graph {
	content := os.read_file(path) or { return none }
	mut builder := graph.new_graph_builder()
	load_geojson_to_graph(content, mut builder) or { return none }
	return builder.build()
}
