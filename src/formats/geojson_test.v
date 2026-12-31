module formats

import core
import graph
import json2

fn test_geojson_route_serialization() {
	geom := [
		core.Coord{
			lat: 37.7749, lon: -122.4194
		},
		core.Coord{
			lat: 37.7833, lon: -122.4167
		},
	]

	raw_json := route_to_geojson(geom, 1200.5, 95000)
	assert raw_json.contains('FeatureCollection')
	assert raw_json.contains('LineString')
	assert raw_json.contains('-122.4194')
	assert raw_json.contains('37.7749')
	assert raw_json.contains('1200.5')
}

fn test_geojson_to_graph_loader() {
	sample_geojson := '{
		"type": "FeatureCollection",
		"features": [
			{
				"type": "Feature",
				"geometry": {
					"type": "LineString",
					"coordinates": [
						[-122.4200, 37.7749],
						[-122.4150, 37.7749],
						[-122.4100, 37.7749]
					]
				},
				"properties": {
					"name": "Market St",
					"speed_kph": "45"
				}
			}
		]
	}'

	mut builder := graph.new_graph_builder()
	count := load_geojson_to_graph(sample_geojson, mut builder) or { panic('failed to load') }

	assert count == 2
	g := builder.build()
	assert g.edge_count() == 2
	assert g.edges[0].name == 'Market St'
	assert g.edges[0].geometry.len == 3
	assert g.edges[1].source == g.edges[0].target
	assert g.edges[1].target == g.edges[0].source
	assert g.edges[1].geometry == g.edges[0].geometry.reverse()
}

fn test_geojson_stationary_route_and_empty_geometry() {
	pt := core.Coord{lat: 37.785, lon: -122.415}
	payload := route_to_geojson([pt], 0.0, 0)
	fc := json2.decode[GeoJSONFeatureCollection](payload) or { panic('invalid GeoJSON') }
	assert fc.features.len == 1
	assert fc.features[0].geometry.geom_type == 'LineString'
	assert fc.features[0].geometry.coordinates == [[pt.lon, pt.lat], [pt.lon, pt.lat]]
	assert fc.features[0].properties['geometry_points'] == '1'
	assert fc.features[0].properties['duration_ms'] == '0'
	empty := json2.decode[GeoJSONFeatureCollection](route_to_geojson([]core.Coord{}, 0.0, 0)) or {
		panic('invalid empty GeoJSON')
	}
	assert empty.features.len == 0
}
