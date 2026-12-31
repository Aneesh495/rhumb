module matcher

import core
import graph
import math
import routing

fn test_hmm_probability_distributions() {
	// Emission: distance 0 should have higher log-probability than distance 20m
	p0 := emission_log_probability(0.0, default_sigma_z)
	p20 := emission_log_probability(20.0, default_sigma_z)
	assert p0 > p20

	// Transition: small discrepancy (0m) should have higher log-prob than large discrepancy (50m)
	t0 := transition_log_probability(100.0, 100.0, default_beta)
	t50 := transition_log_probability(100.0, 150.0, default_beta)
	assert t0 > t50
}

fn test_map_matcher_noisy_trajectory() {
	// Construct a 2-segment straight roadway in San Francisco
	mut builder := graph.new_graph_builder()
	n0 := builder.add_node(1, core.Coord{
		lat: 37.7749, lon: -122.4200
	}, 0.0)
	n1 := builder.add_node(2, core.Coord{
		lat: 37.7749, lon: -122.4150
	}, 0.0)
	n2 := builder.add_node(3, core.Coord{
		lat: 37.7749, lon: -122.4100
	}, 0.0)

	builder.add_edge(n0, n1, 400.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'Market St', []core.Coord{})
	builder.add_edge(n1, n2, 400.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.bidirectional, graph.SurfaceType.asphalt, 'Market St', []core.Coord{})

	g := builder.build()
	car := graph.car_profile()
	_ = routing.max_network_speed_mps

	// Generate synthetic noisy trajectory simulating GPS jitter (+- 10 meters north of road)
	trajectory := [
		GPSPoint{
			coord: core.Coord{
				lat: 37.7750, lon: -122.4190
			} // ~11m north
			timestamp_sec: 1000.0
			speed_mps: 12.0
			heading_deg: 90.0
		},
		GPSPoint{
			coord: core.Coord{
				lat: 37.7748, lon: -122.4160
			} // ~11m south
			timestamp_sec: 1010.0
			speed_mps: 12.0
			heading_deg: 90.0
		},
		GPSPoint{
			coord: core.Coord{
				lat: 37.7751, lon: -122.4130
			} // ~20m north
			timestamp_sec: 1020.0
			speed_mps: 12.0
			heading_deg: 90.0
		},
		GPSPoint{
			coord: core.Coord{
				lat: 37.7749, lon: -122.4105
			} // ~0m error
			timestamp_sec: 1030.0
			speed_mps: 12.0
			heading_deg: 90.0
		},
	]

	map_matcher := new_map_matcher()
	result := map_matcher.match_trajectory(&g, trajectory, car) or { panic('map match failed') }

	assert result.matched_points.len == 4
	assert result.matched_edges.len >= 1
	assert result.average_confidence > 0.5

	// All matched points should be snapped tightly onto latitude 37.7749 of the road
	for pt in result.matched_points {
		assert pt.distance_m < 30.0
		assert math.abs(pt.matched_coord.lat - 37.7749) < 1e-4
	}
}

fn test_explicit_track_boundaries_and_measured_network_segments() {
	mut b := graph.new_graph_builder()
	a := b.add_node(1, core.Coord{lat: 37.0, lon: -122.0}, 0)
	z := b.add_node(2, core.Coord{lat: 37.0, lon: -121.998}, 0)
	b.add_edge(a, z, 200.0, 50.0, graph.HighwayClass.primary, graph.access_car,
		graph.OnewayFlag.forward_only, graph.SurfaceType.asphalt, 'fixture', []core.Coord{})
	g := b.build()
	points := [
		GPSPoint{coord: core.Coord{lat: 37.0, lon: -122.0}, timestamp_sec: 0, has_timestamp: true},
		GPSPoint{coord: core.Coord{lat: 37.0, lon: -121.9995}, timestamp_sec: 10, has_timestamp: true},
		GPSPoint{coord: core.Coord{lat: 37.0, lon: -121.999}, timestamp_sec: 20, has_timestamp: true, segment_start: true},
		GPSPoint{coord: core.Coord{lat: 37.0, lon: -121.9985}, timestamp_sec: 150, has_timestamp: true},
		GPSPoint{coord: core.Coord{lat: 37.0, lon: -121.998}, timestamp_sec: 160, has_timestamp: true},
	]
	res := new_map_matcher().match_trajectory(&g, points, graph.car_profile()) or { panic('match failed') }
	assert res.segment_starts == [0, 2, 3]
	assert res.segments.len == 3
	assert res.segments[0].start_index == 0
	assert res.segments[0].end_index == 2
	assert res.segments[1].start_index == 2
	assert res.segments[1].end_index == 3
	assert res.segments[2].start_index == 3
	assert res.segments[2].end_index == 5
	assert math.abs(res.segments[0].network_distance_m - 50.0) < 0.2
	assert res.segments[1].network_distance_m == 0.0
	assert math.abs(res.segments[2].network_distance_m - 50.0) < 0.2
	assert math.abs(res.network_distance_m - 100.0) < 0.4
	assert res.total_distance_m > res.network_distance_m
}

fn test_epoch_timestamp_is_not_missing() {
	m := new_map_matcher()
	assert m.temporal_gap(GPSPoint{has_timestamp: true, timestamp_sec: 0}, GPSPoint{has_timestamp: true, timestamp_sec: 121})
	assert !m.temporal_gap(GPSPoint{}, GPSPoint{has_timestamp: true, timestamp_sec: 121})
}
