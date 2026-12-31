module formats

import core
import matcher
import math

fn test_gpx_export_and_parse_roundtrip() {
	original := [
		matcher.GPSPoint{
			coord: core.Coord{
				lat: 37.774900, lon: -122.419400
			}
			timestamp_sec: 1000.0
			speed_mps: 15.0
			heading_deg: 90.0
		},
		matcher.GPSPoint{
			coord: core.Coord{
				lat: 37.783300, lon: -122.416700
			}
			timestamp_sec: 1010.0
			speed_mps: 15.0
			heading_deg: 90.0
		},
	]

	xml := export_gpx_track(original, 'San Francisco Commute')
	assert xml.contains('<?xml')
	assert xml.contains('San Francisco Commute')
	assert xml.contains('trkpt')

	parsed := parse_gpx_track(xml) or { panic('gpx parsing failed') }
	assert parsed.len == 2
	assert parsed[0].timestamp_sec == 1000.0
	assert parsed[1].timestamp_sec == 1010.0
	assert parsed[0].speed_mps == 15.0

	assert math.abs(parsed[0].coord.lat - 37.774900) < 1e-5
	assert math.abs(parsed[0].coord.lon - -122.419400) < 1e-5
	assert math.abs(parsed[1].coord.lat - 37.783300) < 1e-5
	assert math.abs(parsed[1].coord.lon - -122.416700) < 1e-5
}

fn test_gpx_multiline_timestamps_are_absolute() {
	raw := '<gpx><trk><trkseg><trkpt lat="37.785" lon="-122.414">\n<time>1970-01-01T00:16:40.250Z</time>\n</trkpt><trkpt\n lat="37.785" lon="-122.413"><time>1970-01-01T01:19:00+01:00</time></trkpt></trkseg></trk></gpx>'
	points := parse_gpx_track(raw) or { panic('valid GPX was rejected') }
	assert points.len == 2
	assert math.abs(points[0].timestamp_sec - 1000.25) < 1e-6
	assert math.abs(points[1].timestamp_sec - 1140.0) < 1e-6
}

fn test_gpx_rejects_invalid_coordinate_and_time() {
	assert parse_gpx_track('<gpx><trk><trkseg><trkpt lat="bad" lon="10"/></trkseg></trk></gpx>') == none
	assert parse_gpx_track('<gpx><trk><trkseg><trkpt lat="91" lon="10"/></trkseg></trk></gpx>') == none
	assert parse_gpx_track('<gpx><trk><trkseg><trkpt lat="1" lon="10"><time>not a date</time></trkpt></trkseg></trk></gpx>') == none
	assert parse_gpx_track('<gpx><trk><trkseg><trkpt lat="1" lon="10"></trkseg></trk></gpx>') == none
}

fn test_gpx_section_boundaries_and_timestamp_presence() {
	raw := '<gpx><trk><trkseg><trkpt lat="1" lon="2"><time>1970-01-01T00:00:00Z</time></trkpt><trkpt lat="1" lon="3"/></trkseg><trkseg><trkpt lat="1" lon="4"/></trkseg></trk><trk><trkseg><trkpt lat="1" lon="5"/></trkseg></trk></gpx>'
	points := parse_gpx_track(raw) or { panic('valid trace rejected') }
	assert points.len == 4
	assert points[0].segment_start
	assert !points[1].segment_start
	assert points[2].segment_start
	assert points[3].segment_start
	assert points[0].timestamp_sec == 0.0 && points[0].has_timestamp
	assert !points[1].has_timestamp
	roundtrip := parse_gpx_track(export_gpx_track(points, 'Ramp & Test <private>')) or { panic('roundtrip failed') }
	assert roundtrip.len == 4
	for i, pt in points {
		assert roundtrip[i].segment_start == pt.segment_start
		assert roundtrip[i].has_timestamp == pt.has_timestamp
		assert roundtrip[i].timestamp_sec == pt.timestamp_sec
	}
	assert parse_gpx_track('<!DOCTYPE gpx SYSTEM "https://example.invalid/dtd"><gpx/>') == none
	assert parse_gpx_track('<gpx/><gpx/>') == none
}
