module formats

import core
import matcher
import strings
import encoding.xml
import time
import math
import strconv

// export_gpx_track serializes GPS points into a GPX 1.1 track document.
// A timestamp omitted by the caller stays omitted.
pub fn export_gpx_track(points []matcher.GPSPoint, track_name string) string {
	mut sb := strings.new_builder(points.len * 128)
	sb.writeln('<?xml version="1.0" encoding="UTF-8"?>')
	sb.writeln('<gpx version="1.1" creator="rhumb-engine" xmlns="http://www.topografix.com/GPX/1/1">')
	sb.writeln('  <trk>')
	sb.writeln('    <name>${xml.escape_text(track_name)}</name>')
	sb.writeln('    <trkseg>')

	for i, pt in points {
		if i > 0 && pt.segment_start {
			sb.writeln('    </trkseg>')
			sb.writeln('    <trkseg>')
		}
		sb.write_string('      <trkpt lat="${pt.coord.lat:.6f}" lon="${pt.coord.lon:.6f}">')
		if (pt.has_timestamp || pt.timestamp_sec > 0.0) && pt.timestamp_sec >= -62135596800.0
			&& pt.timestamp_sec < 253402300800.0 {
			whole := math.floor(pt.timestamp_sec)
			ns := int(math.round((pt.timestamp_sec - whole) * 1e9))
			stamp := time.unix_nanosecond(i64(whole) + i64(ns / 1000000000), ns % 1000000000).format_rfc3339_nano()
			sb.write_string('<time>${stamp}</time>')
		}
		if pt.speed_mps > 0.0 {
			sb.write_string('<speed>${pt.speed_mps:.2f}</speed>')
		}
		sb.writeln('</trkpt>')
	}

	sb.writeln('    </trkseg>')
	sb.writeln('  </trk>')
	sb.writeln('</gpx>')
	return sb.str()
}

// Direct child traversal avoids treating extension elements as observations.
fn gpx_children(node xml.XMLNode, name string) []xml.XMLNode {
	mut result := []xml.XMLNode{}
	for child in node.children {
		if child is xml.XMLNode {
			if child.name == name {
				result << child
			}
		}
	}
	return result
}

fn gpx_text(node xml.XMLNode) ?string {
	mut value := ''
	for child in node.children {
		match child {
			string { value += child }
			xml.XMLCData { value += child.text }
			xml.XMLComment {}
			else { return none }
		}
	}
	return value.trim_space()
}

// parse_gpx_track accepts standard unprefixed GPX track elements, including
// multiline and self-closing points, and records explicit track boundaries.
// Reject DTDs and malformed coordinates or supplied telemetry. No resources
// outside the supplied document are consulted.
pub fn parse_gpx_track(raw_xml string) ?[]matcher.GPSPoint {
	if raw_xml.contains('<!DOCTYPE') {
		return none
	}
	doc, consumed := xml.XMLDocument.from_string_with_consumed(raw_xml, strict_markup: true) or { return none }
	if raw_xml[consumed..].trim_space() != '' || doc.root.name != 'gpx' {
		return none
	}
	mut points := []matcher.GPSPoint{}
	for track in gpx_children(doc.root, 'trk') {
		for segment in gpx_children(track, 'trkseg') {
			for i, node in gpx_children(segment, 'trkpt') {
				lat_text := node.attributes['lat'] or { return none }
				lon_text := node.attributes['lon'] or { return none }
				lat := strconv.atof64(lat_text.trim_space()) or { return none }
				lon := strconv.atof64(lon_text.trim_space()) or { return none }
				coord := core.Coord{lat: lat, lon: lon}
				if !coord.is_valid() {
					return none
				}
				mut timestamp := 0.0
				mut has_timestamp := false
				times := gpx_children(node, 'time')
				if times.len > 1 {
					return none
				}
				if times.len == 1 {
					value := gpx_text(times[0]) or { return none }
					stamp := time.parse_rfc3339(value) or { return none }
					timestamp = f64(stamp.unix()) + f64(stamp.nanosecond) / 1e9
					has_timestamp = true
				}
				mut speed := f32(0.0)
				speeds := gpx_children(node, 'speed')
				if speeds.len > 1 {
					return none
				}
				if speeds.len == 1 {
					value := gpx_text(speeds[0]) or { return none }
					parsed := strconv.atof64(value) or { return none }
					if !(parsed >= 0.0 && parsed <= f64(math.max_f32)) {
						return none
					}
					speed = f32(parsed)
				}
				points << matcher.GPSPoint{
					coord: coord
					timestamp_sec: timestamp
					has_timestamp: has_timestamp
					segment_start: i == 0
					speed_mps: speed
				}
			}
		}
	}
	return points
}
