module routing

import core

// append_route_geometry retains each distinct vertex and removes only exact
// consecutive duplicates, including the shared endpoint of adjacent edges.
fn append_route_geometry(mut dest []core.Coord, points []core.Coord) {
	for pt in points {
		if dest.len == 0 || dest[dest.len - 1].lat != pt.lat || dest[dest.len - 1].lon != pt.lon {
			dest << pt
		}
	}
}
