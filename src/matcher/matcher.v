module matcher

import core
import graph
import math
import routing

// MapMatcher coordinates spatial candidate generation and Viterbi sequence decoding on road networks.
pub struct MapMatcher {
pub:
	sigma_z       f64
	beta          f64
	search_radius f64
	max_gap_sec   f64
}

// new_map_matcher initializes a MapMatcher configured with Newson-Krumm default parameters.
pub fn new_map_matcher() MapMatcher {
	return MapMatcher{
		sigma_z: default_sigma_z
		beta: default_beta
		search_radius: 50.0 // 50 meter spatial candidate search window
		max_gap_sec: 120.0 // 2 minute temporal discontinuity threshold
	}
}

// Zero or non-finite timestamps are unspecified telemetry. Only an observed
// positive forward interval beyond the configured bound starts a new segment.
fn (m &MapMatcher) temporal_gap(previous GPSPoint, current GPSPoint) bool {
	return (previous.has_timestamp || previous.timestamp_sec > 0.0)
		&& (current.has_timestamp || current.timestamp_sec > 0.0)
		&& math.abs(previous.timestamp_sec) <= math.max_f64
		&& math.abs(current.timestamp_sec) <= math.max_f64
		&& m.max_gap_sec >= 0.0 && m.max_gap_sec <= math.max_f64
		&& current.timestamp_sec - previous.timestamp_sec > m.max_gap_sec
}

// match_trajectory aligns an ordered sequence of raw GPS fixes to the underlying road network graph.
pub fn (m &MapMatcher) match_trajectory(g &graph.Graph, trajectory []GPSPoint, profile graph.VehicleProfile) ?MatchResult {
	mut distances := TransitionDistanceCache{}
	return m.match_trajectory_with_cache(g, trajectory, profile, mut distances)
}

// The cache belongs to one graph/profile invocation; it is never shared
// across separate public match requests.
fn (m &MapMatcher) match_trajectory_with_cache(g &graph.Graph, trajectory []GPSPoint, profile graph.VehicleProfile, mut distances TransitionDistanceCache) ?MatchResult {
	if trajectory.len == 0 {
		return none
	}

	if trajectory.len == 1 {
		pt := trajectory[0]
		candidates := m.find_candidates(g, pt, profile)
		if candidates.len == 0 {
			return none
		}
		mut best := candidates[0]
		for cand in candidates {
			if cand.distance_m < best.distance_m || (cand.distance_m == best.distance_m
				&& cand.edge_id < best.edge_id) {
				best = cand
			}
		}
		conf := math.clamp(1.0 - best.distance_m / m.search_radius, 0.0, 1.0)
		matched := MatchedPoint{
			original_gps: pt
			matched_coord: best.projected_coord
			edge_id: best.edge_id
			distance_m: best.distance_m
			confidence: conf
		}
		return MatchResult{
			matched_points: [matched]
			matched_edges: [best.edge_id]
			matched_geometry: [best.projected_coord]
			segment_starts: [0]
			segments: [MatchSegment{start_index: 0, end_index: 1}]
			total_distance_m: 0.0
			average_confidence: conf
		}
	}

	// Step 1: Candidate Generation
	mut candidates_by_step := [][]MatchCandidate{cap: trajectory.len}
	for pt in trajectory {
		candidates := m.find_candidates(g, pt, profile)
		if candidates.len == 0 {
			// Fallback: broaden search radius if no candidate within initial window
			broader := m.find_candidates_with_radius(g, pt, m.search_radius * 2.0, profile)
			candidates_by_step << broader
		} else {
			candidates_by_step << candidates
		}
	}

	// Verify at least one candidate step is non-empty
	mut has_candidates := false
	for c in candidates_by_step {
		if c.len > 0 {
			has_candidates = true
			break
		}
	}
	if !has_candidates {
		return none
	}

	// Step 2: Viterbi Trellis Forward DP
	num_steps := trajectory.len
	mut trellis := [][]f64{len: num_steps}
	mut backtrack := [][]int{len: num_steps}
	mut reset := []bool{len: num_steps}
	mut transition_lengths := [][]f64{len: num_steps}

	// Initialize step 0
	reset[0] = candidates_by_step[0].len > 0
	trellis[0] = []f64{len: candidates_by_step[0].len, init: -math.max_f64}
	backtrack[0] = []int{len: candidates_by_step[0].len, init: -1}

	for i in 0 .. candidates_by_step[0].len {
		trellis[0][i] = candidates_by_step[0][i].emission_log_prob
	}

	for t in 1 .. num_steps {
		prev_candidates := candidates_by_step[t - 1]
		curr_candidates := candidates_by_step[t]

		trellis[t] = []f64{len: curr_candidates.len, init: -math.max_f64}
		backtrack[t] = []int{len: curr_candidates.len, init: -1}
		transition_lengths[t] = []f64{len: curr_candidates.len}

		if curr_candidates.len == 0 {
			continue
		}

		if prev_candidates.len == 0
			|| trajectory[t].segment_start
			|| m.temporal_gap(trajectory[t - 1], trajectory[t]) {
			// Restart from current emissions; no transition crosses this gap.
			reset[t] = true
			for j in 0 .. curr_candidates.len {
				trellis[t][j] = curr_candidates[j].emission_log_prob
			}
			continue
		}

		euclidean_dist := core.haversine_distance_m(trajectory[t - 1].coord, trajectory[t].coord)

		mut any_reachable := false
		for j in 0 .. curr_candidates.len {
			curr_cand := curr_candidates[j]
			mut max_prob := -math.max_f64
			mut best_prev := -1
			mut best_length := 0.0

			for i in 0 .. prev_candidates.len {
				if trellis[t - 1][i] <= -math.max_f64 {
					continue
				}

				prev_cand := prev_candidates[i]
				network_dist := m.compute_network_distance_cached(g, prev_cand, curr_cand, profile, mut distances) or {
					continue
				}

				trans_log_p := transition_log_probability(euclidean_dist, network_dist, m.beta)
				total_p := trellis[t - 1][i] + trans_log_p + curr_cand.emission_log_prob

				if total_p > max_prob || (total_p == max_prob && best_prev >= 0
					&& prev_cand.edge_id < prev_candidates[best_prev].edge_id) {
					max_prob = total_p
					best_prev = i
					best_length = network_dist
				}
			}

			if best_prev != -1 {
				trellis[t][j] = max_prob
				backtrack[t][j] = best_prev
				transition_lengths[t][j] = best_length
				any_reachable = true
			}
		}
		// If no candidate in this layer can be reached from the previous
		// segment, restart the whole layer. Never give an unreachable
		// candidate an independent emission score inside a connected layer.
		if !any_reachable {
			reset[t] = true
			for j in 0 .. curr_candidates.len {
				trellis[t][j] = curr_candidates[j].emission_log_prob
			}
		}
	}

	// Step 3: Backtrack Optimal State Sequence
	mut best_final_idx := -1
	mut max_final_prob := -math.max_f64
	mut best_final_step := -1

	// Search backwards for the latest step with valid trellis candidates
	for t := num_steps - 1; t >= 0; t-- {
		for j in 0 .. candidates_by_step[t].len {
			if trellis[t][j] > max_final_prob || (trellis[t][j] == max_final_prob
				&& best_final_idx >= 0 && candidates_by_step[t][j].edge_id < candidates_by_step[t][best_final_idx].edge_id) {
				max_final_prob = trellis[t][j]
				best_final_idx = j
				best_final_step = t
			}
		}
		if best_final_idx >= 0 {
			break
		}
	}

	mut matched_candidates := []MatchCandidate{len: num_steps}
	mut selected := []bool{len: num_steps}
	mut selected_lengths := []f64{len: num_steps}
	mut curr_idx := best_final_idx

	if best_final_step >= 0 {
		for t := best_final_step; t >= 0; t-- {
			if candidates_by_step[t].len == 0 {
				curr_idx = -1
				continue
			}
			if curr_idx < 0 || curr_idx >= candidates_by_step[t].len {
				mut best_j := 0
				mut best_p := -math.max_f64
				for j in 0 .. candidates_by_step[t].len {
					if trellis[t][j] > best_p || (trellis[t][j] == best_p
						&& candidates_by_step[t][j].edge_id < candidates_by_step[t][best_j].edge_id) {
						best_p = trellis[t][j]
						best_j = j
					}
				}
				curr_idx = best_j
			}
			matched_candidates[t] = candidates_by_step[t][curr_idx]
			selected[t] = true
			if t > 0 {
				selected_lengths[t] = transition_lengths[t][curr_idx]
			}
			curr_idx = backtrack[t][curr_idx]
		}

		for t in (best_final_step + 1) .. num_steps {
			if candidates_by_step[t].len > 0 {
				matched_candidates[t] = candidates_by_step[t][0]
				selected[t] = true
			}
		}
	}

	// Step 4: Assemble Matched Points and Route Geometry
	mut matched_points := []MatchedPoint{cap: num_steps}
	mut matched_edges := []u32{}
	mut full_geom := []core.Coord{}
	mut total_dist_m := 0.0
	mut total_conf := 0.0
	mut segment_starts := []int{}
	mut segments := []MatchSegment{}
	mut network_distance_m := 0.0
	mut previous_valid := false

	for t in 0 .. num_steps {
		pt := trajectory[t]
		cand := matched_candidates[t]

		// Fallback to original GPS fix if candidate is empty or invalid
		is_valid_cand := selected[t] && cand.projected_coord.is_valid()
		matched_coord := if is_valid_cand {
			cand.projected_coord
		} else {
			pt.coord
		}

		conf := if is_valid_cand {
			math.clamp(1.0 - cand.distance_m / m.search_radius, 0.0, 1.0)
		} else {
			0.1
		}
		total_conf += conf

		matched_points << MatchedPoint{
			original_gps: pt
			matched_coord: matched_coord
			edge_id: if is_valid_cand { cand.edge_id } else { graph.infinity_weight }
			distance_m: if is_valid_cand { cand.distance_m } else { 0.0 }
			confidence: conf
		}

		if is_valid_cand {
			if !previous_valid || reset[t] {
				segment_starts << t
				segments << MatchSegment{start_index: t, end_index: t + 1}
			} else {
				last := segments.len - 1
				segments[last].end_index = t + 1
				segments[last].network_distance_m += selected_lengths[t]
				network_distance_m += selected_lengths[t]
			}
		}
		previous_valid = is_valid_cand
		if is_valid_cand && (matched_edges.len == 0 || matched_edges[matched_edges.len - 1] != cand.edge_id) {
			matched_edges << cand.edge_id
		}
	}

	// Preserve the legacy flat projection polyline and chord distance.
	// Segment starts carry the discontinuities; these chords are not road routes.
	for i in 0 .. (matched_points.len - 1) {
		p1 := matched_points[i].matched_coord
		p2 := matched_points[i + 1].matched_coord
		total_dist_m += core.haversine_distance_m(p1, p2)
		full_geom << p1
	}
	if matched_points.len > 0 {
		full_geom << matched_points[matched_points.len - 1].matched_coord
	}

	avg_conf := if matched_points.len > 0 { total_conf / f64(matched_points.len) } else { 0.0 }

	return MatchResult{
		matched_points: matched_points
		matched_edges: matched_edges
		matched_geometry: full_geom
		segment_starts: segment_starts
		segments: segments
		network_distance_m: network_distance_m
		total_distance_m: total_dist_m
		average_confidence: avg_conf
	}
}

// find_candidates locates road segment projections within default search radius.
fn (m &MapMatcher) find_candidates(g &graph.Graph, pt GPSPoint, profile graph.VehicleProfile) []MatchCandidate {
	return m.find_candidates_with_radius(g, pt, m.search_radius, profile)
}

fn (m &MapMatcher) find_candidates_with_radius(g &graph.Graph, pt GPSPoint, radius_m f64, profile graph.VehicleProfile) []MatchCandidate {
	search_pad := radius_m / 111320.0
	query_box := core.new_bbox2d(pt.coord.lat - search_pad, pt.coord.lon - search_pad,
		pt.coord.lat + search_pad, pt.coord.lon + search_pad)
	candidate_edges := g.spatial_index.search_bbox(query_box)

	mut results := []MatchCandidate{}

	for e_id in candidate_edges {
		edge := g.edges[e_id]
		if profile.compute_traversal_ms(edge) == graph.infinity_weight {
			continue
		}
		proj := core.project_point_to_polyline(pt.coord, edge.geometry) or { continue }
		if proj.distance_m <= radius_m {
			results << MatchCandidate{
				edge_id: e_id
				projected_coord: proj.projected_point
				distance_m: proj.distance_m
				fraction: proj.fraction
				emission_log_prob: emission_log_probability(proj.distance_m, m.sigma_z)
			}
		}
	}

	return results
}

// compute_network_distance returns the length of a feasible transition on
// stored directed arcs, using the existing profile-cost route when needed.
struct CachedLinkDistance {
	reachable bool
	distance_m f64
}

const transition_cache_limit = 4096

struct TransitionDistanceCache {
	enabled bool = true
mut:
	links map[u64]CachedLinkDistance
	route_queries int
	cache_hits int
}

// Ordered endpoints, not projection fractions, determine the middle route
// for the fixed graph and profile. Cache failed searches as well.
fn (mut cache TransitionDistanceCache) link_distance(g &graph.Graph, from u32, to u32, profile graph.VehicleProfile) ?f64 {
	key := (u64(from) << 32) | u64(to)
	if cache.enabled && key in cache.links {
		cache.cache_hits++
		entry := cache.links[key]
		if entry.reachable {
			return entry.distance_m
		}
		return none
	}
	cache.route_queries++
	res := routing.dijkstra_shortest_path(g, from, to, profile) or {
		if cache.enabled && cache.links.len < transition_cache_limit {
			cache.links[key] = CachedLinkDistance{}
		}
		return none
	}
	if cache.enabled && cache.links.len < transition_cache_limit {
		cache.links[key] = CachedLinkDistance{reachable: true, distance_m: res.distance_m}
	}
	return res.distance_m
}

// Direct, uncached reference entry used by the native oracle.
fn (m &MapMatcher) compute_network_distance(g &graph.Graph, c1 MatchCandidate, c2 MatchCandidate, profile graph.VehicleProfile) ?f64 {
	mut cache := TransitionDistanceCache{enabled: false}
	return m.compute_network_distance_cached(g, c1, c2, profile, mut cache)
}

fn (m &MapMatcher) compute_network_distance_cached(g &graph.Graph, c1 MatchCandidate, c2 MatchCandidate, profile graph.VehicleProfile, mut cache TransitionDistanceCache) ?f64 {
	// If candidates lie on the exact same edge
	if c1.edge_id == c2.edge_id {
		edge := g.edges[c1.edge_id]
		if c2.fraction >= c1.fraction {
			return (c2.fraction - c1.fraction) * edge.length_m
		}
		// A backward move on a directed edge must actually travel around a
		// reachable cycle from its target to its source.
	}

	// Route from the prior arc's target to the next arc's source.
	edge1 := g.edges[c1.edge_id]
	edge2 := g.edges[c2.edge_id]

	dist_on_edge1 := (1.0 - c1.fraction) * edge1.length_m
	dist_on_edge2 := c2.fraction * edge2.length_m

	if edge1.target == edge2.source {
		return dist_on_edge1 + dist_on_edge2
	}

	middle := cache.link_distance(g, edge1.target, edge2.source, profile) or { return none }
	return dist_on_edge1 + middle + dist_on_edge2
}
