module graph

import math

fn test_profile_cost_reserves_infinity_and_never_narrows_out_of_range() {
	car := car_profile()
	mut edge := EdgeAttribute{speed_kph: 36.0, highway: HighwayClass.primary, access: access_car, surface: SurfaceType.asphalt}
	edge.length_m = 42949672.94
	assert car.compute_traversal_ms(edge) == u32(0xfffffffe)
	for length in [42949672.95, 42949672.96, 50000000.0, -1.0] {
		edge.length_m = length
		assert car.compute_traversal_ms(edge) == infinity_weight
	}
	edge.length_m = 0.0
	assert car.compute_traversal_ms(edge) == 1
	edge.length_m = 12.0
	assert car.compute_traversal_ms(edge) == 1200
}

fn test_profile_rejects_invalid_speed_and_surface_costs() {
	car := car_profile()
	mut edge := EdgeAttribute{length_m: 100.0, speed_kph: 36.0, highway: HighwayClass.primary, access: access_car, surface: SurfaceType.gravel}
	for bad in [f32(math.inf(1)), f32(math.inf(-1)), f32(math.nan())] {
		edge.speed_kph = bad
		assert car.compute_traversal_ms(edge) == infinity_weight
	}
	edge.speed_kph = 36.0
	for bad in [f32(math.inf(1)), f32(math.nan()), f32(0), f32(-1)] {
		mut factors := map[SurfaceType]f32{}
		factors[SurfaceType.gravel] = bad
		profile := VehicleProfile{access_mask: access_car, surface_factors: factors}
		assert profile.compute_traversal_ms(edge) == infinity_weight
	}
	edge.speed_kph = 0.0
	for bad in [f32(math.inf(1)), f32(math.nan()), f32(0), f32(-1)] {
		mut speeds := map[HighwayClass]f32{}
		speeds[HighwayClass.primary] = bad
		profile := VehicleProfile{access_mask: access_car, default_speeds: speeds}
		assert profile.compute_traversal_ms(edge) == infinity_weight
	}
	edge.speed_kph = 36.0
	mut factors := map[SurfaceType]f32{}
	factors[SurfaceType.gravel] = f32(0.01)
	slow := VehicleProfile{access_mask: access_car, surface_factors: factors}
	assert slow.compute_traversal_ms(edge) == 360000 // valid sub-1 km/h speed floor
}

fn test_profile_rounds_cost_only_after_binary32_speed_factor_product() {
	// Exact binary32 factors are promoted before multiplying. The
	// independently selected lengths straddle an integer millisecond.
	mut factors := map[SurfaceType]f32{}
	factors[SurfaceType.gravel] = f32(0.4)
	profile := VehicleProfile{access_mask: access_car, surface_factors: factors}
	edge := EdgeAttribute{length_m: 2.0000000498023227, speed_kph: 18.0, highway: HighwayClass.primary, access: access_car, surface: SurfaceType.gravel}
	assert profile.compute_traversal_ms(edge) == u32(1000)
	factors[SurfaceType.gravel] = f32(0.3)
	reverse := VehicleProfile{access_mask: access_car, surface_factors: factors}
	other := EdgeAttribute{length_m: 1.5000000446046442, speed_kph: 18.0, highway: HighwayClass.primary, access: access_car, surface: SurfaceType.gravel}
	assert reverse.compute_traversal_ms(other) == u32(999)
}
