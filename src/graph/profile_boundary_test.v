module graph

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
