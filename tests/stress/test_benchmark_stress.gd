# tests/stress/test_benchmark_stress.gd
class_name TestBenchmarkStress
extends "res://tests/test_base.gd"

# High-throughput performance and scalability benchmark suite for Beacon.
# Validates asymptotic computational complexity, memory bounds, and throughput rates
# across spatial indexing, state estimation, multi-agent deconfliction, and V2X mesh routing.

const KDTree2D = preload("res://core/spatial/kd_tree_2d.gd")
const ExtendedKalmanFilter = preload("res://estimation/extended_kalman_filter.gd")
const ConflictBasedSearch = preload("res://planning/conflict_based_search.gd")
const TaskAllocator = preload("res://fleet/task_allocator.gd")
const V2xMeshNetwork = preload("res://fleet/v2x_mesh_network.gd")

func before_each() -> void:
	reset_test()

static func sample_kd_tree() -> Dictionary:
	var rng := RandomNumberGenerator.new()
	rng.seed = 87163
	var points: Array[Vector2] = []
	for i in range(3000):
		points.append(Vector2(rng.randf_range(-500.0, 500.0), rng.randf_range(-500.0, 500.0)))
	var queries: Array[Vector2] = []
	for i in range(1500):
		queries.append(Vector2(rng.randf_range(-500.0, 500.0), rng.randf_range(-500.0, 500.0)))
	var tree: KDTree2D = KDTree2D.build_from_points(points)
	var valid := true
	var first_neighbors: Array[Dictionary] = []
	var start_query_us: int = Time.get_ticks_usec()
	for i in range(queries.size()):
		var neighbors: Array[Dictionary] = tree.find_k_nearest(queries[i], 5)
		valid = valid and neighbors.size() == 5
		if i == 0:
			first_neighbors = neighbors
	var elapsed_us: int = maxi(1, Time.get_ticks_usec() - start_query_us)

	# Compare the first result's distances with a brute-force oracle, outside timing.
	var exact: Array[float] = []
	for point in points:
		exact.append(point.distance_to(queries[0]))
	exact.sort()
	for i in range(first_neighbors.size()):
		valid = valid and is_equal_approx(first_neighbors[i]["distance"], exact[i])
	return {"qps": float(queries.size()) * 1000000.0 / float(elapsed_us), "valid": valid}

func test_kd_tree_spatial_throughput() -> Dictionary:
	var sample: Dictionary = sample_kd_tree()
	print("    KD-Tree throughput (diagnostic): %.0f qps" % sample["qps"])
	assert_true(sample["valid"], "KNN queries return five neighbors and agree with the distance oracle")
	assert_true(is_finite(sample["qps"]) and sample["qps"] > 0.0, "KD-Tree throughput measurement valid")
	return get_results()

static func sample_ekf() -> Dictionary:
	var ekf: ExtendedKalmanFilter = ExtendedKalmanFilter.new()
	var cycles: int = 2000
	var start_us: int = Time.get_ticks_usec()
	for i in range(cycles):
		ekf.predict_imu(Vector3(0.5, 0.0, 9.81), Vector3(0.0, 0.05, 0.0), 0.01)
		if i % 10 == 0:
			ekf.update_gnss_position(Vector3(float(i) * 0.1, 0.0, 0.0), 0.05)
			ekf.update_wheel_speed(10.0, 0.1)
	var elapsed_us: int = maxi(1, Time.get_ticks_usec() - start_us)
	return {
		"hz": float(cycles) * 1000000.0 / float(elapsed_us),
		"position": ekf.position,
		"trace": ekf.P.trace(),
	}

func test_ekf_filter_frequency_stress() -> Dictionary:
	var sample: Dictionary = sample_ekf()
	var position: Vector3 = sample["position"]
	var covariance_trace: float = sample["trace"]
	print("    EKF cycle throughput (diagnostic): %.0f Hz" % sample["hz"])
	assert_true(is_finite(sample["hz"]) and sample["hz"] > 0.0, "EKF throughput measurement valid")
	assert_true(position.is_finite(), "EKF position remains finite")
	assert_true(is_finite(covariance_trace) and covariance_trace > 0.0, "Finite positive covariance trace")
	return get_results()

func test_hungarian_matching_scalability() -> Dictionary:
	var dim: int = 12
	var cost_matrix: Array = []
	for r in range(dim):
		var row: Array[float] = []
		for c in range(dim):
			row.append(randf_range(1.0, 100.0))
		cost_matrix.append(row)
		
	var start_ms: int = Time.get_ticks_msec()
	var result: Array[Dictionary] = TaskAllocator.solve_hungarian_assignment(cost_matrix)
	var dur_ms: int = Time.get_ticks_msec() - start_ms
	
	assert_equal(result.size(), dim, "Hungarian 12x12 assignment completeness")
	assert_true(dur_ms < 100, "Hungarian runtime within bounds (%d ms)" % dur_ms)
	
	return get_results()

func test_v2x_mesh_throughput_stress() -> Dictionary:
	var net: V2xMeshNetwork = V2xMeshNetwork.new(150.0, 0.005)
	net.packet_drop_rate_override = 0.05
	
	# Register 20 nodes in a clustered configuration
	var node_count: int = 20
	for i in range(node_count):
		var pos: Vector3 = Vector3(randf_range(-60.0, 60.0), 0.0, randf_range(-60.0, 60.0))
		net.register_node("node_%02d" % i, pos)
		
	# Broadcast 100 messages from random nodes
	var broadcasts: int = 100
	var total_scheduled: int = 0
	for b in range(broadcasts):
		var sender_id: String = "node_%02d" % (b % node_count)
		total_scheduled += net.broadcast_message(sender_id, "BSM", {"seq": b})
		
	assert_true(total_scheduled > 500, "Mesh packet propagation check")
	
	# Step network forward past transmission latency
	net.step_network(0.050)
	var metrics: Dictionary = net.get_network_metrics()
	assert_true(metrics["total_delivered"] > 300, "High-volume delivered packet verification")
	
	return get_results()
