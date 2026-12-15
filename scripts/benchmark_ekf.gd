extends SceneTree

const Workload = preload("res://tests/stress/test_benchmark_stress.gd")

func _init() -> void:
	var args: PackedStringArray = OS.get_cmdline_user_args()
	var minimum: float = 0.0
	if not args.is_empty():
		if args.size() != 1 or not args[0].begins_with("--min-hz="):
			printerr("Usage: benchmark_ekf.gd [--min-hz=RATE]")
			quit(2)
			return
		var value: String = args[0].trim_prefix("--min-hz=")
		if not value.is_valid_float() or not is_finite(value.to_float()) or value.to_float() <= 0.0:
			printerr("--min-hz must be a positive finite number")
			quit(2)
			return
		minimum = value.to_float()

	print("Godot %s, CPU %s, OS %s" % [Engine.get_version_info()["string"], OS.get_processor_name(), OS.get_name()])
	var samples: Array[float] = []
	for run in range(4):
		var sample: Dictionary = Workload.sample_ekf()
		var position: Vector3 = sample["position"]
		var trace: float = sample["trace"]
		if not position.is_finite() or not is_finite(trace) or trace <= 0.0:
			printerr("Invalid EKF state or covariance in sample %d" % run)
			quit(1)
			return
		if run > 0:
			samples.append(sample["hz"])
	samples.sort()
	var median: float = samples[1]
	print("EKF median: %.1f Hz, samples %.1f, %.1f, %.1f Hz" % [median, samples[0], samples[1], samples[2]])
	if minimum > 0.0 and median < minimum:
		printerr("EKF median below configured minimum %.1f Hz" % minimum)
		quit(1)
		return
	quit(0)
