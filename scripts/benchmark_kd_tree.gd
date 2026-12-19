extends SceneTree

const Workload = preload("res://tests/stress/test_benchmark_stress.gd")

func _init() -> void:
	var args: PackedStringArray = OS.get_cmdline_user_args()
	var minimum: float = 0.0
	if not args.is_empty():
		if args.size() != 1 or not args[0].begins_with("--min-qps="):
			printerr("Usage: benchmark_kd_tree.gd [--min-qps=RATE]")
			quit(2)
			return
		var value: String = args[0].trim_prefix("--min-qps=")
		if not value.is_valid_float() or not is_finite(value.to_float()) or value.to_float() <= 0.0:
			printerr("--min-qps must be a positive finite number")
			quit(2)
			return
		minimum = value.to_float()

	print("Godot %s, CPU %s, OS %s" % [Engine.get_version_info()["string"], OS.get_processor_name(), OS.get_name()])
	var samples: Array[float] = []
	for run in range(4):
		var sample: Dictionary = Workload.sample_kd_tree()
		if not sample["valid"] or not is_finite(sample["qps"]) or sample["qps"] <= 0.0:
			printerr("Invalid KD-Tree query results or measurement in sample %d" % run)
			quit(1)
			return
		if run > 0:
			samples.append(sample["qps"])
	samples.sort()
	var median: float = samples[1]
	print("KD-Tree median: %.1f qps, samples %.1f, %.1f, %.1f qps" % [median, samples[0], samples[1], samples[2]])
	if minimum > 0.0 and median < minimum:
		printerr("KD-Tree median below configured minimum %.1f qps" % minimum)
		quit(1)
		return
	quit(0)
