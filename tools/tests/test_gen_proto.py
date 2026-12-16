import gen_proto


def test_generated_code_is_up_to_date(tmp_path):
    gen_proto.generate(tmp_path)
    for name in ("insertion/v1/hal_pb2.py", "thread/v1/thread_pb2.py"):
        assert (tmp_path / name).read_bytes() == (gen_proto.OUT_DIR / name).read_bytes()


def test_generated_messages_round_trip():
    from runlog import pb

    run = pb.RunInfo(scenario="nominal", seed=3, seat_depth_m=0.015)
    assert pb.RunInfo.FromString(run.SerializeToString()) == run
