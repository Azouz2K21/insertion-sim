from mcap.writer import CompressionType

import dethash
import synth


def test_hash_ignores_compression_and_write_order(tmp_path):
    a, b = tmp_path / "a.mcap", tmp_path / "b.mcap"
    synth.write_run(a, duration_s=1.0)
    synth.write_run(b, duration_s=1.0, compression=CompressionType.NONE,
                    channel_order=("/truth", "/bus/sensors", "/bus/command"))
    assert a.read_bytes() != b.read_bytes()
    assert dethash.digest(a) == dethash.digest(b)


def test_changed_message_changes_hash_and_compare_names_it(tmp_path, capsys):
    a, b = tmp_path / "a.mcap", tmp_path / "b.mcap"
    synth.write_run(a, duration_s=1.0)

    def nudge(seq, truth):
        if seq == 300:
            truth.axial_force_n += 1e-9

    synth.write_run(b, duration_s=1.0, edit=nudge)
    assert dethash.digest(a) != dethash.digest(b)
    assert dethash.main(["--compare", str(a), str(b)]) == 1
    out = capsys.readouterr().out
    assert "/truth" in out and "log_time 600000000" in out


def test_compare_passes_on_identical_runs(tmp_path, capsys):
    a, b = tmp_path / "a.mcap", tmp_path / "b.mcap"
    synth.write_run(a, duration_s=0.5)
    synth.write_run(b, duration_s=0.5)
    assert dethash.main(["--compare", str(a), str(b)]) == 0
    assert dethash.main([str(a)]) == 0
    assert dethash.digest(a) in capsys.readouterr().out


def test_extra_message_is_a_mismatch(tmp_path, capsys):
    a, b = tmp_path / "a.mcap", tmp_path / "b.mcap"
    synth.write_run(a, duration_s=0.5)
    synth.write_run(b, duration_s=0.502)
    assert dethash.main(["--compare", str(a), str(b)]) == 1
    assert str(b) in capsys.readouterr().out
