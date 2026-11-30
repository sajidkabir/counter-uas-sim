"""CLI: the new guidance laws are selectable and run cleanly."""

from counter_uas_sim.cli import main


def test_run_accepts_the_new_guidance_laws(capsys):
    for law in ("apn", "predictive"):
        assert main(["run", "--guidance", law]) == 0
        output = capsys.readouterr().out
        assert f"Guidance:        {law}" in output
        assert "Outcome:" in output


def test_montecarlo_accepts_the_new_guidance_laws(capsys):
    assert main(["montecarlo", "--runs", "4", "--seed", "42",
                 "--guidance", "apn"]) == 0
    output = capsys.readouterr().out
    assert "Guidance:                apn" in output
    assert "Straight-line:" in output
    assert "Maneuvering:" in output


def test_unknown_guidance_choice_exits_nonzero():
    try:
        main(["run", "--guidance", "bogus"])
    except SystemExit as exc:
        assert exc.code == 2
    else:
        raise AssertionError("expected SystemExit(2) for bad --guidance")
