from strapdown_viewer import style

from brant_viewer import flight, words


def test_a_name_in_rust_becomes_words():
    assert words.word("NavigationLost") == "navigation lost"
    assert words.word({"Hold": {"until": None}}) == "hold"


def test_a_failsafe_says_why():
    assert words.failsafe(None) == "none"
    assert words.failsafe("LosesHeight") == "loses height"
    assert words.failsafe({"OutsideFence": {"fence": 2}}) == "outside fence 2"
    assert words.failsafe({"PartFails": {"fault": "NotFinite"}}) == "part fails: not finite"


def test_all_failures_are_named():
    fault = {"fault": "NotFinite"}
    assert words.failures({"guidance": None, "controller": None}, None) == "all work"
    assert (
        words.failures({"guidance": fault, "controller": None}, fault)
        == "guidance: not finite, leg refused: not finite"
    )


def test_where_the_position_comes_from():
    assert [words.source(value) for value in (None, "Gnss", {"Outside": 3})] == ["no good one", "GNSS", "source 3"]


def test_the_last_fix_is_not_said_to_be_in_use_now():
    assert [words.last_fix(value) for value in ("InUse", "Doubted")] == ["used", "doubted"]


def test_a_source_in_trouble_says_which():
    aid = {"trouble": None, "is_in_reserve": False}
    assert words.aid(aid) == "in use"
    assert words.aid(aid | {"is_in_reserve": True}) == "in reserve"
    assert words.aid(aid | {"is_in_reserve": True, "trouble": "OutOfOrder"}) == "out of order"


def test_a_source_in_reserve_is_no_fault():
    colours = {"in use": style.GOOD, "in reserve": style.NEUTRAL, "left out": style.NEUTRAL, "used": style.GOOD}
    lane_colours = flight.colours_of([*colours, "doubted", "silent"], bad=True)
    assert lane_colours | colours == lane_colours
    assert lane_colours["doubted"] == lane_colours["silent"] == style.BAD
    assert "doubted" not in flight.colours_of(["doubted"], bad=False)
