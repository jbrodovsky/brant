import numpy as np
import pytest

from brant_scoreboard import courses, rooms, rooms_figure, rooms_page
from brant_scoreboard.rooms import Run, Went
from brant_scoreboard.ways import Cost


def went(how="arrived", seconds=10.0):
    return Went(how, seconds, 0.03, 0.2)


@pytest.fixture
def runs():
    """Brant arrives everywhere. Nav2 gives up at the second goal and touches something at the third."""
    brant = Run([went() for _ in courses.ROOMS], Cost(3.0, 20.0))
    nav2 = Run([went(seconds=20.0), went("gave-up", 50.0), went("touched", 5.0)], Cost(150.0, 300.0))
    return {"brant": [brant], "nav2": [nav2]}


@pytest.mark.parametrize("seed", range(1, 6))
def test_a_course_leaves_a_way_to_every_room(seed):
    course = courses.course(seed)
    assert course == courses.course(seed)
    assert sorted(course.goals) == sorted(courses.ROOMS)
    start, walls = courses.office()
    walls = np.concatenate([walls, *map(courses.sides, course.boxes)])
    known = courses.reached(start, walls, courses.RADIUS + courses.SPARE)
    assert all(known[courses.cell(goal)] for goal in course.goals)


def test_a_box_that_shuts_the_way_is_noticed():
    walls = np.array([(0.0, 5.0, 11.0, 5.0)])
    known = courses.reached((1.0, 1.0), walls, 0.2)
    assert known[courses.cell((10.0, 4.0))]
    assert not known[courses.cell((1.0, 6.0))]


def test_only_goals_at_which_both_arrived_are_compared(runs):
    common = rooms.in_common(runs)
    assert [len(of) for of in common.values()] == [1, 1]
    assert common["nav2"][0].seconds == 20.0


def test_the_tables_say_what_became_of_every_goal(runs):
    lines = rooms_page.arrivals(runs).splitlines()[2:]
    counts = [[int(cell) for cell in line.strip("| ").split("|")[1:]] for line in lines]
    assert counts == [[6, 1], [0, 1], [0, 0], [0, 1], [0, 3]]
    assert "| 0.05 s | 2.00 s |" in rooms_page.costs(runs)
    assert "| 10.0 s | 20.0 s |" in rooms_page.drives(runs)


def test_goals_that_are_not_reached_count_in_the_figure(runs):
    assert rooms_figure.steps(runs["nav2"])[-1] == (rooms_figure.LONGEST_S, 1 / 6)
    assert rooms_figure.draw(runs).count("<polyline") == 2


def test_results_are_read_as_they_were_written(runs, tmp_path):
    rooms.save(runs, tmp_path / "rooms.json")
    assert rooms.load(tmp_path / "rooms.json") == runs
