import json
import math

from picarx_control import explore as ex
from picarx_control.tracking import CELL, MAX_CELLS, DriveModel, KnownFloor, Track


def drive(track, pose, pull, model, limit=2.9):
    """A robot that pulls to a side; returns the end pose and the curvatures asked for."""
    asked = []
    while track.update(pose) < track.length:
        k = max(-limit, min(limit, track.curvature(pose) - model.get("pull", track.direction)))
        asked.append(k)
        pose = ex.move(pose, track.direction, k + pull, 0.02)
    return pose, asked


def test_keeps_to_the_path_and_learns_the_pull():
    for way in (1, -1):
        model, start = DriveModel(), (1.0, 2.0, 0.5)
        errors = []
        for _ in range(25):
            pieces = [(way, 0.0, 0.36), (way, 1.0, 0.24), (way, -1.0, 0.24)]
            track = Track(start, pieces)
            wanted = track.points[int(track.length * 100)]
            end, asked = drive(track, start, 0.4, model)
            errors.append(math.dist(end[:2], wanted[:2]))
            made = math.remainder(end[2] - start[2], 2 * math.pi) / (way * track.length)
            model.learn("pull", way, made - sum(asked) / len(asked))
        assert max(errors) < 0.05                    # without steering back it is 0.14 m
        assert abs(model.get("pull", way) - 0.4) < 0.05
        assert model.get("pull", -way) == 0


def test_model_survives_a_restart_and_nonsense(tmp_path):
    path = tmp_path / "m.json"
    model = DriveModel(path)
    model.learn("pull", 1, 50.0)                     # a slip: limited, and only a part of it
    assert 0 < model.get("pull", 1) < 0.161
    model.save()
    assert DriveModel(path).values == model.values
    for text in ("[broken", "{}", json.dumps({"pull": {"1": "x"}}), '{"pull": {"1": NaN, "-1": 0}}'):
        path.write_text(text)
        assert DriveModel(path).get("pull", 1) == 0
    DriveModel().save()                              # nowhere to keep it: no error


def test_known_floor(tmp_path):
    path = tmp_path / "m.known"
    floor = KnownFloor(path)
    floor.add([(x / 20, 0.0) for x in range(41)])
    assert (1.0, 0.08) in floor and (1.0, 0.2) not in floor and (3.0, 0.0) not in floor
    floor.save()
    assert KnownFloor(path).cells == floor.cells
    floor.forget(1.0, 0.0)
    assert (1.0, 0.0) not in floor and (0.3, 0.0) in floor
    floor.add([((i + 0.5) * CELL, 5.0) for i in range(MAX_CELLS + 10)])
    assert len(floor.cells) == MAX_CELLS
    path.write_text("[1, 2")
    assert KnownFloor(path).cells == {}


def test_long_stretches_only_over_known_floor():
    pose, steps = (0.0, 0.0, 0.0), []
    for k in (0, 0, 1.5, 1.5, 0, 0, 0, 0):
        pose = ex.move(pose, 1, k, ex.ARC)
        steps.append((1, k, pose))
    known = KnownFloor()
    assert ex.stretch(steps, known, 0.48) == 3       # up to 36 cm with a bend
    known.add(ex.move((0, 0, 0), 1, 0, d / 50)[:2] for d in range(20))
    known.add(s[2][:2] for s in steps[:6])
    assert ex.stretch(steps, known, 0.48) == 6
    assert ex.stretch(steps, known, 0.48, longest=0.12) == 6
    assert ex.stretch(steps, KnownFloor(), 0.12, longest=0.12) == 1
    back = [(-1, 0, (-ex.ARC * i, 0, 0)) for i in range(1, 6)] + steps
    assert ex.stretch(back, known, 0.48) == 2        # nothing watches the floor behind


def test_fewer_bends_and_known_floor_is_preferred():
    import numpy as np
    data = np.zeros((60, 80), dtype=int)
    grid = ex.Grid(data, 0.05, -2.0, -1.5)
    steps, _ = ex.plan(grid, (-1.5, 0.0, 0.3), [(1.5, 0.0, 1)], reach=0.25)
    changes = sum(a[1] != b[1] for a, b in zip(steps, steps[1:]))
    assert changes <= 4 and all(d == 1 for d, _, _ in steps)
    known = KnownFloor()
    known.add([(x / 40, 0.0) for x in range(-60, 61)])
    cost = ex.Grid(data, 0.05, -2.0, -1.5, known=known).cost
    assert cost[30, 40] == 1.0 and cost[50, 40] == ex.NEW_FLOOR_COST


def empty(**kw):
    import numpy as np
    return ex.Grid(np.zeros((80, 120), dtype=int), 0.05, -3.0, -2.0, **kw)


def test_far_paths_are_found_soon_and_stay_short(monkeypatch):
    import numpy as np
    data = np.zeros((80, 120), dtype=int)
    data[:60, 50] = data[20:, 80] = 100              # two walls with a gap at each end
    grid = ex.Grid(data, 0.05, -3.0, -2.0)
    looks = [0]
    free = ex.Grid.free_pose

    def counted(self, *pose):
        looks[0] += 1
        return free(self, *pose)
    monkeypatch.setattr(ex.Grid, "free_pose", counted)
    found = []
    for aim in (0.0, 2.0):                           # facing away from the goal
        looks[0] = 0
        steps, _ = ex.plan(grid, (-2.0, -1.0, math.pi), [(2.0, 1.0, 1)], reach=0.25, max_expansions=250000, aim=aim)
        found.append((looks[0], ex.path_cost(steps)))
    assert found[1][0] < found[0][0] / 2
    assert found[1][1] <= 1.2 * found[0][1]


def test_new_things_the_lidar_sees_are_avoided():
    start, box = (0.0, 0.0, 0.0), [(0.8 + i / 50, j / 50 - 0.1) for i in range(3) for j in range(10)]
    grid = empty(start=start, walls=box)
    assert not grid.free_pose(0.75, 0.0, 0.0, 1)
    steps, _ = ex.plan(grid, start, [(2.0, 0.0, 1)], reach=0.25, aim=2.0)
    assert all(math.dist(end[:2], (0.82, 0.0)) > 0.2 for _, _, end in steps)
    assert empty(start=start, walls=[(0.8, 0.0)]).free_pose(0.75, 0.0, 0.0, 1)   # one point: noise


def test_scan_beside_a_mapped_wall_does_not_thicken_it():
    import numpy as np
    data = np.zeros((80, 120), dtype=int)
    data[50, :] = 100                                # y = 0.5 ... 0.55
    walls = [(x / 50, 0.46) for x in range(-50, 50)]
    grid = ex.Grid(data, 0.05, -3.0, -2.0, start=(0.0, 0.0, 0.0), walls=walls)
    assert not grid.occupied[49].any()


def test_low_edge_is_taken_longer_than_seen():
    seen = [(1.0, y / 20) for y in range(-2, 3)]
    closed = ex.closed_edge(seen, ((1.0, 0.0), 0.0))
    ys = [y for _, y in closed]
    assert all(abs(x - 1.0) < 1e-9 for x, _ in closed) and min(ys) <= -0.39 and max(ys) >= 0.39
    straight, _ = ex.plan(empty(), (0, 0, 0), [(2.0, 0.0, 1)], reach=0.25, aim=2.0)
    around, _ = ex.plan(empty(memory=seen + closed), (0, 0, 0), [(2.0, 0.0, 1)], reach=0.25, aim=2.0)
    assert 0 <= ex.path_cost(around) - ex.path_cost(straight) <= ex.DETOUR


def test_nothing_in_sight_is_no_error():
    assert ex.step_limit([(1, 0.0, None)], math.inf) == ex.LONG_STEP
