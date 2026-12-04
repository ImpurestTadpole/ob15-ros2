import pytest
def test_measure_only_is_seeded_from_the_map_pose_like_the_dock():
    pytest.importorskip("rclpy")
    import math
    from ob15_mission.mission_node import MissionNode
    from ob15_mission.shape_match import compose

    class Fake:
        _amcl_cov = [0.0] * 36
        mid = "wr@abc"

        def _relocalized_recently(self, max_age_s=180.0):
            return False

        def _current_map_id(self):
            return self.mid

        def robot_pose(self, frame="map"):
            return compose(self.target, (-0.30, 0.04, math.radians(3.0)))

    class St:
        predock = {"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "map_id": "wr@abc"}
        predock_offset = (-0.7, 0.0, 0.0)

    f = Fake()
    f._amcl_cov[0] = f._amcl_cov[7] = 0.01 ** 2
    f._amcl_cov[35] = math.radians(1.0) ** 2
    f.target = compose((0.0, 0.0, 0.0), (0.7, 0.0, 0.0))        # predock = target o offset, so target = predock o inverse(offset)
    seed, why = MissionNode._measure_seed(f, St())
    assert seed is not None and abs(seed[0] + 0.30) < 1e-6 and abs(seed[1] - 0.04) < 1e-6
    f.mid = "other@zzz"
    assert MissionNode._measure_seed(f, St())[0] is None        # another map: no seed, wide search

