"""A keyframe stores the scan its odometry pose was computed from, not just the newest scan."""

from types import SimpleNamespace

from drone_frontend.keyframe_processor import cloud_for_stamp


def scan(sec, nanosec):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)))


def test_the_scan_with_the_odometry_stamp_is_chosen_over_a_newer_one():
    older, matching, newer = scan(10, 0), scan(10, 100_000_000), scan(10, 200_000_000)
    stamp = scan(10, 100_000_000).header.stamp
    assert cloud_for_stamp([older, matching, newer], stamp) is matching


def test_no_scan_is_returned_when_the_matching_one_is_gone():
    clouds = [scan(10, 200_000_000), scan(10, 300_000_000)]
    assert cloud_for_stamp(clouds, scan(10, 100_000_000).header.stamp) is None
    assert cloud_for_stamp([], scan(10, 0).header.stamp) is None


def test_stamps_match_across_a_second_boundary():
    before = scan(10, 999_000_000)
    assert cloud_for_stamp([before], scan(11, 1_000_000).header.stamp) is before
