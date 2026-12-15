"""Decision-logic tests: py -m pytest laptop/tests  (or run directly)."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
# decide() lives in person_follow, which imports cv2/ultralytics at top;
# stub them so the pure logic can be tested without the heavy installs.
import types
for name in ("cv2", "requests", "ultralytics"):
    sys.modules.setdefault(name, types.ModuleType(name))
sys.modules["ultralytics"].YOLO = object
from person_follow import decide

def test_centred_far_forward():
    assert decide(0.5, 0.2)[0] == "F"
def test_centred_close_stop():
    assert decide(0.5, 0.6) == ("S", 0)
def test_too_close_back():
    assert decide(0.5, 0.9)[0] == "B"
def test_far_left_turns_in_place():
    assert decide(0.05, 0.4)[0] == "L"
def test_far_right_turns_in_place():
    assert decide(0.95, 0.4)[0] == "R"
def test_left_arcs_forward():
    assert decide(0.25, 0.4)[0] == "G"
def test_right_arcs_forward():
    assert decide(0.75, 0.4)[0] == "H"


from person_follow import TargetTracker, obstacle_in_path

def test_sensor_distance_stops():
    assert decide(0.5, 0.5, dist_cm=45) == ("S", 0)
def test_sensor_distance_too_close_backs():
    # Tall box + close sensor = the person really is too close
    assert decide(0.5, 0.85, dist_cm=20)[0] == "B"
def test_sensor_distance_far_fast():
    assert decide(0.5, 0.6, dist_cm=200)[0] == "F"
def test_tracker_locks_one_person():
    t = TargetTracker()
    a = (0.1, 0.2, 0.3, 0.9)    # large, left
    b = (0.7, 0.3, 0.85, 0.8)   # smaller, right
    assert t.update([a, b]) == a
    a_moved = (0.15, 0.2, 0.35, 0.9)
    b_big = (0.6, 0.1, 0.95, 0.95)  # other person now bigger/closer
    assert t.update([a_moved, b_big]) == a_moved
def test_obstacle_in_corridor():
    assert obstacle_in_path([(56, 0.4, 0.4, 0.65, 0.95)]) == "chair"
    assert obstacle_in_path([(56, 0.02, 0.4, 0.2, 0.95)]) is None


from person_follow import decide_explain

def test_obstacle_at_sensor_not_person():
    # Sensor says 12 cm but person box is small (person far behind a box)
    cmd, _, why = decide_explain(0.5, 0.25, dist_cm=12,
                                 sensors={"F":12,"B":200,"L":200,"R":200})
    assert cmd == "B" and "reversing out" in why  # auto reverse-out
def test_obstacle_arcs_to_freer_side():
    cmd, _, why = decide_explain(0.5, 0.20, dist_cm=70,
                                 sensors={"F":70,"B":200,"L":250,"R":60})
    assert cmd == "G"
def test_person_really_close_still_backs():
    # Sensor close AND box tall: it really is the person
    cmd, _, _ = decide_explain(0.5, 0.85, dist_cm=20,
                               sensors={"F":20,"B":200,"L":200,"R":200})
    assert cmd == "B"


from person_follow import lost_command

def test_lost_turns_to_last_seen_side():
    assert lost_command(1.0, -0.4)[0] == "L"
    assert lost_command(1.0, 0.4)[0] == "R"
def test_lost_long_stops():
    assert lost_command(10.0, -0.4)[0] == "S"
def test_lost_search_mode():
    assert lost_command(10.0, None, search=True)[0] == "L"
def test_turn_speed_proportional():
    _, slow, _ = decide_explain(0.13, 0.4)   # just past turn zone
    _, fast, _ = decide_explain(0.01, 0.4)   # at the very edge
    assert slow < fast


from person_follow import Ema, PdSteering, histogram_distance

def test_ema_smooths_jitter():
    e = Ema(0.5); e.update(0.5)
    assert abs(e.update(0.9) - 0.7) < 1e-9
def test_pd_speed_within_bounds():
    pd = PdSteering()
    assert 150 <= pd.speed(0.4) <= 220
    assert 150 <= pd.speed(0.36) <= 220
def test_histogram_same_person_closer():
    a = [0.5, 0.5, 0.0]; b = [0.48, 0.52, 0.0]; c = [0.0, 0.1, 0.9]
    assert histogram_distance(a, b) < histogram_distance(a, c)


from person_follow import visibility_score, shake_score
import numpy as np

def test_visibility_clear_vs_foggy():
    clear = (np.random.RandomState(1).rand(60, 80) * 255).astype("uint8")
    foggy = np.full((60, 80), 180, dtype="uint8")
    assert visibility_score(clear) > visibility_score(foggy) * 10
def test_shake_detects_jump():
    a = np.zeros((40, 40), dtype="uint8")
    b = np.full((40, 40), 90, dtype="uint8")
    assert shake_score(a, b) == 90
    assert shake_score(a, a) == 0


from person_follow import pothole_reaction

def test_pothole_clear():
    assert pothole_reaction([])[0] is None
    assert pothole_reaction([(0.02, 0.6, 0.15, 0.9)])[0] is None
def test_pothole_stop_when_immediate():
    assert pothole_reaction([(0.3, 0.6, 0.75, 0.98)])[0] == "stop"
def test_pothole_steers_away():
    assert pothole_reaction([(0.32, 0.55, 0.5, 0.8)])[0] == "arc-right"
    assert pothole_reaction([(0.52, 0.55, 0.68, 0.8)])[0] == "arc-left"


def test_pothole_steer_respects_blocked_side():
    # Pothole left, but right side blocked by wall: must go left
    a, _ = pothole_reaction([(0.32,0.55,0.5,0.8)],
                            sensors={"L":200,"R":20})
    assert a == "arc-left"
def test_pothole_centre_picks_freer_side():
    a, _ = pothole_reaction([(0.42,0.55,0.6,0.8)],
                            sensors={"L":250,"R":60})
    assert a == "arc-left"


from person_follow import fog_index, classify_visibility

def test_fog_vs_blur_distinguished():
    rng = np.random.RandomState(2)
    clear = (rng.rand(60, 80, 3) * 255).astype("uint8")
    # Fog: add white veil -> raise blacks, wash saturation
    foggy = (clear.astype("float32") * 0.35 + 165).astype("uint8")
    # Blur: average neighbours (saturation/blacks largely preserved)
    blurry = clear.copy()
    for _ in range(6):
        blurry = ((blurry.astype("int16") +
                   np.roll(blurry, 1, axis=1).astype("int16")) // 2
                  ).astype("uint8")
    assert fog_index(foggy) > fog_index(blurry)
    gray = lambda f: f.mean(axis=2).astype("uint8")
    assert classify_visibility(foggy, gray(foggy)) == "fog"
    assert classify_visibility(blurry, gray(blurry)) in ("blur", "clear")


from person_follow import image_quality

def _gray(f): return f.mean(axis=2).astype("uint8")
def test_quality_low_light():
    rng = np.random.RandomState(3)
    dark = (rng.rand(60, 80, 3) * 45).astype("uint8")  # dark + grain
    assert image_quality(dark, _gray(dark))[0] == "low_light"
def test_quality_motion_blur_needs_shake():
    from person_follow import QualityMonitor
    f = np.zeros((60, 80, 3), dtype="uint8")
    f[::6, :, :] = 255; f[:, ::8, :] = 200; f[20:40, 30:55] = (0, 0, 255)
    # Proper box blur (smear), not ghosting
    def boxblur(img, k=15):
        pad = np.pad(img.astype("float32"), ((0,0),(k//2,k//2),(0,0)),
                     mode="edge")
        c = np.cumsum(pad, axis=1)
        c = np.pad(c, ((0,0),(1,0),(0,0)))
        return ((c[:, k:] - c[:, :-k]) / k).astype("uint8")
    blurred = boxblur(f)
    mon = QualityMonitor()
    assert mon.update(f, _gray(f))[0] == "clear"      # set baseline
    assert mon.update(blurred, _gray(blurred), shake=40)[0] == "motion_blur"
    mon2 = QualityMonitor(); mon2.update(f, _gray(f))
    assert mon2.update(blurred, _gray(blurred), shake=0)[0] in (
        "out_of_focus", "dirty_lens")
def test_quality_clear():
    rng = np.random.RandomState(5)
    f = (rng.rand(60, 80, 3) * 255).astype("uint8")
    assert image_quality(f, _gray(f))[0] == "clear"

def test_too_close_left_reverses_nose_left():
    # person left + too close: E swings the rear right so the nose
    # rotates left, keeping the person centred (simulator-verified)
    assert decide(0.30, 0.9)[0] == "E"
def test_too_close_right_reverses_nose_right():
    assert decide(0.70, 0.9)[0] == "Q"

if __name__ == "__main__":
    for fn in [v for k, v in sorted(globals().items()) if k.startswith("test_")]:
        fn(); print("PASS", fn.__name__)


def test_near_offcentre_reverses_arc_not_stop():
    from person_follow import decide_explain
    assert decide_explain(0.30, 0.65, 45, None)[0] == "E"
    assert decide_explain(0.70, 0.65, 45, None)[0] == "Q"

def test_blocked_nose_reverses_out():
    from person_follow import decide_explain
    assert decide_explain(0.5, 0.3, 10, {"F":10,"B":200,"L":200,"R":60})[0] == "E"
    assert decide_explain(0.5, 0.3, 10, {"F":10,"B":200,"L":50,"R":55})[0] == "B"


def test_stuck_monitor_stops_after_two_tries():
    from person_follow import StuckMonitor
    m = StuckMonitor()
    # update() runs every video frame: one reverse-out episode is
    # many calls but must count as ONE try, not one try per frame.
    for _ in range(30):
        assert m.update("B", "blocked ahead, reversing out", 0.25, 20)[0] == "B"
    assert m.update("F", "following", 0.25, 20)[0] == "F"   # 1 try, not stuck
    for _ in range(30):
        assert m.update("B", "blocked ahead, reversing out", 0.25, 20)[0] == "B"
    assert m.update("F", "following", 0.25, 20)[0] == "F"   # 2 tries, not stuck
    # Third episode without the person getting closer: give up.
    assert m.update("B", "blocked ahead, reversing out", 0.25, 20)[0] == "S"
    assert m.update("F", "following", 0.25, 20)[0] == "S"   # still waiting
    assert m.update("F", "following", 0.25, 150)[0] == "F"  # clear: resume


def test_wall_follower_keeps_obstacle_on_side():
    from person_follow import WallFollower
    w = WallFollower()
    w.start({"L": 40, "R": 300, "F": 60}, now=0)
    assert w.side == "L"
    assert w.command({"L": 45, "R": 300, "F": 200}, 0.3, 1)[0] == "F"
    assert w.command({"L": 90, "R": 300, "F": 200}, 0.3, 1)[0] == "G"
    assert w.command({"L": 20, "R": 300, "F": 200}, 0.3, 1)[0] == "H"
    assert w.command({"L": 45, "R": 300, "F": 20}, 0.3, 1)[0] == "R"
    assert w.command({"L": 45, "R": 300, "F": 200}, 0.0, 1) is None  # clear+centred
