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
def test_left_turns_left():
    assert decide(0.1, 0.4)[0] == "L"
def test_right_turns_right():
    assert decide(0.9, 0.4)[0] == "R"

if __name__ == "__main__":
    for fn in [v for k, v in sorted(globals().items()) if k.startswith("test_")]:
        fn(); print("PASS", fn.__name__)
