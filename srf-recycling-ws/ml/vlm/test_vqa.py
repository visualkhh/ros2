"""vqa.py 정답 규칙 확인:  ml/.venv/bin/python ml/vlm/test_vqa.py"""
from vqa import context_line, samples


def obj(category, distance, ratio=1.0, bbox=(100, 100, 200, 200), visible=True, truncated=False):
    return {"category": category, "variant": f"{category}/x", "distance": distance, "visible_ratio": ratio,
            "bbox": list(bbox), "visible": visible, "truncated": truncated}


def label(*objects):
    return {"width": 1000, "height": 1000, "objects": list(objects)}


# step 샘플: 데이터 공장이 만든 질문 앞에 맥락 한 줄만 붙인다 (답·expect 는 그대로)
import random
step = {"question": "Task: sort target=can\nWhat are the next steps? Reply in JSON.", "answer": '{"steps":[{"step":"done"}]}',
        "expect": "done"}
rows = list(samples({"width": 640, "height": 480, "markers": [], "objects": [], "scene": {"type": "normal"},
                     "steps": [step]}, "x.png", random.Random(0)))
assert rows[0]["task"] == "step" and rows[0]["expect"] == "done", rows[0]
assert rows[0]["question"] == "Map markers in view: none.\n" + step["question"]
assert rows[0]["answer"] == step["answer"]
assert [r["task"] for r in rows] == ["step", "detect"]
# 맥락 한 줄: 화면 안 매트·바구니·패널·버튼만, 이름순, 0~1000. 엔진 vlm.cpp marker_context 와 글자까지 같아야 한다
#   (C++ 쪽 같은 값 시험: tests/test_vlm_context.cpp)
ctx = context_line({"width": 640, "height": 480, "markers": [
    {"name": "work_mat", "kind": "pick", "bbox": [72, 260, 411, 431], "in_view": True},
    {"name": "bin_can", "kind": "drop", "bbox": [500, 100, 600, 200], "in_view": True},
    {"name": "work_mat_approach", "kind": "waypoint", "bbox": [1, 1, 2, 2], "in_view": True},
    {"name": "bin_pet", "kind": "drop", "bbox": None, "in_view": False}]})
assert ctx == "Map markers in view: bin_can (drop) [781,208,938,417]; work_mat (pick) [113,542,642,898].", ctx
assert context_line({"width": 640, "height": 480, "markers": []}) == "Map markers in view: none."
print("test_vqa ok")
