"""공통 모듈 shim: 실제 구현은 ml/common/report.py."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.report import *  # noqa: F401,F403,E402
