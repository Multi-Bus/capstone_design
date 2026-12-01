"""태그 C 코드 시뮬레이터(ttd_multisim)를 불러온다. 경로는 이 파일 위치에서 계산한다."""
import sys
from pathlib import Path

TAG_DIR = Path(__file__).resolve().parents[2] / "firmware" / "uwb" / "n6_flight_tag" / "tag"
if str(TAG_DIR) not in sys.path:
    sys.path.insert(0, str(TAG_DIR))
import ttd_multisim as tm  # noqa: E402

__all__ = ["tm", "TAG_DIR"]
