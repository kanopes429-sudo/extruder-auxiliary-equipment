"""설정값. config/carrier.toml 을 한 번 읽어 CONFIG 에 둔다. 다른 파일은 CONFIG["safety"]["stop_m"] 처럼 쓴다."""

import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONFIG = tomllib.loads((ROOT / "config" / "carrier.toml").read_text(encoding="utf-8"))
