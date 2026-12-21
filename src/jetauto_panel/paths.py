"""Where the files of this project are that do not belong to the package."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]          # the repository, the package is installed with "pip install -e"
CONFIG_DIR = ROOT / 'config'
DATA_DIR = ROOT / 'data'
GRIP_CONFIG = CONFIG_DIR / 'grip_config.json'
