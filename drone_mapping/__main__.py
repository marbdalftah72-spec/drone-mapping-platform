"""Allow ``python -m drone_mapping``."""
from .cli import main

if __name__ == "__main__":
    raise SystemExit(main())
